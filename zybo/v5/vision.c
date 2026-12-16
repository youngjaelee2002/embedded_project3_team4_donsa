#include "vision.h"
/* v4: the image buffers live in the DDR (.ddr_bss, zeroed by main) to free low OCM for code.
 * Host tests compile without the section. */
#if defined(__arm__) && !defined(VISION_NO_DDR)
#define VISION_DDR __attribute__((section(".ddr_bss"), aligned(64)))
#else
#define VISION_DDR
#endif
#include <math.h>
#include <string.h>
#include <stdlib.h>

/*
 * The FIFO camera module drops bytes while writing, so one camera line is not exactly
 * 640 bytes and the U/Y/V/Y order slips from line to line.  The PL therefore sends the
 * mean of every 8 FIFO bytes (independent of the byte order, ~ Y/2 + const), and this file
 * measures the real line length from the data (autocorrelation) and re-aligns the lines.
 */

static uint8_t grid_raw[GRID_W * GRID_H] VISION_DDR;       /* aligned 80x60 image (8-byte means) */
static uint8_t coarse[COARSE_W * COARSE_H] VISION_DDR;
static uint8_t previous[COARSE_W * COARSE_H] VISION_DDR;
static uint8_t background[COARSE_W * COARSE_H] VISION_DDR;
static uint8_t *label;                          /* temporaries in the caller's scratch */
static uint16_t *stack;
static float line_len = 80.0f;                  /* samples per camera line (640 B / 8 without drops) */
static int first_estimate = 1;
static unsigned learn_frames = 20;              /* frames used to (re)learn the empty background */
static unsigned smoke_count;
static uint8_t smoke_flag;

typedef struct { uint8_t used, id, immobile, missed, seen; float x, y, ax, ay; uint32_t moved_ms; } Track;
static Track tracks[MAX_PIGS + 3];

void vision_relearn(void) { learn_frames = 20; }
const uint8_t *vision_grid(void) { return grid_raw; }   /* contrast-stretched after coarse[] */

/* camera line length in 8-byte samples: neighbouring camera lines look alike, so the
 * mean absolute difference raw[i] - raw[i+L] has its minimum at the true line length */
static void estimate_line(const uint8_t *raw)
{
    enum { LMIN = 40, LMAX = 100, STEP = 3 };
    static float amdf[LMAX + 2];
    for (unsigned lag = LMIN - 1; lag <= LMAX + 1; ++lag) {
        uint32_t acc = 0, n = 0;
        for (unsigned i = 0; i + lag < CAM_BYTES; i += STEP, ++n)
            acc += (uint32_t)abs((int)raw[i] - (int)raw[i + lag]);
        amdf[lag] = n ? (float)acc / (float)n : 0.0f;
    }
    unsigned best = LMIN;
    for (unsigned lag = LMIN; lag <= LMAX; ++lag) if (amdf[lag] < amdf[best]) best = lag;
    /* a multiple of the line length can win on a very regular image: prefer the fundamental */
    for (unsigned div = 2; div >= 2 && div <= 3; ++div) {
        unsigned cand = (best + div / 2) / div;
        if (cand < LMIN) break;
        unsigned b2 = cand;
        for (unsigned l = cand - 1; l <= cand + 1; ++l) if (amdf[l] < amdf[b2]) b2 = l;
        if (amdf[b2] < 1.1f * amdf[best]) { best = b2; break; }
    }
    if (best <= LMIN || best >= LMAX) return;
    /* refine over 16 lines: the error per line shrinks 16 times */
    enum { K = 16, SPAN = 20 };
    unsigned centre = best * K, lo = centre - SPAN, hi = centre + SPAN, best16 = centre;
    float prev = 0, cur = 0, next = 0, bestv = 1e30f;
    float vals[2 * SPAN + 1];
    for (unsigned lag = lo; lag <= hi; ++lag) {
        uint32_t acc = 0, n = 0;
        for (unsigned i = 0; i + lag < CAM_BYTES; i += 2, ++n)
            acc += (uint32_t)abs((int)raw[i] - (int)raw[i + lag]);
        float v = n ? (float)acc / (float)n : 1e30f;
        vals[lag - lo] = v;
        if (v < bestv) { bestv = v; best16 = lag; }
    }
    float p;
    if (best16 > lo && best16 < hi) {
        prev = vals[best16 - 1 - lo]; cur = vals[best16 - lo]; next = vals[best16 + 1 - lo];
        float den = prev - 2 * cur + next;
        p = ((float)best16 + ((den > 1e-6f) ? 0.5f * (prev - next) / den : 0.0f)) / K;
    } else {
        float y0 = amdf[best - 1], y1 = amdf[best], y2 = amdf[best + 1];
        float den = y0 - 2 * y1 + y2;
        p = (float)best + ((den > 1e-6f) ? 0.5f * (y0 - y2) / den : 0.0f);
    }
    line_len = first_estimate ? p : 0.7f * line_len + 0.3f * p;
    first_estimate = 0;
}

static void build_grid(const uint8_t *raw)
{
    /* random byte drops average out over a frame: a per-line correction was tried on
     * synthetic data and added more bias than it removed */
    unsigned lines = (unsigned)((float)(CAM_BYTES - 2) / line_len);
    if (lines > 240) lines = 240;
    if (lines < 60) lines = 60;
    /* horizontal map: the left half of a line occupies CAM_SPLIT_X100 % of its bytes
     * (measured with the colour bar), the right half the rest */
    static float xmap[GRID_W];
    static int xmap_ready;
    if (!xmap_ready) {
        const float split = (float)CAM_SPLIT_X100 / 100.0f;
        for (unsigned gx = 0; gx < GRID_W; ++gx) {
            float u = ((float)gx + 0.5f) / GRID_W;             /* 0..1 across the image */
            xmap[gx] = (u < 0.5f) ? u * 2.0f * split : split + (u - 0.5f) * 2.0f * (1.0f - split);
        }
        xmap_ready = 1;
    }
    uint8_t lo = 255, hi = 0;
    for (unsigned gy = 0; gy < GRID_H; ++gy) {
        unsigned first = gy * lines / GRID_H, last = (gy + 1) * lines / GRID_H;
        if (last <= first) last = first + 1;
        for (unsigned gx = 0; gx < GRID_W; ++gx) {
            float acc = 0;
            for (unsigned l = first; l < last; ++l) {
                float pos = ((float)l + xmap[gx]) * line_len;
                unsigned i = (unsigned)pos;
                if (i + 1 >= CAM_BYTES) i = CAM_BYTES - 2;
                float f = pos - (float)i;
                acc += raw[i] * (1.0f - f) + raw[i + 1] * f;
            }
            uint8_t v = (uint8_t)(acc / (float)(last - first) + 0.5f);
            unsigned x = CAM_FLIP_X ? GRID_W - 1 - gx : gx, y = CAM_FLIP_Y ? GRID_H - 1 - gy : gy;
            grid_raw[y * GRID_W + x] = v;
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
    }
    for (unsigned y = 0; y < COARSE_H; ++y)
        for (unsigned x = 0; x < COARSE_W; ++x) {
            const uint8_t *p = &grid_raw[(2 * y) * GRID_W + 2 * x];
            coarse[y * COARSE_W + x] = (uint8_t)((p[0] + p[1] + p[GRID_W] + p[GRID_W + 1] + 2) / 4);
        }
    /* the analysis uses coarse[] only, so grid_raw is stretched in place for the display */
    unsigned span = (hi > lo) ? (unsigned)(hi - lo) : 1u;
    for (unsigned i = 0; i < GRID_W * GRID_H; ++i)
        grid_raw[i] = (uint8_t)((unsigned)(grid_raw[i] - lo) * 253u / span);
}

/* connected blobs of "different from background" cells -> centroids (coarse cell units) */
typedef struct { float x, y; uint16_t cells; } Blob;
#define MAX_BLOBS  (MAX_PIGS + 3)            /* candidates, incl. not yet confirmed */
#define MAX_TRACKS (MAX_PIGS + 3)
static unsigned find_blobs(Blob *out, unsigned max)
{
    unsigned count = 0;
    memset(label, 0, COARSE_W * COARSE_H);
    for (unsigned start = 0; start < COARSE_W * COARSE_H; ++start) {
        if (label[start] || abs((int)coarse[start] - (int)background[start]) <= BLOB_LEVEL) continue;
        unsigned top = 0, cells = 0;
        float sx = 0, sy = 0;
        stack[top++] = (uint16_t)start;
        label[start] = 1;
        while (top) {
            unsigned c = stack[--top], x = c % COARSE_W, y = c / COARSE_W;
            ++cells; sx += (float)x; sy += (float)y;
            const int nb[4] = {(int)c - 1, (int)c + 1, (int)c - COARSE_W, (int)c + COARSE_W};
            const int ok[4] = {x > 0, x + 1 < COARSE_W, y > 0, y + 1 < COARSE_H};
            for (unsigned k = 0; k < 4; ++k) {
                if (!ok[k] || label[nb[k]]) continue;
                if (abs((int)coarse[nb[k]] - (int)background[nb[k]]) <= BLOB_LEVEL) continue;
                label[nb[k]] = 1;
                stack[top++] = (uint16_t)nb[k];
            }
        }
        if (cells < BLOB_MIN_CELLS) continue;
        Blob b = {sx / (float)cells, sy / (float)cells, (uint16_t)cells};
        if (count < max) out[count++] = b;
        else {                                  /* keep the largest blobs */
            unsigned small = 0;
            for (unsigned i = 1; i < max; ++i) if (out[i].cells < out[small].cells) small = i;
            if (b.cells > out[small].cells) out[small] = b;
        }
    }
    return count;
}

int vision_process(const uint8_t *raw, uint8_t *temp, uint32_t now, Scene *scene)
{
    label = temp;
    stack = (uint16_t *)(void *)(temp + ((COARSE_W * COARSE_H + 3u) & ~3u));
    if ((scene->frame & 7u) == 0) estimate_line(raw);
    build_grid(raw);
    ++scene->frame;
    scene->line_x100 = (uint16_t)(line_len * 100.0f);

    unsigned motion = 0;
    for (unsigned i = 0; i < COARSE_W * COARSE_H; ++i) {
        if (abs((int)coarse[i] - (int)previous[i]) > MOTION_LEVEL) ++motion;
        previous[i] = coarse[i];
    }
    scene->motion_cells = (uint16_t)motion;

    if (learn_frames) {                         /* (re)learn the empty floor */
        if (learn_frames == 20) memcpy(background, coarse, sizeof background);
        else for (unsigned i = 0; i < sizeof background; ++i)
            background[i] = (uint8_t)((background[i] + coarse[i] + 1) / 2);
        --learn_frames;
        scene->count = 0;
        return 1;
    }

    Blob blobs[MAX_BLOBS];
    unsigned n = find_blobs(blobs, MAX_BLOBS);

    /* smoke: change of the floor (cells that are not pigs) against the background */
    unsigned sum = 0, cells = 0;
    for (unsigned i = 0; i < COARSE_W * COARSE_H; ++i) {
        if (label[i]) continue;
        sum += (unsigned)abs((int)coarse[i] - (int)background[i]);
        ++cells;
        /* slow background update outside the pigs (lighting drift) */
        if ((scene->frame & 3u) == 0) {
            int d = (int)coarse[i] - (int)background[i];
            if (d > 0) background[i] += (uint8_t)((d + (1 << BG_LEARN_SHIFT) - 1) >> BG_LEARN_SHIFT);
            else if (d < 0) background[i] -= (uint8_t)((-d + (1 << BG_LEARN_SHIFT) - 1) >> BG_LEARN_SHIFT);
        }
    }
    unsigned level = cells ? sum / cells : 0;
    scene->smoke_level = (uint8_t)(level > 255 ? 255 : level);
    if (level >= SMOKE_ON) { if (smoke_count < SMOKE_PERSIST) ++smoke_count; }
    else if (level <= SMOKE_OFF) smoke_count = 0;
    if (smoke_count >= SMOKE_PERSIST) smoke_flag = 1;
    else if (smoke_count == 0) smoke_flag = 0;
    scene->smoke = smoke_flag;

    /* track pigs. Matching: repeatedly take the closest (blob, track) pair within 8 cm, so a
     * spurious blob cannot steal a pig's track. A new track is reported only after 3
     * consecutive sightings (filters one-frame blobs); a track is dropped after 10 misses. */
    uint8_t taken[MAX_TRACKS] = {0}, owner[MAX_BLOBS];
    for (unsigned b = 0; b < n; ++b) owner[b] = 0xff;
    for (;;) {
        int bb = -1, bt = -1;
        float bd = 8.0f;
        for (unsigned b = 0; b < n; ++b) {
            if (owner[b] != 0xff) continue;
            float x = (blobs[b].x + 0.5f) * BOX_X_CM / COARSE_W, y = (blobs[b].y + 0.5f) * BOX_Y_CM / COARSE_H;
            for (unsigned t = 0; t < MAX_TRACKS; ++t) {
                if (!tracks[t].used || taken[t]) continue;
                float d = hypotf(tracks[t].x - x, tracks[t].y - y);
                if (d < bd) { bd = d; bb = (int)b; bt = (int)t; }
            }
        }
        if (bb < 0) break;
        owner[bb] = (uint8_t)bt;
        taken[bt] = 1;
    }
    for (unsigned b = 0; b < n; ++b) {                     /* unmatched blobs open new tracks */
        if (owner[b] != 0xff) continue;
        int t = -1;
        for (unsigned k = 0; k < MAX_TRACKS; ++k) if (!tracks[k].used) { t = (int)k; break; }
        if (t < 0) continue;
        float x = (blobs[b].x + 0.5f) * BOX_X_CM / COARSE_W, y = (blobs[b].y + 0.5f) * BOX_Y_CM / COARSE_H;
        Track *n0 = &tracks[t];
        memset(n0, 0, sizeof *n0);
        n0->used = 1;
        n0->x = n0->ax = x; n0->y = n0->ay = y;
        n0->moved_ms = now;
        owner[b] = (uint8_t)t;
        taken[t] = 1;
    }
    scene->count = 0;
    for (unsigned b = 0; b < n; ++b) {
        if (owner[b] == 0xff) continue;
        Track *t = &tracks[owner[b]];
        float x = (blobs[b].x + 0.5f) * BOX_X_CM / COARSE_W, y = (blobs[b].y + 0.5f) * BOX_Y_CM / COARSE_H;
        t->missed = 0;
        t->x = 0.6f * t->x + 0.4f * x;
        t->y = 0.6f * t->y + 0.4f * y;
        /* moved = left a 4 cm circle around the anchor (camera jitter stays inside) */
        if (hypotf(t->x - t->ax, t->y - t->ay) > 4.0f) { t->moved_ms = now; t->ax = t->x; t->ay = t->y; }
        t->immobile = (uint8_t)(now - t->moved_ms >= IMMOBILE_MS);
        if (t->seen < 3) ++t->seen;
        if (t->seen < 3 || scene->count >= MAX_PIGS) continue;
        if (!t->id) {                                      /* smallest number not in use */
            uint8_t id = 1;
            for (int clash = 1; clash && id <= 9; ) {
                clash = 0;
                for (unsigned k = 0; k < MAX_TRACKS; ++k) if (tracks[k].used && tracks[k].id == id) { clash = 1; ++id; break; }
            }
            t->id = id;
        }
        Pig *p = &scene->pigs[scene->count++];
        p->id = t->id; p->immobile = t->immobile; p->cells = blobs[b].cells;
        p->x_cm = t->x; p->y_cm = t->y;
    }
    for (unsigned t = 0; t < MAX_TRACKS; ++t)
        if (tracks[t].used && !taken[t]) {
            if (tracks[t].seen < 3 || ++tracks[t].missed > 10) tracks[t].used = 0;
        }
    return 1;
}
