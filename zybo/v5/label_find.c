/* label_find.c - see label_find.h */
#include "label_find.h"
#include "digit_cnn.h"
#include "digit_target.h"
#include <math.h>
#include <string.h>

#define LF_BLUR      61      /* neighbourhood for the local mean (odd) */
#define LF_CONTRAST  10      /* paper must be this much brighter than the local mean */
#define LF_MIN_AREA  600     /* pixels */
#define LF_MAX_AREA  5000
#define LF_MIN_SIDE  22.0f   /* px, shorter side of the rectangle */
#define LF_MAX_ASPECT 1.8f
#define LF_MIN_FILL  0.75f   /* piece area / rectangle area */
#define LF_MARGIN_X  0.10f   /* cut this share (+1 px) off each side before reading */
#define LF_MARGIN_Y  0.08f

#define NPIX (LF_MAX_W * LF_MAX_H)

/* camdirect: static buffers in the DDR (.ddr_bss); nothing changes on the PC */
#ifdef CAMDIRECT_DIGIT_ZYBO
#define LF_WORKSPACE __attribute__((section(".ddr_bss")))
#else
#define LF_WORKSPACE
#endif
static uint8_t  m1[NPIX] LF_WORKSPACE, m2[NPIX] LF_WORKSPACE;
static uint16_t lab[NPIX] LF_WORKSPACE;
static int32_t  stk[NPIX] LF_WORKSPACE;
static uint32_t colsum[LF_MAX_W] LF_WORKSPACE;
static uint16_t rowbox[LF_MAX_W] LF_WORKSPACE;
static uint8_t  patch[DG_MAX_SIDE * DG_MAX_SIDE] LF_WORKSPACE;

/* horizontal box sum of one row (window LF_BLUR, clipped at the borders) */
static void row_box(const uint8_t *row, int w, uint16_t *out)
{
    int r = LF_BLUR / 2, s = 0;
    for (int x = 0; x <= r && x < w; ++x) s += row[x];
    for (int x = 0; x < w; ++x) {
        out[x] = (uint16_t)s;
        if (x + r + 1 < w) s += row[x + r + 1];
        if (x - r >= 0) s -= row[x - r];
    }
}

/* m1 = frame > local mean + LF_CONTRAST */
static void local_bright(const uint8_t *f, int stride, int w, int h)
{
    int r = LF_BLUR / 2;
    memset(colsum, 0, sizeof(uint32_t) * (size_t)w);
    for (int y = 0; y <= r && y < h; ++y) {
        row_box(f + y * stride, w, rowbox);
        for (int x = 0; x < w; ++x) colsum[x] += rowbox[x];
    }
    for (int y = 0; y < h; ++y) {
        int ny = (y + r < h ? y + r : h - 1) - (y - r > 0 ? y - r : 0) + 1;
        for (int x = 0; x < w; ++x) {
            int nx = (x + r < w ? x + r : w - 1) - (x - r > 0 ? x - r : 0) + 1;
            int mean = (int)(colsum[x] / (uint32_t)(nx * ny));
            m1[y * w + x] = (int)f[y * stride + x] - mean > LF_CONTRAST;
        }
        if (y + r + 1 < h) { row_box(f + (y + r + 1) * stride, w, rowbox); for (int x = 0; x < w; ++x) colsum[x] += rowbox[x]; }
        if (y - r >= 0)    { row_box(f + (y - r) * stride, w, rowbox);     for (int x = 0; x < w; ++x) colsum[x] -= rowbox[x]; }
    }
}

/* square max (dilate) or min (erode) filter of size k, separable; outside pixels are ignored */
static void morph(uint8_t *a, uint8_t *tmp, int w, int h, int k, int dilate)
{
    int r = k / 2;
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            int v = dilate ? 0 : 1;
            for (int d = -r; d <= r; ++d) {
                int xx = x + d;
                if (xx < 0 || xx >= w) continue;
                int p = a[y * w + xx];
                if (dilate ? p > v : p < v) v = p;
            }
            tmp[y * w + x] = (uint8_t)v;
        }
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            int v = dilate ? 0 : 1;
            for (int d = -r; d <= r; ++d) {
                int yy = y + d;
                if (yy < 0 || yy >= h) continue;
                int p = tmp[yy * w + x];
                if (dilate ? p > v : p < v) v = p;
            }
            a[y * w + x] = (uint8_t)v;
        }
}

typedef struct { float x, y; } P2;

static float cross(P2 o, P2 a, P2 b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); }

/* points are already sorted by x then y? no: sort by (x, y) with insertion sort (<= 2*H points) */
static int hull(P2 *p, int n, P2 *out)
{
    for (int i = 1; i < n; ++i) {
        P2 v = p[i];
        int j = i - 1;
        while (j >= 0 && (p[j].x > v.x || (p[j].x == v.x && p[j].y > v.y))) { p[j + 1] = p[j]; --j; }
        p[j + 1] = v;
    }
    int k = 0;
    for (int i = 0; i < n; ++i) {                       /* Andrew's monotone chain */
        while (k >= 2 && cross(out[k - 2], out[k - 1], p[i]) <= 0) --k;
        out[k++] = p[i];
    }
    for (int i = n - 2, t = k + 1; i >= 0; --i) {
        while (k >= t && cross(out[k - 2], out[k - 1], p[i]) <= 0) --k;
        out[k++] = p[i];
    }
    return k - 1;
}

/* minimum-area rectangle of a convex polygon (rotating over its edges) */
static void min_rect(const P2 *hp, int n, DgLabel *r)
{
    float best = 1e30f;
    for (int i = 0; i < n; ++i) {
        P2 a = hp[i], b = hp[(i + 1) % n];
        float dx = b.x - a.x, dy = b.y - a.y, len = sqrtf(dx * dx + dy * dy);
        if (len < 1e-6f) continue;
        float ux = dx / len, uy = dy / len;
        float min1 = 1e30f, max1 = -1e30f, min2 = 1e30f, max2 = -1e30f;
        for (int j = 0; j < n; ++j) {
            float s = hp[j].x * ux + hp[j].y * uy, t = -hp[j].x * uy + hp[j].y * ux;
            if (s < min1) min1 = s;
            if (s > max1) max1 = s;
            if (t < min2) min2 = t;
            if (t > max2) max2 = t;
        }
        float area = (max1 - min1) * (max2 - min2);
        if (area < best) {
            best = area;
            float s = (min1 + max1) / 2, t = (min2 + max2) / 2;
            r->cx = s * ux - t * uy;
            r->cy = s * uy + t * ux;
            r->w = max1 - min1;
            r->h = max2 - min2;
            r->angle = atan2f(uy, ux) * 57.29578f;
        }
    }
    /* smallest turn: |angle| <= 45, w = side closest to horizontal (never upside down) */
    while (r->angle > 45.0f)  { r->angle -= 90.0f; float t = r->w; r->w = r->h; r->h = t; }
    while (r->angle < -45.0f) { r->angle += 90.0f; float t = r->w; r->w = r->h; r->h = t; }
}

/* cut the inside of the rectangle upright into patch[] and read it */
static void read_label(const uint8_t *f, int stride, int w, int h, DgLabel *r)
{
    float mx = r->w * LF_MARGIN_X + 1.0f, my = r->h * LF_MARGIN_Y + 1.0f;
    int pw = (int)(r->w - 2 * mx), ph = (int)(r->h - 2 * my);
    r->number = 0;
    r->conf = 0.0f;
    if (pw < 8 || ph < 8) return;
    if (pw > DG_MAX_SIDE) pw = DG_MAX_SIDE;
    if (ph > DG_MAX_SIDE) ph = DG_MAX_SIDE;
    float a = r->angle * 0.017453293f, c = cosf(a), s = sinf(a);
    for (int v = 0; v < ph; ++v)
        for (int u = 0; u < pw; ++u) {
            float du = (float)u - (pw - 1) * 0.5f, dv = (float)v - (ph - 1) * 0.5f;
            float sx = r->cx + du * c - dv * s, sy = r->cy + du * s + dv * c;
            int x0 = (int)floorf(sx), y0 = (int)floorf(sy);
            float fx = sx - x0, fy = sy - y0, acc = 0.0f;
            for (int k = 0; k < 4; ++k) {               /* bilinear, white outside the frame */
                int xx = x0 + (k & 1), yy = y0 + (k >> 1);
                float wgt = ((k & 1) ? fx : 1 - fx) * ((k >> 1) ? fy : 1 - fy);
                acc += wgt * ((xx >= 0 && xx < w && yy >= 0 && yy < h) ? f[yy * stride + xx] : 255);
            }
            patch[v * pw + u] = (uint8_t)(acc + 0.5f);
        }
    static uint8_t img[28 * 28] LF_WORKSPACE;           /* v5: static, 784 B off the task stack */
    float z[10];
    if (!digit_prepare_ex(patch, pw, pw, ph, 0, 0, pw, ph, 0, img)) return;
    digit_logits(img, z);
    int best = 1;
    for (int d = 2; d <= 6; ++d)
        if (z[d] > z[best]) best = d;
    double sum = 0.0;
    for (int d = 1; d <= 6; ++d) sum += exp((double)z[d] - (double)z[best]);
    r->number = best;
    r->conf = (float)(1.0 / sum);
}

int label_find(const uint8_t *frame, int stride, int w, int h, DgLabel *out, int max)
{
    if (w > LF_MAX_W || h > LF_MAX_H) return 0;
    local_bright(frame, stride, w, h);
    morph(m1, m2, w, h, 7, 1);                          /* close: fill the ink inside the paper */
    morph(m1, m2, w, h, 7, 0);
    morph(m1, m2, w, h, 3, 0);                          /* open: drop thin bright bits */
    morph(m1, m2, w, h, 3, 1);

    memset(lab, 0, sizeof(uint16_t) * (size_t)(w * h));
    int n = 0, found = 0;
    static P2 pts[2 * LF_MAX_H + 2] LF_WORKSPACE, hp[2 * LF_MAX_H + 4] LF_WORKSPACE;
    for (int i0 = 0; i0 < w * h; ++i0) {
        if (!m1[i0] || lab[i0]) continue;
        if (n == 65535) break;
        uint16_t id = (uint16_t)++n;
        int top = 0, area = 0, x0 = w, x1 = -1, y0 = h, y1 = -1;
        lab[i0] = id;
        stk[top++] = i0;
        while (top) {
            int j = stk[--top], cy = j / w, cx = j % w;
            ++area;
            if (cx < x0) x0 = cx;
            if (cx > x1) x1 = cx;
            if (cy < y0) y0 = cy;
            if (cy > y1) y1 = cy;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    int ny = cy + dy, nx = cx + dx;
                    if (ny < 0 || ny >= h || nx < 0 || nx >= w) continue;
                    int k = ny * w + nx;
                    if (m1[k] && !lab[k]) { lab[k] = id; stk[top++] = k; }
                }
        }
        if (area <= LF_MIN_AREA || area >= LF_MAX_AREA || found >= max) continue;
        /* outline points: leftmost and rightmost pixel of each row -> convex hull */
        int np = 0;
        for (int y = y0; y <= y1; ++y) {
            int lx = -1, rx = -1;
            for (int x = x0; x <= x1; ++x)
                if (lab[y * w + x] == id) { if (lx < 0) lx = x; rx = x; }
            if (lx < 0) continue;
            pts[np++] = (P2){(float)lx, (float)y};
            if (rx != lx) pts[np++] = (P2){(float)rx, (float)y};
        }
        if (np < 3) continue;
        int nh = hull(pts, np, hp);
        if (nh < 3) continue;
        DgLabel r;
        min_rect(hp, nh, &r);
        float lo = r.w < r.h ? r.w : r.h, hi = r.w < r.h ? r.h : r.w;
        if (lo < LF_MIN_SIDE || hi / lo > LF_MAX_ASPECT || (float)area / (r.w * r.h) < LF_MIN_FILL) continue;
        read_label(frame, stride, w, h, &r);
        out[found++] = r;
    }
    return found;
}

int label_read_in(const uint8_t *frame, int stride, int w, int h,
                  int x0, int y0, int x1, int y1, float *conf)
{
    DgLabel l[LF_MAX_LABELS];
    int n = label_find(frame, stride, w, h, l, LF_MAX_LABELS), best = -1;
    for (int i = 0; i < n; ++i)
        if (l[i].number && l[i].cx >= x0 && l[i].cx < x1 && l[i].cy >= y0 && l[i].cy < y1 &&
            (best < 0 || l[i].conf > l[best].conf))
            best = i;
    if (conf) *conf = best < 0 ? 0.0f : l[best].conf;
    return best < 0 ? 0 : l[best].number;
}
