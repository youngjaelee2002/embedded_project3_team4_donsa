/* digit_cnn.c - see digit_cnn.h. Every step mirrors pig_digit.py (prep_roi, forward, pick). */
#include "digit_cnn.h"
#include "digit_target.h"
#include "digit_weights.h"
#include <math.h>
#include <string.h>

/* keep equal to pig_digit.py */
#define PAPER_SHRINK 7   /* default for digit_prepare (fixed box) */
#define MIN_PIECE    10
#define NEAR         0.35
#define FIT          20
#define MAX_PIX      (DG_MAX_SIDE * DG_MAX_SIDE)
#define MAX_COMP     2048

/* camdirect: static buffers in the DDR (.ddr_bss); nothing changes on the PC */
#ifdef CAMDIRECT_DIGIT_ZYBO
#define DIGIT_WORKSPACE __attribute__((section(".ddr_bss")))
#else
#define DIGIT_WORKSPACE
#endif

static uint8_t  blur[MAX_PIX] DIGIT_WORKSPACE;
static uint8_t  mask[MAX_PIX] DIGIT_WORKSPACE;
static uint8_t  keep[MAX_PIX] DIGIT_WORKSPACE;
static int32_t  label[MAX_PIX] DIGIT_WORKSPACE;
static int32_t  stack_[MAX_PIX] DIGIT_WORKSPACE;
static int32_t  comp_area[MAX_COMP] DIGIT_WORKSPACE;
static int16_t  comp_x0[MAX_COMP] DIGIT_WORKSPACE, comp_y0[MAX_COMP] DIGIT_WORKSPACE, comp_x1[MAX_COMP] DIGIT_WORKSPACE, comp_y1[MAX_COMP] DIGIT_WORKSPACE;

/* 8-connected components of mask[w*h] in scan order -> label[] (1..n), area and box per component */
static int components(int w, int h)
{
    int n = 0;
    memset(label, 0, sizeof(int32_t) * (size_t)(w * h));
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            int i = y * w + x;
            if (!mask[i] || label[i]) continue;
            if (n >= MAX_COMP) return n;
            int id = ++n, top = 0;
            int x0 = x, x1 = x, y0 = y, y1 = y, area = 0;
            label[i] = id;
            stack_[top++] = i;
            while (top) {
                int j = stack_[--top], cy = j / w, cx = j % w;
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
                        if (mask[k] && !label[k]) { label[k] = id; stack_[top++] = k; }
                    }
            }
            comp_area[id - 1] = area;
            comp_x0[id - 1] = (int16_t)x0; comp_x1[id - 1] = (int16_t)x1;
            comp_y0[id - 1] = (int16_t)y0; comp_y1[id - 1] = (int16_t)y1;
        }
    return n;
}

static int otsu(const uint8_t *img, int count)
{
    static double hist[256] DIGIT_WORKSPACE;              /* camdirect: static, 2 KB off the task stack */
    double total = count, sum_all = 0, w0 = 0, s0 = 0, best_v = -1.0;
    int best_t = 0;
    memset(hist, 0, sizeof hist);
    for (int i = 0; i < count; ++i) hist[img[i]] += 1.0;
    for (int t = 0; t < 256; ++t) sum_all += t * hist[t];
    for (int t = 0; t < 256; ++t) {
        w0 += hist[t];
        s0 += t * hist[t];
        double w1 = total - w0;
        if (w0 == 0 || w1 == 0) continue;
        double m0 = s0 / w0, m1 = (sum_all - s0) / w1, v = w0 * w1 * (m0 - m1) * (m0 - m1);
        if (v > best_v) { best_v = v; best_t = t; }
    }
    return best_t;
}

int digit_prepare(const uint8_t *frame, int stride, int frame_w, int frame_h,
                  int x, int y, int w, int h, uint8_t out28[28 * 28])
{
    return digit_prepare_ex(frame, stride, frame_w, frame_h, x, y, w, h, PAPER_SHRINK, out28);
}

int digit_prepare_ex(const uint8_t *frame, int stride, int frame_w, int frame_h,
                     int x, int y, int w, int h, int paper_shrink, uint8_t out28[28 * 28])
{
    /* clip the box to the frame and to the buffer size */
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > frame_w) w = frame_w - x;
    if (y + h > frame_h) h = frame_h - y;
    if (w > DG_MAX_SIDE) w = DG_MAX_SIDE;
    if (h > DG_MAX_SIDE) h = DG_MAX_SIDE;
    if (w < 3 || h < 3) return 0;

    /* 3x3 blur [1 2 1]x[1 2 1] / 16, edge replicated */
    static const int k3[3] = {1, 2, 1};
    for (int yy = 0; yy < h; ++yy)
        for (int xx = 0; xx < w; ++xx) {
            int acc = 0;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    int sy = yy + dy, sx = xx + dx;
                    if (sy < 0) sy = 0;
                    if (sy >= h) sy = h - 1;
                    if (sx < 0) sx = 0;
                    if (sx >= w) sx = w - 1;
                    acc += k3[dy + 1] * k3[dx + 1] * frame[(y + sy) * stride + (x + sx)];
                }
            blur[yy * w + xx] = (uint8_t)((acc + 8) >> 4);
        }
    int t = otsu(blur, w * h);

    /* white paper = largest bright piece; stay PAPER_SHRINK px inside its box */
    for (int i = 0; i < w * h; ++i) mask[i] = blur[i] > t;
    int n = components(w, h), paper = -1;
    for (int c = 0; c < n; ++c)
        if (paper < 0 || comp_area[c] > comp_area[paper]) paper = c;
    if (paper < 0) return 0;
    int ix0 = comp_x0[paper] + paper_shrink, iy0 = comp_y0[paper] + paper_shrink;
    int ix1 = comp_x1[paper] - paper_shrink, iy1 = comp_y1[paper] - paper_shrink;
    if (ix1 <= ix0 || iy1 <= iy0) return 0;

    /* ink inside the paper; keep the main stroke and the pieces close to it */
    for (int yy = 0; yy < h; ++yy)
        for (int xx = 0; xx < w; ++xx)
            mask[yy * w + xx] = xx >= ix0 && xx <= ix1 && yy >= iy0 && yy <= iy1 && blur[yy * w + xx] <= t;
    n = components(w, h);
    int main_c = -1;
    for (int c = 0; c < n; ++c)
        if (comp_area[c] >= MIN_PIECE && (main_c < 0 || comp_area[c] > comp_area[main_c])) main_c = c;
    if (main_c < 0) return 0;
    int mx0 = comp_x0[main_c], my0 = comp_y0[main_c], mx1 = comp_x1[main_c], my1 = comp_y1[main_c];
    int side = (mx1 - mx0 + 1) > (my1 - my0 + 1) ? (mx1 - mx0 + 1) : (my1 - my0 + 1);
    double m = NEAR * side;
    static uint8_t use[MAX_COMP] DIGIT_WORKSPACE;
    for (int c = 0; c < n; ++c)
        use[c] = comp_area[c] >= MIN_PIECE &&
                 comp_x0[c] < mx1 + 1 + m && comp_x1[c] + 1 > mx0 - m &&
                 comp_y0[c] < my1 + 1 + m && comp_y1[c] + 1 > my0 - m;
    int x0 = w, y0 = h, x1 = -1, y1 = -1;
    for (int i = 0; i < w * h; ++i) {
        keep[i] = (label[i] && use[label[i] - 1]) ? 255 : 0;
        if (keep[i]) {
            int cx = i % w, cy = i / w;
            if (cx < x0) x0 = cx;
            if (cx > x1) x1 = cx;
            if (cy < y0) y0 = cy;
            if (cy > y1) y1 = cy;
        }
    }
    if (x1 < 0) return 0;

    /* scale to fit FIT x FIT (area average, integer), place in the middle of 28 x 28 */
    int bw = x1 - x0 + 1, bh = y1 - y0 + 1;
    double s = (double)FIT / (bw > bh ? bw : bh);
    int ow = (int)(bw * s + 0.5), oh = (int)(bh * s + 0.5);
    if (ow < 1) ow = 1;
    if (oh < 1) oh = 1;
    static int32_t img[28 * 28] DIGIT_WORKSPACE;
    memset(img, 0, sizeof img);
    int oy0 = (28 - oh) / 2, ox0 = (28 - ow) / 2;
    for (int oy = 0; oy < oh; ++oy) {
        int sy0 = oy * bh / oh, sy1 = (oy + 1) * bh / oh;
        if (sy1 <= sy0) sy1 = sy0 + 1;
        for (int ox = 0; ox < ow; ++ox) {
            int sx0 = ox * bw / ow, sx1 = (ox + 1) * bw / ow;
            if (sx1 <= sx0) sx1 = sx0 + 1;
            int sum = 0, cnt = 0;
            for (int yy = sy0; yy < sy1; ++yy)
                for (int xx = sx0; xx < sx1; ++xx) { sum += keep[(y0 + yy) * w + x0 + xx]; ++cnt; }
            img[(oy0 + oy) * 28 + ox0 + ox] = sum / cnt;
        }
    }

    /* centre of mass -> (14, 14), integer shift */
    long long m00 = 0, m10 = 0, m01 = 0;
    for (int yy = 0; yy < 28; ++yy)
        for (int xx = 0; xx < 28; ++xx) {
            int v = img[yy * 28 + xx];
            m00 += v; m10 += (long long)xx * v; m01 += (long long)yy * v;
        }
    if (m00 == 0) return 0;
    int sx = (int)floor(14.0 - (double)m10 / (double)m00 + 0.5);
    int sy = (int)floor(14.0 - (double)m01 / (double)m00 + 0.5);
    for (int yy = 0; yy < 28; ++yy)
        for (int xx = 0; xx < 28; ++xx) {
            int fy = yy - sy, fx = xx - sx;
            out28[yy * 28 + xx] = (fy >= 0 && fy < 28 && fx >= 0 && fx < 28) ? (uint8_t)img[fy * 28 + fx] : 0;
        }
    return 1;
}

void digit_logits(const uint8_t in28[28 * 28], float logits[10])
{
    static float x[28 * 28] DIGIT_WORKSPACE, c1[8 * 26 * 26] DIGIT_WORKSPACE, p1[8 * 13 * 13] DIGIT_WORKSPACE, c2[16 * 11 * 11] DIGIT_WORKSPACE, p2[16 * 5 * 5] DIGIT_WORKSPACE;
    for (int i = 0; i < 28 * 28; ++i) x[i] = (float)in28[i] / 255.0f;
    /* conv1 3x3, 1 -> 8, ReLU */
    for (int c = 0; c < 8; ++c)
        for (int yy = 0; yy < 26; ++yy)
            for (int xx = 0; xx < 26; ++xx) {
                float acc = DG_C1_B[c];
                for (int dy = 0; dy < 3; ++dy)
                    for (int dx = 0; dx < 3; ++dx)
                        acc += DG_C1_W[c * 9 + dy * 3 + dx] * x[(yy + dy) * 28 + xx + dx];
                c1[(c * 26 + yy) * 26 + xx] = acc > 0 ? acc : 0;
            }
    /* maxpool 2 */
    for (int c = 0; c < 8; ++c)
        for (int yy = 0; yy < 13; ++yy)
            for (int xx = 0; xx < 13; ++xx) {
                const float *b = &c1[(c * 26 + 2 * yy) * 26 + 2 * xx];
                float v = b[0];
                if (b[1] > v) v = b[1];
                if (b[26] > v) v = b[26];
                if (b[27] > v) v = b[27];
                p1[(c * 13 + yy) * 13 + xx] = v;
            }
    /* conv2 3x3, 8 -> 16, ReLU */
    for (int c = 0; c < 16; ++c)
        for (int yy = 0; yy < 11; ++yy)
            for (int xx = 0; xx < 11; ++xx) {
                float acc = DG_C2_B[c];
                for (int k = 0; k < 8; ++k)
                    for (int dy = 0; dy < 3; ++dy)
                        for (int dx = 0; dx < 3; ++dx)
                            acc += DG_C2_W[((c * 8 + k) * 3 + dy) * 3 + dx] * p1[(k * 13 + yy + dy) * 13 + xx + dx];
                c2[(c * 11 + yy) * 11 + xx] = acc > 0 ? acc : 0;
            }
    /* maxpool 2 (floor: row/col 10 dropped) */
    for (int c = 0; c < 16; ++c)
        for (int yy = 0; yy < 5; ++yy)
            for (int xx = 0; xx < 5; ++xx) {
                const float *b = &c2[(c * 11 + 2 * yy) * 11 + 2 * xx];
                float v = b[0];
                if (b[1] > v) v = b[1];
                if (b[11] > v) v = b[11];
                if (b[12] > v) v = b[12];
                p2[(c * 5 + yy) * 5 + xx] = v;
            }
    /* fully connected 400 -> 10 */
    for (int o = 0; o < 10; ++o) {
        float acc = DG_FC_B[o];
        for (int i = 0; i < 400; ++i) acc += DG_FC_W[o * 400 + i] * p2[i];
        logits[o] = acc;
    }
}

int digit_read(const uint8_t *frame, int stride, int frame_w, int frame_h,
               int x, int y, int w, int h, float *confidence)
{
    static uint8_t img28[28 * 28] DIGIT_WORKSPACE;
    float z[10];
    if (confidence) *confidence = 0.0f;
    if (!digit_prepare(frame, stride, frame_w, frame_h, x, y, w, h, img28)) return 0;
    digit_logits(img28, z);
    int best = 1;                                   /* only pig numbers 1..6 are possible */
    for (int d = 2; d <= 6; ++d)
        if (z[d] > z[best]) best = d;
    double sum = 0.0;
    for (int d = 1; d <= 6; ++d) sum += exp((double)z[d] - (double)z[best]);
    if (confidence) *confidence = (float)(1.0 / sum);
    return best;
}
