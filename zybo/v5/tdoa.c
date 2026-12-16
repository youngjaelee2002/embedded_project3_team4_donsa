#include "tdoa.h"
#include "config.h"
#include <math.h>
#include <string.h>

/* GCC-PHAT time differences for the three microphone pairs, then a grid search over the
 * box floor for the point whose distance differences fit best.  Works on a short
 * snapshot (TDOA_N frames, 3 channels) around the loudest part of the cough. */

#define N TDOA_N
#define SPEED_CM_S 34300.0f
#define CM_PER_SAMPLE (SPEED_CM_S / AUDIO_HZ)
#define MAX_LAG 34                      /* > longest mic distance (63 cm) / 2.15 cm */

typedef struct { float r, i; } Cx;

static void fft(Cx *a, int inverse)
{
    for (unsigned i = 1, j = 0; i < N; ++i) {
        unsigned bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { Cx t = a[i]; a[i] = a[j]; a[j] = t; }
    }
    for (unsigned len = 2; len <= N; len <<= 1) {
        float ang = (inverse ? 6.283185307f : -6.283185307f) / (float)len;
        float wr0 = cosf(ang), wi0 = sinf(ang);
        for (unsigned i = 0; i < N; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (unsigned k = 0; k < len / 2; ++k) {
                Cx u = a[i + k], v = a[i + k + len / 2];
                float vr = v.r * wr - v.i * wi, vi = v.r * wi + v.i * wr;
                a[i + k].r = u.r + vr; a[i + k].i = u.i + vi;
                a[i + k + len / 2].r = u.r - vr; a[i + k + len / 2].i = u.i - vi;
                float t = wr * wr0 - wi * wi0;
                wi = wr * wi0 + wi * wr0; wr = t;
            }
        }
    }
}

/* delay of channel b relative to channel a, in samples (positive: b hears later) */
static float pair_delay(const Cx *A, const Cx *B, Cx *c)
{
    for (unsigned k = 0; k < N; ++k) {
        float r = B[k].r * A[k].r + B[k].i * A[k].i;     /* B * conj(A) */
        float v = B[k].i * A[k].r - B[k].r * A[k].i;
        float m = sqrtf(r * r + v * v);
        if (m > 1e-12f) { c[k].r = r / m; c[k].i = v / m; } else { c[k].r = c[k].i = 0; }
    }
    fft(c, 1);
    int best = 0; float bv = -1e30f;
    for (int d = -MAX_LAG; d <= MAX_LAG; ++d) {
        float v = c[(unsigned)(d + N) % N].r;
        if (v > bv) { bv = v; best = d; }
    }
    /* parabolic refinement */
    float y0 = c[(unsigned)(best - 1 + N) % N].r, y2 = c[(unsigned)(best + 1 + N) % N].r;
    float den = y0 - 2 * bv + y2;
    float frac = (fabsf(den) > 1e-12f) ? 0.5f * (y0 - y2) / den : 0.0f;
    if (frac > 0.5f) frac = 0.5f;
    if (frac < -0.5f) frac = -0.5f;
    return (float)best + frac;
}

int tdoa_locate(const int16_t snap[][3], void *scratch, unsigned scratch_bytes, TdoaResult *out)
{
    static const float mic[3][2] = {{MIC1_X_CM, MIC1_Y_CM}, {MIC2_X_CM, MIC2_Y_CM}, {MIC3_X_CM, MIC3_Y_CM}};
    if (scratch_bytes < 4u * N * sizeof(Cx)) return 0;
    Cx *s[3], *c;
    s[0] = (Cx *)scratch; s[1] = s[0] + N; s[2] = s[1] + N; c = s[2] + N;
    for (unsigned ch = 0; ch < 3; ++ch) {
        float mean = 0;
        for (unsigned i = 0; i < N; ++i) mean += snap[i][ch];
        mean /= (float)N;
        for (unsigned i = 0; i < N; ++i) {
            float w = 0.5f - 0.5f * cosf(6.283185307f * (float)i / (float)(N - 1));   /* Hann */
            s[ch][i].r = ((float)snap[i][ch] - mean) * w;
            s[ch][i].i = 0;
        }
        fft(s[ch], 0);
    }
    float d01 = pair_delay(s[0], s[1], c) * CM_PER_SAMPLE;   /* dist1 - dist0 */
    float d02 = pair_delay(s[0], s[2], c) * CM_PER_SAMPLE;   /* dist2 - dist0 */
    float d12 = pair_delay(s[1], s[2], c) * CM_PER_SAMPLE;   /* dist2 - dist1 */
    float best = 1e30f, bx = 0, by = 0;
    const float dz = SOURCE_Z_CM - MIC_Z_CM;
    for (float y = 0; y <= BOX_Y_CM; y += 1.0f)
        for (float x = 0; x <= BOX_X_CM; x += 1.0f) {
            float r[3];
            for (unsigned m = 0; m < 3; ++m) {
                float dx = x - mic[m][0], dy = y - mic[m][1];
                r[m] = sqrtf(dx * dx + dy * dy + dz * dz);
            }
            float e1 = (r[1] - r[0]) - d01, e2 = (r[2] - r[0]) - d02, e3 = (r[2] - r[1]) - d12;
            float e = e1 * e1 + e2 * e2 + e3 * e3;
            if (e < best) { best = e; bx = x; by = y; }
        }
    out->x_cm = bx;
    out->y_cm = by;
    out->error_cm = sqrtf(best / 3.0f);
    out->d01_cm = d01; out->d02_cm = d02; out->d12_cm = d12;
    return 1;
}
