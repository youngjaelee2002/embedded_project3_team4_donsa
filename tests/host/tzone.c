/* zone.h on synthetic delayed noise (same generator as zybo_zone6/tests/zones.c), every layout,
 * zone centres + random points with extra per-mic noise */
#include <stdio.h>
#define __attribute__(x)
#include "zone.h"
static uint32_t seed = 921;
static float noise(void) { seed = 1664525 * seed + 1013904223; return (int32_t)seed / 2147483648.f; }
static ZoneResult run(float x, float y, int cols, int rows, float extra)
{
    zone_clear();
    float mx[] = {MIC1_X_CM, MIC2_X_CM, MIC3_X_CM}, my[] = {MIC1_Y_CM, MIC2_Y_CM, MIC3_Y_CM};
    for (int b = 0; b < 7; b++) {
        int32_t a[256][3]; float w[330];
        for (int i = 0; i < 330; i++) w[i] = noise();
        for (int c = 0; c < 3; c++) {
            double d = hypot(MIC_Z_CM - SOURCE_Z_CM, hypot(x - mx[c], y - my[c])) * AUDIO_HZ / 34300.0;
            for (int i = 0; i < 256; i++) {
                double t = i + 60 - d; int j = (int)t;
                a[i][c] = (int)((w[j] + (t - j) * (w[j + 1] - w[j])) * (250000 + 50000 * c) + noise() * 12000 * extra);
            }
        }
        zone_keep(a, b + 1);
    }
    return zone_classify(cols, rows, 100000);
}
int main(void)
{
    for (unsigned L = 0; L < ZONE_LAYOUTS; ++L) {
        int cols = zone_layouts[L][0], rows = zone_layouts[L][1], n = cols * rows;
        for (float extra = 1; extra <= 8; extra *= 2) {
            int centre = 0, unk = 0, wrong = 0, tot = 0;
            for (int z = 0; z < n; z++) {
                ZoneResult r = run((z % cols + .5f) * 40.f / cols, (z / cols + .5f) * 60.f / rows, cols, rows, extra);
                centre += r.first == z + 1 && !r.reason;
            }
            for (int k = 0; k < 120; k++) {                       /* random points */
                float x = 1 + 38 * (noise() * .5f + .5f), y = 1 + 58 * (noise() * .5f + .5f);
                int truth = (int)(x / (40.f / cols)) + cols * (int)(y / (60.f / rows)) + 1;
                ZoneResult r = run(x, y, cols, rows, extra);
                ++tot; if (r.reason) ++unk; else if (r.first != truth) ++wrong;
            }
            printf("%dx%d noise x%-2.0f centres %2d/%2d | random: ok %3d%%  unknown %3d%%  wrong %3d%%\n", cols, rows,
                   extra, centre, n, 100 * (tot - unk - wrong) / tot, 100 * unk / tot, 100 * wrong / tot);
        }
    }
    return 0;
}
