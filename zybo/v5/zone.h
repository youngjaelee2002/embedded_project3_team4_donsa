#pragma once
/* Cough zone from the three microphones: the teammate's ZONE6 method (zybo_zone6/app/zone.h,
 * checked on the real board with 6 zones), generalised to cols x rows zones that can be
 * changed at run time, so the finest usable layout can be measured.
 *   - keep the ZONE_KEEP loudest non-clipped 256-frame DMA blocks of the window
 *   - per block, normalised correlation of first differences for the pairs 01 02 12
 *   - each zone: 7x7 candidate points, predicted delays, linearly interpolated correlation,
 *     zone score = mean of its 3 best points; best point also kept for display */
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "config.h"

enum { ZONE_KEEP = 4, ZONE_LAG = 26, ZONE_GRID = 7, ZONE_FRAMES = 256, ZONE_MAX = 24 };

typedef struct { uint32_t power; int16_t data[ZONE_FRAMES][3]; } ZoneSlice;
typedef struct {
    uint8_t first, second, used, reason;     /* reason: 0 ok, 1 LOW_PEAK, 2 NO_COMMON, 3 WEAK, 4 CLOSE */
    int16_t score, runner;                   /* x1000 (correlation, not a probability) */
    float x, y;                              /* best candidate point, cm */
} ZoneResult;
enum { ZR_OK, ZR_LOW_PEAK, ZR_NO_COMMON, ZR_WEAK, ZR_CLOSE };

static const uint8_t zone_layouts[][2] = {{2, 3}, {3, 3}, {3, 4}, {4, 4}, {4, 6}};   /* cols x rows */
#define ZONE_LAYOUTS (sizeof zone_layouts / sizeof zone_layouts[0])

/* 6 KB, CPU only: high OCM (replaces the old TDoA ring + snapshot) */
static ZoneSlice zone_slices[ZONE_KEEP] __attribute__((section(".high_bss"), aligned(8)));

static void zone_clear(void) { for (int i = 0; i < ZONE_KEEP; ++i) zone_slices[i].power = 0; }

/* level = smallest of the three channel powers: a block counts only if all mics hear it */
static void zone_keep(const int32_t data[ZONE_FRAMES][3], uint32_t level)
{
    int k = 0;
    for (int i = 1; i < ZONE_KEEP; ++i) if (zone_slices[i].power < zone_slices[k].power) k = i;
    if (level <= zone_slices[k].power) return;
    zone_slices[k].power = level;
    for (int i = 0; i < ZONE_FRAMES; ++i)
        for (int c = 0; c < 3; ++c) zone_slices[k].data[i][c] = (int16_t)(data[i][c] / 256);
}

/* positive lag: the second microphone hears the sound later; first differences remove DC */
static float zone_corr(const int16_t a[ZONE_FRAMES][3], int x, int y, int lag)
{
    int64_t aa = 0, bb = 0, ab = 0;
    for (int i = ZONE_LAG + 1; i < ZONE_FRAMES - ZONE_LAG; ++i) {
        int32_t u = a[i][x] - a[i - 1][x];
        int32_t v = a[i + lag][y] - a[i + lag - 1][y];
        aa += (int64_t)u * u; bb += (int64_t)v * v; ab += (int64_t)u * v;
    }
    return aa < 1000 || bb < 1000 ? 0.0f : (float)ab / sqrtf((float)aa * (float)bb);
}

static float zone_at(const float *p, float lag)
{
    float t = lag + ZONE_LAG;
    if (t < 0 || t > 2 * ZONE_LAG) return 0.0f;
    int i = (int)t;
    return i == 2 * ZONE_LAG ? p[i] : p[i] + (t - (float)i) * (p[i + 1] - p[i]);
}

static float zone_score(int z, int cols, int rows, float r[3][2 * ZONE_LAG + 1], float *bx, float *by)
{
    static const float mic[3][2] = {{MIC1_X_CM, MIC1_Y_CM}, {MIC2_X_CM, MIC2_Y_CM}, {MIC3_X_CM, MIC3_Y_CM}};
    const float k = (float)AUDIO_HZ / 34300.0f, dz = SOURCE_Z_CM - MIC_Z_CM;
    float top[3] = {-4, -4, -4}, best = -4;
    for (int j = 0; j < ZONE_GRID; ++j)
        for (int i = 0; i < ZONE_GRID; ++i) {
            float x = ((float)(z % cols) + (i + 0.5f) / ZONE_GRID) * (BOX_X_CM / cols);
            float y = ((float)(z / cols) + (j + 0.5f) / ZONE_GRID) * (BOX_Y_CM / rows);
            float d[3];
            for (int c = 0; c < 3; ++c) {
                float dx = x - mic[c][0], dy = y - mic[c][1];
                d[c] = sqrtf(dx * dx + dy * dy + dz * dz) * k;
            }
            float v = zone_at(r[0], d[1] - d[0]) + zone_at(r[1], d[2] - d[0]) + zone_at(r[2], d[2] - d[1]);
            if (v > best) { best = v; *bx = x; *by = y; }
            for (int t = 0; t < 3; ++t) if (v > top[t]) { float tmp = top[t]; top[t] = v; v = tmp; }
        }
    return (top[0] + top[1] + top[2]) / 9.0f;
}

static ZoneResult zone_classify(int cols, int rows, uint32_t peak)
{
    static float r[3][2 * ZONE_LAG + 1] __attribute__((section(".high_bss")));   /* high OCM: low is full */
    ZoneResult res = {0};
    if (peak <= ZONE_MIN_PEAK) { res.reason = ZR_LOW_PEAK; return res; }
    memset(r, 0, sizeof r);
    for (int i = 0; i < ZONE_KEEP; ++i) {
        if (!zone_slices[i].power) continue;
        ++res.used;
        for (int l = -ZONE_LAG; l <= ZONE_LAG; ++l) {
            r[0][l + ZONE_LAG] += zone_corr(zone_slices[i].data, 0, 1, l);
            r[1][l + ZONE_LAG] += zone_corr(zone_slices[i].data, 0, 2, l);
            r[2][l + ZONE_LAG] += zone_corr(zone_slices[i].data, 1, 2, l);
        }
    }
    if (res.used < 2) { res.reason = ZR_NO_COMMON; return res; }
    float best = -2, next = -2;
    for (int z = 0; z < cols * rows; ++z) {
        float x = 0, y = 0;
        float v = zone_score(z, cols, rows, r, &x, &y) / res.used;
        if (v > best) {
            next = best; res.second = res.first;
            best = v; res.first = (uint8_t)(z + 1); res.x = x; res.y = y;
        } else if (v > next) { next = v; res.second = (uint8_t)(z + 1); }
    }
    res.score = (int16_t)(best * 1000);
    res.runner = (int16_t)(next * 1000);
    if (best < ZONE_MIN_SCORE) res.reason = ZR_WEAK;
    else if (best - next < ZONE_MIN_GAP) res.reason = ZR_CLOSE;
    return res;
}
