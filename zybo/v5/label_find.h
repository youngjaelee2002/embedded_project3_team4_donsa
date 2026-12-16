/* label_find.h - find the white number papers anywhere in the grey camera frame and read them.
 *
 * Pigs (boxes) may move: no fixed regions. Steps per frame:
 *   1. paper candidates = pixels brighter than their 61x61 neighbourhood mean by > LF_CONTRAST
 *   2. close 7x7, open 3x3, 8-connected pieces
 *   3. keep rectangle-like pieces (area, side, aspect, fill) -> minimum-area rotated rectangle
 *   4. cut the inside of the rectangle upright (bilinear), read it with digit_cnn
 * Papers that are not found are simply not reported (never guessed).
 *
 * Plain C, no malloc. Static buffers for up to LF_MAX_W x LF_MAX_H (~620 KB) -> put them in DDR.
 * Not reentrant: call from one task. Uses float (portTASK_USES_FLOATING_POINT).
 */
#pragma once
#include <stdint.h>

#define LF_MAX_W 320
#define LF_MAX_H 240
#define LF_MAX_LABELS 12

typedef struct {
    float cx, cy;       /* centre of the paper, frame pixels */
    float w, h;         /* paper size (w along the near-horizontal side) */
    float angle;        /* tilt in degrees, -45..45 */
    int number;         /* 1..6, 0 = paper found but no digit */
    float conf;         /* softmax share among 1..6 */
} DgLabel;

/* all papers in the frame. Returns how many were written to out[] (<= max). */
int label_find(const uint8_t *frame, int stride, int w, int h, DgLabel *out, int max);

/* number of the paper whose centre lies in [x0,x1) x [y0,y1) (e.g. the coughing zone), picking the
 * most confident one if there are several. Returns 1..6, or 0 if none. *conf may be NULL. */
int label_read_in(const uint8_t *frame, int stride, int w, int h,
                  int x0, int y0, int x1, int y1, float *conf);
