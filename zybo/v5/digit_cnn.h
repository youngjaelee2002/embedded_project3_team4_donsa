/* digit_cnn.h - read the pig number (1..6) painted on a box, from the grey camera frame.
 *
 * Plain C, no OpenCV, no malloc. Static buffers (about 100 KB with DG_MAX_SIDE 80) -> put them in DDR.
 * The steps match pig_digit.py prep_roi()/forward() exactly, so a PC test predicts the board.
 *
 *   frame  : 8-bit grey image, `stride` bytes per line, frame_w x frame_h pixels
 *   x,y,w,h: box of one pig in frame pixels (clipped to the frame; at most DG_MAX_SIDE each side)
 *
 * Not reentrant (static buffers): call it from one task only, or hold a mutex.
 * Uses float: the calling FreeRTOS task needs portTASK_USES_FLOATING_POINT().
 */
#pragma once
#include <stdint.h>

#define DG_MAX_SIDE 80              /* largest box side in pixels */

/* box -> 28x28 MNIST-style image (white digit on black). Returns 1 if a digit was found. */
int digit_prepare(const uint8_t *frame, int stride, int frame_w, int frame_h,
                  int x, int y, int w, int h, uint8_t out28[28 * 28]);

/* same, with the paper margin given (digit_prepare uses 7 = fixed hand-placed box;
 * label_find passes 0 because it already cut inside the paper) */
int digit_prepare_ex(const uint8_t *frame, int stride, int frame_w, int frame_h,
                     int x, int y, int w, int h, int paper_shrink, uint8_t out28[28 * 28]);

/* 28x28 image -> 10 logits (digits 0..9) */
void digit_logits(const uint8_t in28[28 * 28], float logits[10]);

/* both steps: pig number 1..6, or 0 when no digit was found. *confidence (may be NULL) is the
 * softmax share of the answer among the numbers 1..6 (0..1). */
int digit_read(const uint8_t *frame, int stride, int frame_w, int frame_h,
               int x, int y, int w, int h, float *confidence);
