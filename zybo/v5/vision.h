#pragma once
#include <stdint.h>
#include "config.h"

typedef struct {
    uint8_t id;                 /* stable pig number 1..9 */
    uint8_t immobile;           /* no movement for IMMOBILE_MS */
    uint16_t cells;             /* blob size in coarse cells */
    float x_cm, y_cm;           /* position on the box floor */
} Pig;

typedef struct {
    uint32_t frame;             /* processed frame counter */
    uint8_t count;              /* pigs in pigs[] */
    uint8_t smoke;              /* smoke flag with hysteresis */
    uint8_t smoke_level;        /* mean |frame - background| outside the pigs */
    uint16_t motion_cells;      /* coarse cells that changed since the last frame */
    uint16_t line_x100;         /* estimated camera line length, FIFO bytes x 100 / 8 */
    Pig pigs[MAX_PIGS];
} Scene;

/* raw: CAM_BYTES bytes from the PL robust mode (one byte = mean of 8 FIFO bytes).
 * Returns 1 when the frame was usable. grid[] is updated for the display (80x60). */
#define VISION_TEMP_BYTES (((COARSE_W * COARSE_H + 3u) & ~3u) + 2u * COARSE_W * COARSE_H)
/* temp: VISION_TEMP_BYTES of scratch, 4-byte aligned, only used during the call */
int vision_process(const uint8_t *raw, uint8_t *temp, uint32_t now_ms, Scene *scene);
void vision_relearn(void);                 /* take the next frames as empty background */
const uint8_t *vision_grid(void);          /* 80x60 luminance, stretched for display */
