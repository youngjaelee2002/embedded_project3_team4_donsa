#pragma once
#include <stdint.h>

#define TDOA_N 512                      /* snapshot length (frames) = FFT size */

typedef struct {
    float x_cm, y_cm;                   /* estimated source position on the box floor */
    float error_cm;                     /* rms misfit of the three distance differences */
    float d01_cm, d02_cm, d12_cm;       /* measured distance differences */
} TdoaResult;

/* snap: TDOA_N frames x 3 channels. scratch: >= 4*TDOA_N*8 bytes of free float memory. */
int tdoa_locate(const int16_t snap[][3], void *scratch, unsigned scratch_bytes, TdoaResult *out);
