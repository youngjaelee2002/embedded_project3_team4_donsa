#pragma once
#include <stdint.h>
#define CNN_SAMPLES 16000
/* 1 s at 16 kHz, signed 16-bit (24-bit microphone sample >> 8) */
float cough_probability(const int16_t samples[CNN_SAMPLES]);
void *cnn_scratch(unsigned *bytes);
