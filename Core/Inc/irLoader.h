/*
 * Cab IRs from the SD card: folder "01".."10", first .wav in it.
 * README.md "IR loading".
 */
#ifndef IR_LOADER_H
#define IR_LOADER_H

#include <stdint.h>

#define IR_SLOTS 10u

typedef enum {
  IR_OK = 0,
  IR_NO_FILE,        /* folder missing or no usable .wav in it */
  IR_BAD_FORMAT,     /* not RIFF/WAVE, unsupported sample format, NaN / Inf, or silent */
  IR_READ_ERROR,
} irResult;

/* Card must be mounted. Loads slot 1..IR_SLOTS into ir[] (channel 0,
 * resampled to fs, end faded out, energy-normalised); *len = taps <= maxLen. */
irResult irLoadSlot(uint8_t slot, float *ir, uint32_t maxLen, uint32_t *len, float fs);

#endif
