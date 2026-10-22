/*
 * Two-stage partitioned overlap-save convolution for the cab IRs.
 *
 * Stage 1: taps 0..511 in 16-sample partitions (32-point FFT), every block ->
 *          no latency beyond the DMA ping-pong.
 * Stage 2: taps 512.. in 256-sample partitions (512-point FFT); one 256-sample
 *          block is computed spread over the next 16 audio blocks.
 * Up to CONV_SETS prepared IRs stay in RAM; convSelect() crossfades between
 * them. README.md "Convolution".
 */
#ifndef CONVOLVER_H
#define CONVOLVER_H

#include <stdint.h>
#include <stdbool.h>

#define CONV_B1        16u                           /* stage-1 partition = audio block */
#define CONV_N1        (2u * CONV_B1)
#define CONV_P1        32u                           /* 32 x 16 = 512 taps */
#define CONV_B2        256u                          /* stage-2 partition */
#define CONV_N2        (2u * CONV_B2)
#define CONV_P2        36u                           /* 36 x 256 = 9216 taps */
#define CONV_SLOTS     (CONV_B2 / CONV_B1)           /* audio blocks per stage-2 block */
#define CONV_BLOCK     CONV_B1
#define CONV_MAX_TAPS  (CONV_P1 * CONV_B1 + CONV_P2 * CONV_B2)   /* 9728 = 203 ms @ 48 kHz */

#define CONV_SETS      4u                            /* IRs kept in RAM */
#define CONV_DRY       CONV_SETS                     /* extra set: unit impulse (input unchanged) */

void convInit(void);

/* Main loop. Prepares IR set 0..CONV_SETS-1; it must not be busy. */
void convBuild(uint32_t set, const float *ir, uint32_t len);

/* Set is playing, fading, or requested - don't rebuild it. */
bool convBusy(uint32_t set);

/* Crossfade to this set (0..CONV_DRY). The latest request wins; a switch
 * takes up to ~21 ms (alignment + stage-2 warm-up + 16-block crossfade). */
void convSelect(uint32_t set);

/* Audio ISR: one block of CONV_BLOCK samples. */
void convProcess(const float *in, float *out);

#endif
