/*
 * Two-stage partitioned overlap-save convolution, see convolver.h and
 * README.md "Convolution".
 *
 * Both stages share the input side: the frequency-domain delay lines (FDL1,
 * FDL2) hold the spectra of past input blocks, so a newly selected IR is
 * exact at once (its tail included). Per IR only the partition spectra H1/H2
 * are stored.
 *
 * Timing of stage 2 (block = 32 samples, bc = block index mod 8): the 256
 * input samples of blocks 8j..8j+7 are FFT'd at block 8j+8, multiplied over
 * blocks 8j+8..8j+15, inverse-FFT'd at 8j+15 and played in blocks
 * 8j+16..8j+23. That is 512 samples after their input - exactly where stage 2's
 * taps start.
 *
 * A switch runs a second lane: it starts at a stage-2 boundary, is "warm" once
 * its first stage-2 block is done, then the two lanes crossfade over
 * XF_BLOCKS.
 *
 * CMSIS rfft packing: [0] = DC, [1] = Nyquist (both real), then re/im pairs.
 * Built with -O2 (per-file option in .cproject).
 */
#include "convolver.h"
#include <string.h>
#include "arm_math.h"

#define CONV_DTCM __attribute__((section(".dtcm_bss")))   /* 0-wait, not zeroed by startup */
#define XF_BLOCKS 16u                                     /* crossfade 16 x 32 samples = 10.7 ms */

typedef struct {
  float h1[CONV_P1][CONV_N1];
  float h2[CONV_P2][CONV_N2];
} irSpectra;                                             /* 77.8 KB */

typedef struct {
  float (*h1)[CONV_N1];
  float (*h2)[CONV_N2];
  uint32_t p1, p2;
} irSet;

typedef struct {
  volatile int32_t set;                                  /* -1 = idle */
  bool warm;                                             /* out2 holds a full stage-2 block */
  float acc2[CONV_N2];
  float out2[CONV_B2];
} convLane;

static arm_rfft_fast_instance_f32 fft1, fft2;
static float scale1, scale2;                             /* inverse-FFT scaling, folded into H */

static __attribute__((aligned(32))) irSpectra store[CONV_SETS];   /* cached AXI SRAM */
static float dryH1[1][CONV_N1];
static irSet sets[CONV_SETS + 1];
static float buildTmp[CONV_N2];

static CONV_DTCM convLane lanes[2];
static CONV_DTCM float fdl1[CONV_P1][CONV_N1];           /* newest at head1 */
static CONV_DTCM float fdl2[CONV_P2][CONV_N2];           /* newest at head2 */
static CONV_DTCM float in1[CONV_N1];                     /* [prev block | current block] */
static CONV_DTCM float in2[CONV_N2];                     /* [prev 256 | current 256] */
static CONV_DTCM float snap2[CONV_N2];                   /* in2 when its 256 were complete */
static CONV_DTCM float work[CONV_N2];
static CONV_DTCM float acc1[CONV_N1];
static uint32_t head1, head2, bc;
static uint32_t cur;                                     /* lane that is playing */
static volatile int32_t reqSet;
static int32_t xf = -1;                                  /* crossfade block, -1 = none */

/* Stage-2 partitions per audio block: FFT and IFFT blocks do fewer. */
static const uint8_t slotParts[CONV_SLOTS] = { 3, 5, 5, 5, 5, 5, 5, 3 };
static uint8_t slotStart[CONV_SLOTS + 1];

/* acc += sum_k x[k] * h[k] over packed spectra of n floats. Works in 8-float
 * tiles so the running sums stay in registers across all partitions; one
 * product per statement so each becomes a single fused multiply-add. */
static void macSpectra(float *acc, const float *const *xs, const float *const *hs, uint32_t cnt, uint32_t n)
{
  float a0 = acc[0], a1 = acc[1], a2 = acc[2], a3 = acc[3];
  float a4 = acc[4], a5 = acc[5], a6 = acc[6], a7 = acc[7];
  for (uint32_t k = 0; k < cnt; k++) {
    const float *x = xs[k], *h = hs[k];
    a0 += x[0] * h[0];                                   /* DC, Nyquist: real */
    a1 += x[1] * h[1];
    a2 += x[2] * h[2];  a2 -= x[3] * h[3];  a3 += x[2] * h[3];  a3 += x[3] * h[2];
    a4 += x[4] * h[4];  a4 -= x[5] * h[5];  a5 += x[4] * h[5];  a5 += x[5] * h[4];
    a6 += x[6] * h[6];  a6 -= x[7] * h[7];  a7 += x[6] * h[7];  a7 += x[7] * h[6];
  }
  acc[0] = a0; acc[1] = a1; acc[2] = a2; acc[3] = a3;
  acc[4] = a4; acc[5] = a5; acc[6] = a6; acc[7] = a7;

  for (uint32_t t = 8; t < n; t += 8) {
    a0 = acc[t];     a1 = acc[t + 1]; a2 = acc[t + 2]; a3 = acc[t + 3];
    a4 = acc[t + 4]; a5 = acc[t + 5]; a6 = acc[t + 6]; a7 = acc[t + 7];
    for (uint32_t k = 0; k < cnt; k++) {
      const float *x = xs[k] + t, *h = hs[k] + t;
      __builtin_prefetch(h + 16);                        /* IR spectra stream from AXI SRAM */
      a0 += x[0] * h[0];  a0 -= x[1] * h[1];  a1 += x[0] * h[1];  a1 += x[1] * h[0];
      a2 += x[2] * h[2];  a2 -= x[3] * h[3];  a3 += x[2] * h[3];  a3 += x[3] * h[2];
      a4 += x[4] * h[4];  a4 -= x[5] * h[5];  a5 += x[4] * h[5];  a5 += x[5] * h[4];
      a6 += x[6] * h[6];  a6 -= x[7] * h[7];  a7 += x[6] * h[7];  a7 += x[7] * h[6];
    }
    acc[t] = a0;     acc[t + 1] = a1; acc[t + 2] = a2; acc[t + 3] = a3;
    acc[t + 4] = a4; acc[t + 5] = a5; acc[t + 6] = a6; acc[t + 7] = a7;
  }
}

static uint32_t buildPart(float *h, const float *ir, uint32_t len, uint32_t b, uint32_t n,
                          arm_rfft_fast_instance_f32 *f, float scale)
{
  uint32_t parts = (len + b - 1u) / b;
  for (uint32_t p = 0; p < parts; p++) {
    uint32_t n0 = p * b;
    uint32_t cnt = len - n0 < b ? len - n0 : b;
    memset(buildTmp, 0, n * sizeof(float));
    for (uint32_t i = 0; i < cnt; i++) buildTmp[i] = ir[n0 + i] * scale;
    arm_rfft_fast_f32(f, buildTmp, h + p * n, 0);
  }
  return parts;
}

static float roundTripScale(arm_rfft_fast_instance_f32 *f, uint32_t n)
{
  memset(buildTmp, 0, n * sizeof(float));
  buildTmp[0] = 1.0f;
  arm_rfft_fast_f32(f, buildTmp, work, 0);
  arm_rfft_fast_f32(f, work, buildTmp, 1);
  return 1.0f / buildTmp[0];
}

void convInit(void)
{
  arm_rfft_64_fast_init_f32(&fft1);
  arm_rfft_512_fast_init_f32(&fft2);
  scale1 = roundTripScale(&fft1, CONV_N1);
  scale2 = roundTripScale(&fft2, CONV_N2);

  for (uint32_t s = 0; s < CONV_SETS; s++) {
    sets[s].h1 = store[s].h1;
    sets[s].h2 = store[s].h2;
    sets[s].p1 = sets[s].p2 = 0;
  }
  float one = 1.0f;
  sets[CONV_DRY].h1 = dryH1;
  sets[CONV_DRY].h2 = NULL;
  sets[CONV_DRY].p1 = buildPart(&dryH1[0][0], &one, 1, CONV_B1, CONV_N1, &fft1, scale1);
  sets[CONV_DRY].p2 = 0;

  slotStart[0] = 0;
  for (uint32_t i = 0; i < CONV_SLOTS; i++) slotStart[i + 1] = slotStart[i] + slotParts[i];

  memset(fdl1, 0, sizeof fdl1);
  memset(fdl2, 0, sizeof fdl2);
  memset(in1, 0, sizeof in1);
  memset(in2, 0, sizeof in2);
  memset(snap2, 0, sizeof snap2);
  memset(lanes, 0, sizeof lanes);
  head1 = head2 = bc = 0;
  lanes[0].set = CONV_DRY;
  lanes[0].warm = true;
  lanes[1].set = -1;
  cur = 0;
  reqSet = CONV_DRY;
  xf = -1;
}

void convBuild(uint32_t set, const float *ir, uint32_t len)
{
  if (set >= CONV_SETS) return;
  if (len > CONV_MAX_TAPS) len = CONV_MAX_TAPS;
  uint32_t n1 = len < CONV_P1 * CONV_B1 ? len : CONV_P1 * CONV_B1;
  sets[set].p1 = buildPart(&store[set].h1[0][0], ir, n1, CONV_B1, CONV_N1, &fft1, scale1);
  sets[set].p2 = len > n1 ? buildPart(&store[set].h2[0][0], ir + n1, len - n1, CONV_B2, CONV_N2, &fft2, scale2) : 0;
}

bool convBusy(uint32_t set)
{
  int32_t s = (int32_t)set;
  return s == lanes[0].set || s == lanes[1].set || s == reqSet;
}

void convSelect(uint32_t set)
{
  if (set > CONV_DRY) return;
  __DMB();                                               /* the set's spectra are written before */
  reqSet = (int32_t)set;
}

/* One lane: stage-1 output + its stage-2 share for this block, then this
 * block's stage-2 work. */
static void laneBlock(convLane *L, const float *const *xs1, float *y)
{
  const irSet *st = &sets[L->set];
  const float *hs[CONV_P1];

  for (uint32_t p = 0; p < st->p1; p++) hs[p] = st->h1[p];
  memset(acc1, 0, sizeof acc1);
  macSpectra(acc1, xs1, hs, st->p1, CONV_N1);
  arm_rfft_fast_f32(&fft1, acc1, work, 1);
  if (L->warm && st->p2 != 0) {
    const float *o = &L->out2[CONV_B1 * bc];
    for (uint32_t n = 0; n < CONV_B1; n++) y[n] = work[CONV_B1 + n] + o[n];
  } else {
    memcpy(y, &work[CONV_B1], CONV_B1 * sizeof(float));
  }

  if (st->p2 == 0) {
    L->warm = true;
    return;
  }
  if (bc == 0) memset(L->acc2, 0, sizeof L->acc2);
  uint32_t q0 = slotStart[bc], q1 = slotStart[bc + 1];
  if (q1 > st->p2) q1 = st->p2;
  if (q0 < q1) {
    const float *xs[CONV_P2], *hs2[CONV_P2];
    uint32_t s = head2 + q0;
    for (uint32_t q = q0; q < q1; q++) {                 /* partition q meets the input from q blocks ago */
      if (s >= CONV_P2) s -= CONV_P2;
      xs[q - q0] = fdl2[s];
      hs2[q - q0] = st->h2[q];
      s++;
    }
    macSpectra(L->acc2, xs, hs2, q1 - q0, CONV_N2);
  }
  if (bc == CONV_SLOTS - 1u) {
    arm_rfft_fast_f32(&fft2, L->acc2, work, 1);
    memcpy(L->out2, &work[CONV_B2], sizeof L->out2);
    L->warm = true;
  }
}

void convProcess(const float *in, float *out)
{
  convLane *A = &lanes[cur], *Bn = &lanes[cur ^ 1u];

  if (bc == 0 && Bn->set < 0) {                          /* a switch starts at a stage-2 boundary */
    int32_t r = reqSet;
    if (r != A->set) {
      Bn->warm = false;
      Bn->set = r;
      xf = -1;
    }
  }

  /* Input spectra (shared by both lanes) */
  memcpy(in1, &in1[CONV_B1], CONV_B1 * sizeof(float));
  memcpy(&in1[CONV_B1], in, CONV_B1 * sizeof(float));
  memcpy(work, in1, CONV_N1 * sizeof(float));            /* the rfft destroys its input */
  head1 = (head1 == 0 ? CONV_P1 : head1) - 1u;
  arm_rfft_fast_f32(&fft1, work, fdl1[head1], 0);
  memcpy(&in2[CONV_B2 + CONV_B1 * bc], in, CONV_B1 * sizeof(float));
  if (bc == 0) {
    head2 = (head2 == 0 ? CONV_P2 : head2) - 1u;
    arm_rfft_fast_f32(&fft2, snap2, fdl2[head2], 0);
  }

  const float *xs1[CONV_P1];
  uint32_t s = head1;
  for (uint32_t p = 0; p < CONV_P1; p++) {
    xs1[p] = fdl1[s];
    if (++s == CONV_P1) s = 0;
  }

  float yB[CONV_B1];
  laneBlock(A, xs1, out);
  if (Bn->set >= 0) {
    laneBlock(Bn, xs1, yB);
    if (xf < 0 && Bn->warm && bc == 0) xf = 0;
    if (xf >= 0) {
      const float step = 1.0f / (float)(XF_BLOCKS * CONV_B1);
      for (uint32_t n = 0; n < CONV_B1; n++) {
        float g = (float)((uint32_t)xf * CONV_B1 + n + 1u) * step;
        out[n] += g * (yB[n] - out[n]);
      }
      if ((uint32_t)++xf >= XF_BLOCKS) {
        A->set = -1;
        A->warm = false;
        cur ^= 1u;
        xf = -1;
      }
    }
  }

  if (bc == CONV_SLOTS - 1u) {
    memcpy(snap2, in2, sizeof snap2);
    memcpy(in2, &in2[CONV_B2], CONV_B2 * sizeof(float));
  }
  if (++bc == CONV_SLOTS) bc = 0;
}
