/*
 * WAV reader for the cab IRs, see irLoader.h and README.md "IR loading".
 * Runs in the main loop (polled SD reads; the audio ISR preempts it).
 */
#include "irLoader.h"
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include "fatfs.h"

#define IR_LEVEL    0.5f      /* sqrt(sum h^2) after normalising: white-noise gain -6 dB */
#define IR_FADE_MAX 480u      /* end fade of a cut IR: up to 10 ms, at most 1/8 of it */
#define IR_SRC_MAX  19200u    /* source frames kept: 200 ms at 96 kHz, 100 ms at 192 kHz */

static float src[IR_SRC_MAX];
static uint8_t rdBuf[4096];
static FIL file;
static DIR dir;
static FILINFO fno;
static char path[4 + _MAX_LFN + 1];

static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

static bool readExact(void *buf, UINT n)
{
  UINT br;
  return f_read(&file, buf, n, &br) == FR_OK && br == n;
}

static bool skip(uint32_t n)
{
  return f_lseek(&file, f_tell(&file) + n) == FR_OK;
}

static bool isWav(const FILINFO *f)
{
  if (f->fattrib & (AM_DIR | AM_HID | AM_SYS)) return false;
  if (f->fname[0] == '.') return false;                  /* "._x.wav": macOS metadata, not audio */
  size_t n = strlen(f->fname);
  if (n < 5) return false;
  const char *e = f->fname + n - 4;
  return e[0] == '.' && (e[1] | 0x20) == 'w' && (e[2] | 0x20) == 'a' && (e[3] | 0x20) == 'v';
}

/* "01/<first .wav in 01>" into path[] */
static bool findWav(uint8_t slot)
{
  char d[3] = { (char)('0' + slot / 10u), (char)('0' + slot % 10u), 0 };
  bool found = false;
  if (f_opendir(&dir, d) != FR_OK) return false;
  while (f_readdir(&dir, &fno) == FR_OK && fno.fname[0] != 0) {
    if (isWav(&fno)) {
      strcpy(path, d);
      strcat(path, "/");
      strcat(path, fno.fname);
      found = true;
      break;
    }
  }
  f_closedir(&dir);
  return found;
}

static float toFloat(const uint8_t *p, uint16_t tag, uint16_t bits)
{
  if (tag == 3) {
    float f;
    memcpy(&f, p, 4);
    return f;
  }
  switch (bits) {
  case 16: return (float)(int16_t)le16(p) * (1.0f / 32768.0f);
  case 24: return (float)(int32_t)(((uint32_t)p[0] << 8) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 24)) * (1.0f / 2147483648.0f);
  default: return (float)(int32_t)le32(p) * (1.0f / 2147483648.0f);
  }
}

/* Parse up to the data chunk; reads channel 0 into src[], as much as maxLen
 * taps at fs need (*frames). *avail = frames in the file. */
static irResult readWav(uint32_t *frames, uint32_t *avail, uint32_t *rate, uint32_t maxLen, float fs)
{
  uint8_t h[40];
  uint16_t tag = 0, ch = 0, bits = 0, align = 0;
  bool haveFmt = false;

  if (!readExact(h, 12)) return IR_READ_ERROR;
  if (memcmp(h, "RIFF", 4) != 0 || memcmp(h + 8, "WAVE", 4) != 0) return IR_BAD_FORMAT;

  for (;;) {                                             /* chunks until "data" */
    if (!readExact(h, 8)) return IR_BAD_FORMAT;
    uint32_t size = le32(h + 4);
    if (memcmp(h, "fmt ", 4) == 0) {
      uint32_t n = size < sizeof h ? size : sizeof h;
      if (n < 16 || !readExact(h, n)) return IR_BAD_FORMAT;
      tag = le16(h);
      ch = le16(h + 2);
      *rate = le32(h + 4);
      align = le16(h + 12);
      bits = le16(h + 14);
      if (tag == 0xFFFE && n >= 26) tag = le16(h + 24);   /* WAVE_FORMAT_EXTENSIBLE: sub-format */
      haveFmt = true;
      if (!skip(size - n + (size & 1u))) return IR_READ_ERROR;
    } else if (memcmp(h, "data", 4) == 0) {
      if (!haveFmt) return IR_BAD_FORMAT;
      *frames = align ? size / align : 0;
      break;
    } else if (!skip(size + (size & 1u))) {
      return IR_READ_ERROR;
    }
  }

  bool pcm = tag == 1 && (bits == 16 || bits == 24 || bits == 32);
  bool flt = tag == 3 && bits == 32;
  if (!(pcm || flt) || ch == 0 || align != ch * (bits / 8u) || *rate < 8000u || *rate > 192000u)
    return IR_BAD_FORMAT;
  if (align > sizeof rdBuf) return IR_BAD_FORMAT;         /* a frame must fit the read buffer (perRead >= 1) */

  uint32_t want = (uint32_t)ceilf((float)maxLen * (float)*rate / fs) + 2u;
  if (want > IR_SRC_MAX) want = IR_SRC_MAX;
  if (want > *frames) want = *frames;
  *avail = *frames;
  uint32_t perRead = sizeof rdBuf / align;
  uint32_t got = 0;
  while (got < want) {
    uint32_t n = want - got < perRead ? want - got : perRead;
    if (!readExact(rdBuf, n * align)) return IR_READ_ERROR;
    for (uint32_t i = 0; i < n; i++) src[got + i] = toFloat(&rdBuf[i * align], tag, bits);
    got += n;
  }
  *frames = got;
  return got ? IR_OK : IR_BAD_FORMAT;
}

irResult irLoadSlot(uint8_t slot, float *ir, uint32_t maxLen, uint32_t *len, float fs)
{
  uint32_t frames = 0, avail = 0, rate = 0;

  *len = 0;
  if (!findWav(slot)) return IR_NO_FILE;
  if (f_open(&file, path, FA_READ) != FR_OK) return IR_READ_ERROR;
  irResult r = readWav(&frames, &avail, &rate, maxLen, fs);
  f_close(&file);
  if (r != IR_OK) return r;

  /* To fs by linear interpolation (cab IRs carry little above 20 kHz). */
  float step = (float)rate / fs;
  uint32_t full = (float)rate == fs ? frames : (uint32_t)((float)(frames - 1u) / step) + 1u;
  uint32_t n = full < maxLen ? full : maxLen;
  if ((float)rate == fs) {
    memcpy(ir, src, n * sizeof(float));
  } else {
    for (uint32_t i = 0; i < n; i++) {
      float t = (float)i * step;
      uint32_t k = (uint32_t)t;
      float f = t - (float)k;
      ir[i] = k + 1u < frames ? src[k] + f * (src[k + 1u] - src[k]) : src[k];
    }
  }

  /* Fade the end only if the IR was cut (longer than maxLen or the source
   * buffer); an IR that fits stays as it is. */
  if (avail > frames || full > n) {
    uint32_t fade = n / 8u < IR_FADE_MAX ? n / 8u : IR_FADE_MAX;
    for (uint32_t i = 0; i < fade; i++)
      ir[n - fade + i] *= 0.5f * (1.0f + cosf(3.14159265f * (float)(i + 1u) / (float)fade));
  }

  float e = 0.0f;
  for (uint32_t i = 0; i < n; i++) e += ir[i] * ir[i];
  if (!isfinite(e) || e < 1e-12f) return IR_BAD_FORMAT;  /* NaN / Inf in a float WAV, or silent */
  float g = IR_LEVEL / sqrtf(e);
  for (uint32_t i = 0; i < n; i++) ir[i] *= g;

  *len = n;
  return IR_OK;
}
