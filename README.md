# IRL

Firmware for a **standalone impulse-response loader** guitar pedal on an
STM32H750VB: cab IRs are read from a microSD card and convolved with the
guitar signal. Same platform as the sibling pedals Purgatory and Indulgence
(STM32H750 + CS4270 codec + analog front end).

No RTOS — the audio (convolution included) runs in the I2S DMA interrupt, SD
access and controls in the `main()` super-loop.

**Status:** the audio path (48 kHz / 24-bit), SD card and the two-stage
convolution with full-length IRs (up to 203 ms) are tested on the hardware,
with 16-sample audio blocks (latency ≈ 1.2 ms, measured); CPU at 240 MHz, ~150 mA
supply current, IR switches crossfade without a dip. Three sections (red /
blue / green) with SEL, VOL and TILT pots, chosen by two latching
footswitches, are tested. CPU load (heaviest block): 43 % steady, 54 % during
an IR switch (27 % / 45 % with the earlier 32-sample blocks).

---

## Hardware

| | |
|---|---|
| MCU | STM32H750VBT6, Cortex-M7 run at **240 MHz** (VOS2), 128 KB flash, 1 MB RAM (D1 512 KB) |
| Audio codec | Cirrus Logic CS4270, I2S2 full-duplex DMA, **48 kHz / 24-bit**, config over I2C4 (addr `0x48`), reset on PB14 |
| Channels | left channel processed, right DAC muted (`REG_CONFIG_SETTINGS` in `codecSetup.c`) |
| SD card | microSD socket (Amphenol GTF4P17131HR, legacy pins only) on SDMMC1, 4-bit, 24 MHz; card detect PC13 (pull-up, low = card) |
| Controls | 9 pots on ADC1 (see [Controls](#controls)); latching footswitches SW_1 / SW_2 on PE7 / PB2 (to GND, external pull-ups) |
| LED | RGB, **common anode** (low = on): red PE9, green PE10, blue PE11. At 3.3 V green and blue have little headroom, so "all on" looks reddish rather than white — the firmware never shows white |
| Caches | I-cache and D-cache **on**; the only DMA targets sit in an MPU non-cacheable region (see [Memory](#memory)) |

### Pins

| Function | Pins |
|---|---|
| I2S2 | PB10 CK, PB12 WS, PC2_C / PC3_C data, PC6 MCK (all Very High speed — see below) |
| I2C4 (codec control) | PD12 SCL, PD13 SDA |
| SDMMC1 | PC8–PC11 D0–D3, PC12 CK, PD2 CMD (AF12, internal pull-ups on CMD/D0–D3) |

### Clocks

| Clock | Source | Rate |
|---|---|---|
| CPU | PLL1 (HSE 8 MHz), N = 60, P = 2 | **240 MHz** (VCO 480 MHz) |
| AXI / AHB, APB1–4 | HPRE ÷ 2, APB ÷ 2 | 120 MHz, 60 MHz |
| SDMMC1 kernel | PLL2R (N = 24) | 96 MHz → card clock 96 / (2·ClockDiv 2) = 24 MHz (SD default speed ≤ 25 MHz) |
| ADC | PLL2P | 48 MHz (÷ 4 in the ADC = 12 MHz) |
| I2S2 (SPI123) | PLL3P, N = 86, P = 14 | 49.14 MHz → **47.991 kHz** (−0.01 %), MCK = 256·Fs |

The codec runs entirely off MCK, so the 0.02 % offset from 48 kHz only scales
the IR playback rate — inaudible. IRs are prepared for the nominal 48 kHz.

**Why 240 MHz.** Voltage scale 2 allows up to 300 MHz CPU / 150 MHz AHB;
flash runs with 2 wait states. Halving the clock from 480 MHz with the lower
core voltage cut the supply current from ~270 mA to ~150 mA (less heat in the
3.3 V LDO) and made the CPU-load whine (below) drop to the noise floor. PLL2
(SD, ADC) and PLL3 (I2S) are independent of it; CubeMX recomputes the I2C4
timing (`0x107075B0` at 60 MHz).

---

## Audio

`AUDIO_FRAMES` = `CONV_BLOCK` = 16 stereo frames per DMA half (0.33 ms); the
ring is 2 × 16 × L/R 32-bit words. Samples arrive as 24 bits **right-aligned**
in the 32-bit word (CubeMX does not expose the alignment), so
`audioFromCodec()` sign-extends with `(int32_t)(w << 8) >> 8` and scales to
±1.0; `audioToCodec()` clamps and masks back to 24 bits. Per block the left
input goes through `convProcess()` (IR), the tilt EQ and the output gain (VOL,
mute) to the left output.

`HAL_I2SEx_TransmitReceive_DMA`'s `Size` is the DMA item count — here 32-bit
words (`AUDIO_WORDS`), despite the HAL comment talking about 16-bit units.

**Latency** ≈ 1.2 ms, measured on the scope (input pulse vs output, dry):
2 × 16 frames of DMA ping-pong (0.67 ms) plus the CS4270's ADC/DAC filters
(≈ 0.5 ms). With 32-sample blocks it measured 1.8 ms (1.33 + 0.47 ms). The
convolution adds nothing (stage 1 works on the audio block itself). Going
from 32 to 16 samples roughly doubles the per-block overhead and makes the
512-point FFT blocks relatively heavier (see [Convolution](#convolution)).

Debugger variables:

| Variable | Meaning |
|---|---|
| `audioInPeak` | largest input level since startup, 1.0 = ADC full scale |
| `audioCycles` / `audioCyclesMax` | CPU cycles of the last / longest audio block (DWT cycle counter) |
| `audioLoadPct` | `audioCyclesMax` relative to the block period (80 k cycles at 240 MHz) |
| `convCyc*` | convolver profile, see [Convolution](#convolution) |
| `irStatus` | result of the last IR load (`irResult`, 0 = OK) |
| `potVal[9]`, `sec[3]`, `activeSec`, `muted` | controls, see [Controls](#controls) |

**I2S pin speed.** MCK (PC6) carries 12.3 MHz. At CubeMX's default *Low*
speed it is slew-limited and the CS4270 produces idle tones (lesson from
Purgatory), so all I2S pins are set to *Very High* in the `.ioc`.

**Whine from the CPU load (`MAIN_LOOP_WFI`).** The audio work runs in a burst
once per block, so the supply current swings at the block rate (1.5 kHz with
32-sample blocks, now 3 kHz) and couples into the analog path as a faint
high whine — the same
mechanism as Purgatory's 375 Hz line. The ferrite bead between the digital and
analog supplies does not help at kHz. Sleeping in the main loop (`__WFI()`,
`MAIN_LOOP_WFI 1`) saved ~50 mA at 480 MHz (270 → 218 mA) but makes the swing
larger and the whine louder; spinning (`MAIN_LOOP_WFI 0`, default) keeps the
current even. With the two-stage convolution (small, evenly spread work) at
240 MHz / VOS2 the whine is at the noise floor without WFI and still
noticeable with it. A hardware fix would be an analog
supply with real kHz rejection (its own LDO or an RC filter), and keeping
digital return currents out of the analog ground.

---

## Convolution

`convolver.c` — two-stage uniformly partitioned overlap-save (CMSIS-DSP
`arm_rfft_fast_f32`).

| | Stage 1 | Stage 2 |
|---|---|---|
| IR taps | 0 … 511 | 512 … 9727 |
| Partitions | 32 × 16 (`CONV_P1` × `CONV_B1`) | 36 × 256 (`CONV_P2` × `CONV_B2`) |
| FFT | 32-point | 512-point |
| Computed | every audio block | one 256-sample block spread over 16 audio blocks |

Max IR length `CONV_MAX_TAPS` = 9728 taps = 203 ms at 48 kHz.

**Overlap-save.** Each stage keeps a frequency-domain delay line (FDL) of past
input spectra: the last two input blocks `[prev | cur]` are FFT'd, the output
spectrum is `Σ_p FDL[block − p] · H[p]`, and the second half of its inverse
FFT is the output block. `H[p]` is the FFT of IR partition p, zero-padded to
twice the partition length. CMSIS packs the real-FFT spectrum as `[0]` = DC,
`[1]` = Nyquist, then re/im pairs; `macSpectra()` handles the first pair as
two real products.

**Stage-2 timing** (`bc` = audio block index mod 16): the 256 input samples
of blocks 16j … 16j+15 are FFT'd at block 16j+16, multiplied over the next
blocks (`slotParts` = 0, 3 × 10, 2 × 3, 0, 0 partitions per block),
inverse-FFT'd at block 16j+30 (lane 0) or 16j+31 (lane 1) and played in
blocks 16j+32 … 16j+47. That is 512 samples after their input — exactly where
stage 2's taps start, so the two stages join seamlessly.

Because the inverse FFT finishes before the period ends, each lane has two
stage-2 output buffers (`out2[2]`): it writes the next period's into
`out2[outSel ^ 1]` while `out2[outSel]` is still being played; they swap at
each stage-2 boundary (`ready` → `warm`). The two lanes' inverse FFTs sit in
different blocks (14 / 15) so a switch doesn't put both into one block.

**Speed.** `convolver.c` is built at `-O2` also in Debug (per-file option in
`.cproject`).

* `macSpectra()` works in 8-float tiles with the running sums in registers
  across all partitions, and writes one product per statement (otherwise GCC
  computes a temporary and adds it, instead of one fused multiply-add). It
  prefetches (`PLD`) the IR spectra that stream from AXI SRAM.
* The audio path copies with `arm_copy_f32` / `arm_fill_f32`: newlib-nano's
  `memcpy` / `memset` (`--specs=nano.specs`) go byte by byte, ~3 cycles per
  byte — that alone was ~12 k cycles in the block that copies the stage-2
  output and input snapshot.
* The blocks with a 512-point FFT (0) or inverse FFT (14, 15; ~20 k cycles
  each) get no stage-2 partitions. With 32-sample blocks this made all blocks
  cost about the same; with 16-sample blocks the FFT blocks are the heaviest.
  Measured: 43 % of the 80 k-cycle block steady, 54 % during a switch.
* The FFT tables (`fftTablesToDtcm()`) and each lane's stage-1 spectra
  (`laneStart()`) are copied to DTCM. Measured, this made little difference —
  the multiply-add loop is not memory-bound: ~15 cycles per complex
  multiply-add both from DTCM and with the stage-2 spectra from AXI SRAM, a
  pipeline effect not yet understood (~5 would be the ideal).

Measured at 240 MHz with **32-sample blocks** (cycles, block = 160 k),
steady state:

| Part | Cycles |
|---|---|
| input FFTs (`convCycIn`) | ~3 k, 22 k in block 0 (with the 512-point FFT) |
| stage 1 (`convCycS1`) | 9.6 k |
| stage 2, per block (`convCycS2[]`) | 24.4 k for 6 partitions; 22 k for the inverse FFT |
| whole `convProcess` (`convCycTotal[]`) | 32–37 k |
| whole audio block incl. `main.c` conversion, Debug at -O0 (`audioCyclesMax`) | 42 k = **26 %** (27 % with the tilt EQ) |
| second lane during a switch (`convCycB`) | 33 k → **45 %** |

The first single-stage version (300 × 32-sample partitions) needed 52 % at
480 MHz. The `convCyc*` counters keep the longest time since the last reset;
write 1 to `convProfReset` (and 0 to `audioCyclesMax`) in the debugger to
start a new measurement. Remaining levers: the multiply-add loop (hand-written
with `VLDM`, up to ~8 points). The Debug build now uses -Og, which also
speeds up the `main.c` part (conversion, tilt, gain).

**IR sets and switching.** `CONV_SETS` = 4 prepared IRs stay in RAM (77.8 KB
each) plus `CONV_DRY`, a unit impulse (input unchanged). `convBuild()` (main
loop) fills a set that is not busy (`convBusy()`); `convSelect()` requests a
switch, the latest request wins. A switch runs a second lane: it starts at a
stage-2 boundary, is "warm" once its first stage-2 block is done, then the two
lanes crossfade linearly over 32 blocks (10.7 ms); at most ~21 ms in total.
Both lanes share the input FDLs, so the new IR is exact at once, tail
included. During a switch the load roughly doubles.

The schedule was checked in a Python model against a direct convolution
(exact to 1e-13, including switches to long and short IRs, and switching
back with the lanes swapped — the other inverse-FFT block).

---

## IR loading

`irLoader.c`, in the main loop (polled SD reads; the audio ISR preempts it).

* **File:** the first `.wav` in folder `01` … `10` (directory order; the
  folder number is the section's SEL detent, detent 0 = bypass). Skipped:
  directories, hidden/system files and names starting with `.` — macOS
  writes `._*.wav` AppleDouble files (4 KB metadata, not audio).
* **Formats:** RIFF/WAVE, PCM 16/24/32-bit or 32-bit float, also
  WAVE_FORMAT_EXTENSIBLE; any channel count (channel 0 is used); 8–192 kHz.
* **Resampling:** other rates than 48 kHz are converted by linear
  interpolation (cab IRs carry little above 20 kHz). Source buffer
  `IR_SRC_MAX` = 19200 frames: 200 ms at 96 kHz, but only **100 ms at
  192 kHz** — longer 192 kHz files are cut there (rare; a bigger buffer would
  cost ~75 KB of the tight RAM_D1).
* **Length:** up to `CONV_MAX_TAPS` = 9728 taps (203 ms at 48 kHz). Longer
  IRs (e.g. "500 ms" packs) are **cut**, and only then is the end faded out
  with a half cosine (up to 10 ms, at most 1/8 of the IR) so the cut doesn't
  click — a cab's character sits in the first 20–50 ms, beyond that it is
  mostly room. Shorter IRs (e.g. 1024 / 2048 samples) are used as they are,
  unfaded; the convolver only computes the partitions they have, so they
  also cost less CPU (the measured 43 % / 54 % are with full-length IRs).
  Sections may mix lengths freely.
* **Level:** the IR is normalised to `sqrt(Σh²)` = `IR_LEVEL` (0.5,
  white-noise gain −6 dB) so different IRs play at a similar level.

Results (`irResult`): `IR_OK`, `IR_NO_FILE` (no folder / no usable WAV),
`IR_BAD_FORMAT` (not RIFF/WAVE, unsupported format, silent, NaN / Inf in a
float WAV, or so many channels that one frame exceeds the 4096-byte read
buffer), `IR_READ_ERROR`.

### Card layout

Folders `01` … `10`, one WAV each. The test card's IRs are 48 kHz, mono,
24-bit PCM, 9600 samples (200 ms).

---

## SD card / FatFs

CubeMX FatFs (R0.12) with the SD **polling** driver: FAT32 only (no exFAT —
64 GB+ SDXC cards must be reformatted to FAT32), code page 437, long file
names with a static buffer. Hardware flow control is on, so audio interrupts
can't over/underrun the SDMMC FIFO during polled transfers. Polling also means
the CPU copies all SD data, so the D-cache needs no maintenance for it.

Changes made in USER CODE sections (survive regeneration):

* **No boot hang without a card.** The generated `MX_SDMMC1_SD_Init()` calls
  `HAL_SD_Init()`, which ends in `Error_Handler()` when no card is inserted.
  `#define HAL_SD_Init(h) HAL_OK` around the generated call (SDMMC1_Init 1/2)
  keeps only the `hsd1` setup; the card is started by FatFs
  (`f_mount` → `BSP_SD_Init`, after the card-detect check).
* **Hot swap.** `disk_initialize()` in `diskio.c` only initialises once
  (`disk.is_initialized`); `main.c` clears that flag when the card is removed
  or a mount fails, so the next card is set up again. Removing the card keeps
  the IR that is playing.
* **Stack 0x2000** (`.ioc` Project Manager and both linker scripts): FatFs
  objects on the stack don't fit the default 1 KB.

Known limit: `sd_diskio.c` waits with `SD_TIMEOUT` = 0xFFFFFFFF ms and an
unbounded card-state loop — a card pulled in the middle of a read hangs.

---

## Memory

| Region | Contents |
|---|---|
| DTCM (0-wait, no DMA) — `.dtcm_bss` | convolver FDLs (4 KB + 72 KB), lanes (incl. stage-1 spectra copies and double stage-2 outputs), FFT tables, work buffers: ≈ 106 KB of 128 KB |
| RAM_D1 `.dma_buffer` | `adcBuf` / `dacBuf` (I2S DMA), `potBuf` (ADC DMA), own 2 KB region made **non-cacheable by MPU region 1** |
| RAM_D1 `.bss` | 4 IR spectrum sets (311 KB), `irBuf` (38 KB), loader source buffer (75 KB), FatFs; ≈ 437 KB, plus stack/heap 8.5 KB, of 512 KB |

MPU region 1 is configured in USER CODE 1, before the generated
`MPU_Config()` (which only disables the MPU, sets region 0 and enables it
again, so region 1 survives). Both `.dma_buffer` and `.dtcm_bss` are NOLOAD:
`main()` and `convInit()` clear them. The sections are only in
`STM32H750VBTX_FLASH.ld` (the RAM linker script is not used).

---

## Controls

Three sections like Purgatory, one per LED colour (red / blue / green), each
with three pots. All of it is in `main.c` (USER CODE).

### Pots (ADC1)

12-bit, scan of 9 ranks triggered by TIM3 TRGO (400 Hz at the 120 MHz timer
clock), circular DMA (Half Word) into `potBuf` in the non-cacheable
`.dma_buffer`; offset calibration before the start. Hardware oversampling ×8
with a right shift of 3 (result still 0…4095), triggered mode "single
trigger for all oversampled conversions" — otherwise every oversampled
conversion would wait for its own TIM3 trigger. A scan takes ~0.9 ms of the
2.5 ms period. The DMA2_Stream0 interrupt runs at priority 6 (audio DMA 0,
SDMMC 5). `HAL_ADC_ConvCpltCallback` smooths each pot with a one-pole
(`POT_SMOOTH`, ~25 ms) into `potVal[]`, 0…1.

| Rank (index) | Pot | Pin / channel |
|---|---|---|
| 0 / 1 / 2 | SEL red / blue / green | PC0 / IN10, PC1 / IN11, PA4 / IN18 |
| 3 / 4 | VOL / TILT red | PA5 / IN19, PA6 / IN3 |
| 5 / 6 | VOL / TILT blue | PA7 / IN7, PC4 / IN4 |
| 7 / 8 | VOL / TILT green | PC5 / IN8, PB0 / IN9 |

`POT_SEL(s)`, `POT_VOL(s)`, `POT_TILT(s)` map a section to its index.

* **VOL** — `volGain()`: square law `4·v²`, unity at the centre position,
  +12 dB at full, silent at 0. Also on the bypass signal. The audio ISR
  smooths the output gain per sample (`GAIN_SMOOTH`, ~10 ms), which also
  fades mute and section changes.
* **TILT** — tilt EQ after the convolution, before VOL (see below).
* **SEL** — pot with 11 detents: the first (fully counter-clockwise) =
  bypass (`SEL_BYPASS`, `CONV_DRY`, dry signal), then card folders `01` …
  `10` up to fully clockwise. The detents are not evenly spaced — measured on
  SEL_red (`selCenter[]`). On the 2026-11-01 PCB the SEL pots' outer pins
  are swapped; `SEL_REVERSED` 1 reads them as `1 - v` in
  `HAL_ADC_ConvCpltCallback`, so the direction stays the same (0 for the
  older board). The table is nearly symmetric, so it fits either way:

  | Detent (`selDetent()`) | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
  |---|---|---|---|---|---|---|---|---|---|---|---|
  | Loads | bypass | `01` | `02` | `03` | `04` | `05` | `06` | `07` | `08` | `09` | `10` |
  | `potVal` | 0.000 | 0.036 | 0.145 | 0.252 | 0.370 | 0.501 | 0.632 | 0.749 | 0.856 | 0.962 | 1.000 |

  The two detents at each end are only ~0.04 apart, so linear thresholds
  missed them. `selDetent()` takes the nearest centre, and holds the current
  detent until the pot is a quarter of the gap (`SEL_HYST`) past the midpoint
  to its neighbour — the hysteresis scales with the gap. A detent must hold
  `SEL_SETTLE_MS` (150 ms) before it loads, so turning through several
  detents loads only the last.

### Tilt EQ

First-order shelf around a pivot `TILT_PIVOT_HZ` (1 kHz):
`H(s) = k·(s + ωc/k) / (s + ωc·k)`, `k = 10^(t/20)` — gain `1/k` at DC, `k`
at high frequencies, exactly 1 at the pivot (pole and zero sit
symmetrically around it). Bilinear transform prewarped to the pivot
(`tiltBilinK`). The pot gives `t` = −6 … +6 dB (`TILT_MAX_DB`), clockwise =
brighter, with a flat zone of ±0.03 around the centre (`TILT_DEAD`).

The audio ISR smooths `t` once per block (`TILT_SMOOTH` at 3 kHz, ~13 ms) and
recomputes the three coefficients from it (`expf` once per block), so turning
the pot or switching sections glides. Cost < 1 % CPU. In bypass the tilt is
off — only VOL applies to the dry signal.

| t | 20 Hz | 250 Hz | 500 Hz | 1 kHz | 2 kHz | 4 kHz | 16 kHz |
|---|---|---|---|---|---|---|---|
| +6 dB (clockwise) | −6.0 | −5.1 | −3.3 | 0.0 | +3.3 | +5.1 | +6.0 |
| −6 dB | +6.0 | +5.1 | +3.3 | 0.0 | −3.3 | −5.1 | −6.0 |

### Footswitches

Latching, to GND (`footswitches()`, 20 ms debounce), on the Ext SW jack: SW_1 = tip,
SW_2 = ring:

| SW_1 | SW_2 | Section |
|---|---|---|
| open | open | green (also with nothing plugged in) |
| closed | open | blue |
| open | closed | red |
| closed | closed | mute |

With both lines open the pedal plays the green section, so it works without a
remote. (Until December 2026 both open was mute and both closed green; Switcher
presets that send either state now get the other one.)

A change that needs both switches (blue ↔ red, green ↔ mute) passes through
one of the other two states between the two stomps — accepted. A section
change crossfades the IRs (`convSelect()`) and ramps to the section's VOL;
mute ramps to 0.

### IR sets

Each section points to a convolver set (`sec[].set`, `CONV_DRY` for bypass);
`setSlot[]` records which detent each of the `CONV_SETS` = 4 sets holds. A
new detent first looks for a set that already holds that slot (another
section, or an earlier load), else loads the WAV into a set no section uses
and the convolver isn't playing (`freeSet()`; waits up to 100 ms for a set
that is still fading out). Sections are checked starting with the active one.
If the slot has no usable WAV the section keeps its previous IR.

**Card:** without a card (or an unreadable one) nothing loads and SEL changes
are ignored; the IRs in RAM keep playing. When a card is mounted all sections
load again (it may be a different card). Until then the sections play dry.

### LED

| | |
|---|---|
| colour of the active section | normal |
| … blinking (2 Hz) | no card / card not readable |
| red → blue → green cycling | muted (without a card: one colour per blink) |
| a section's colour flickering for 0.6 s | its slot has no usable WAV |
| red blinking fast, nothing else | codec / audio start failed — `codecStatus` = 1 I2C error, 2 wrong chip ID, 3–8 register write failed |

---

## Open points

None of these block use; they collect what is known but not done.

* **Analog supply.** The CPU-load ripple at the block rate (now 3 kHz) passes
  the ferrite bead between the digital and analog 3.3 V. A supply with real
  kHz rejection (own LDO, or an RC filter if the headroom allows) and keeping
  digital return currents out of the analog ground would remove the whine
  for good — and help Purgatory the same way. Until then `MAIN_LOOP_WFI` stays 0.
* **LDO heat.** New PCBs with larger copper areas are ordered; ~150 mA at
  240 MHz.
* **RGB LED.** With the common anode at 3.3 V green and blue have little
  headroom, so there is no usable white (mute uses a colour cycle instead).
  Lower resistors on green / blue, or PWM on red, would allow a real white.
* **SD timeout.** `sd_diskio.c` waits without a usable timeout; a card pulled
  in the middle of a read hangs the main loop (audio keeps running).
* **CPU headroom** (43 % / 54 % now): the multiply-add loop runs at ~15
  cycles per complex multiply-add where ~5 would be ideal, cause unknown
  (pipeline, not memory) — a hand-written `VLDM` loop might give up to ~8
  points; or the CPU clock up to 300 MHz (VOS2 limit) at a bit more current.
* **SEL detent table** was measured on SEL_red only; blue and green behave
  the same in use. Separate tables if a pot ever differs.
* **Latency** below 1.2 ms would need an output phase offset against the
  input DMA (~0.3 ms) or the codec at 96 kHz (~0.2 ms, doubles the load) —
  not planned.

## Building

STM32CubeIDE 1.19 (CubeMX 6.15), Debug configuration at `-Og` (like
Purgatory), `convolver.c` at `-O2` (per-file option). Flash: 65 KB of 128 KB
(98 KB at -O0, 56 KB at -Os). Code outside USER CODE sections is regenerated
from `IRL.ioc`.

CMSIS-DSP: headers in `Drivers/CMSIS/DSP/Include`, the prebuilt
`Drivers/CMSIS/Lib/GCC/libarm_cortexM7lfsp_math.a` (from Purgatory); include
path, library path and library are set in `.cproject` for Debug and Release.
Length-specific FFT inits (`arm_rfft_32_fast_init_f32`,
`arm_rfft_512_fast_init_f32`) keep the other twiddle tables out of flash.
After editing `.cproject` outside the IDE, close and reopen the project.
