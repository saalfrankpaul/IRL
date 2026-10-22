# IRL

Firmware for a **standalone impulse-response loader** guitar pedal on an
STM32H750VB: cab IRs are read from a microSD card and convolved with the
guitar signal. Same platform as the sibling pedals Purgatory and Indulgence
(STM32H750 + CS4270 codec + analog front end).

No RTOS — the audio (convolution included) runs in the I2S DMA interrupt, SD
access and controls in the `main()` super-loop.

**Status:** the audio path (48 kHz / 24-bit), SD card and the two-stage
convolution with full-length IRs (up to 203 ms) are tested on the hardware:
CPU load 10 % at 480 MHz, IR switches crossfade without a dip. The controls
are still an interim test UI (SW_1 / SW_2 step through the card slots); the
planned three-section control logic is described under [Planned](#planned).

---

## Hardware

| | |
|---|---|
| MCU | STM32H750VBT6, Cortex-M7 @ 480 MHz, 128 KB flash, 1 MB RAM (D1 512 KB) |
| Audio codec | Cirrus Logic CS4270, I2S2 full-duplex DMA, **48 kHz / 24-bit**, config over I2C4 (addr `0x48`), reset on PB14 |
| Channels | left channel processed, right DAC muted (`REG_CONFIG_SETTINGS` in `codecSetup.c`) |
| SD card | microSD socket (Amphenol GTF4P17131HR, legacy pins only) on SDMMC1, 4-bit, 21 MHz; card detect PC13 (pull-up, low = card) |
| Controls | 9 pots on ADC1 (DMA2_Stream0, not used yet); latching footswitches SW_1 / SW_2 on PD1 / PD0 (to GND, external pull-ups) |
| LED | RGB, **common anode** (low = on): red PE9, green PE10, blue PE11. At 3.3 V green and blue have little headroom, so "all on" looks reddish rather than white |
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
| CPU | PLL1 (HSE 8 MHz) | 480 MHz |
| SDMMC1 kernel | PLL2R | 84 MHz → card clock 84 / (2·ClockDiv 2) = 21 MHz |
| ADC | PLL2P | 42 MHz |
| I2S2 (SPI123) | PLL3P, N = 86, P = 14 | 49.14 MHz → **47.991 kHz** (−0.01 %), MCK = 256·Fs |

The codec runs entirely off MCK, so the 0.02 % offset from 48 kHz only scales
the IR playback rate — inaudible. IRs are prepared for the nominal 48 kHz.

---

## Audio

`AUDIO_FRAMES` = `CONV_BLOCK` = 32 stereo frames per DMA half (0.67 ms); the
ring is 2 × 32 × L/R 32-bit words. Samples arrive as 24 bits **right-aligned**
in the 32-bit word (CubeMX does not expose the alignment), so
`audioFromCodec()` sign-extends with `(int32_t)(w << 8) >> 8` and scales to
±1.0; `audioToCodec()` clamps and masks back to 24 bits. Per block the left
input goes through `convProcess()` to the left output.

`HAL_I2SEx_TransmitReceive_DMA`'s `Size` is the DMA item count — here 32-bit
words (`AUDIO_WORDS`), despite the HAL comment talking about 16-bit units.

**Latency** ≈ 1.8 ms: 2 × 32 frames of DMA ping-pong (1.33 ms) plus the
CS4270's ADC/DAC filters (≈ 0.4–0.5 ms, datasheet estimate). The convolution
adds nothing (stage 1 works on the audio block itself).

Debugger variables:

| Variable | Meaning |
|---|---|
| `audioInPeak` | largest input level since startup, 1.0 = ADC full scale |
| `audioCycles` / `audioCyclesMax` | CPU cycles of the last / longest audio block (DWT cycle counter) |
| `audioLoadPct` | `audioCyclesMax` relative to the block period (320 k cycles at 480 MHz) |
| `irSlot`, `irStatus`, `irTaps` | slot playing, last load result (`irResult`, 0 = OK), its length |

**I2S pin speed.** MCK (PC6) carries 12.3 MHz. At CubeMX's default *Low*
speed it is slew-limited and the CS4270 produces idle tones (lesson from
Purgatory), so all I2S pins are set to *Very High* in the `.ioc`.

**Whine from the CPU load (`MAIN_LOOP_WFI`).** The audio work runs in a burst
once per block, so the supply current swings at the 1.5 kHz block rate
(47991 / 32) and couples into the analog path as a faint high whine — the same
mechanism as Purgatory's 375 Hz line. The ferrite bead between the digital and
analog supplies does not help at kHz. Sleeping in the main loop (`__WFI()`,
`MAIN_LOOP_WFI 1`) saves ~50 mA (270 → 218 mA) but makes the swing larger and
the whine louder; spinning (`MAIN_LOOP_WFI 0`, default) keeps the current even.
With the two-stage convolution (small, evenly spread work) the whine is almost
gone without WFI and a bit quieter with it. A hardware fix would be an analog
supply with real kHz rejection (its own LDO or an RC filter), and keeping
digital return currents out of the analog ground.

---

## Convolution

`convolver.c` — two-stage uniformly partitioned overlap-save (CMSIS-DSP
`arm_rfft_fast_f32`).

| | Stage 1 | Stage 2 |
|---|---|---|
| IR taps | 0 … 511 | 512 … 9727 |
| Partitions | 16 × 32 (`CONV_P1` × `CONV_B1`) | 36 × 256 (`CONV_P2` × `CONV_B2`) |
| FFT | 64-point | 512-point |
| Computed | every audio block | one 256-sample block spread over 8 audio blocks |

Max IR length `CONV_MAX_TAPS` = 9728 taps = 203 ms at 48 kHz.

**Overlap-save.** Each stage keeps a frequency-domain delay line (FDL) of past
input spectra: the last two input blocks `[prev | cur]` are FFT'd, the output
spectrum is `Σ_p FDL[block − p] · H[p]`, and the second half of its inverse
FFT is the output block. `H[p]` is the FFT of IR partition p, zero-padded to
twice the partition length. CMSIS packs the real-FFT spectrum as `[0]` = DC,
`[1]` = Nyquist, then re/im pairs; `macSpectra()` handles the first pair as
two real products.

**Stage-2 timing** (`bc` = audio block index mod 8): the 256 input samples of
blocks 8j … 8j+7 are FFT'd at block 8j+8, multiplied over blocks 8j+8 … 8j+15
(partitions per block `slotParts` = 3, 5, 5, 5, 5, 5, 5, 3 — the FFT and IFFT
blocks do fewer), inverse-FFT'd at 8j+15 and played in blocks 8j+16 … 8j+23.
That is 512 samples after their input — exactly where stage 2's taps start,
so the two stages join seamlessly and the load is nearly the same in every
block.

**Speed.** `macSpectra()` works in 8-float tiles with the running sums in
registers across all partitions, writes one product per statement (otherwise
GCC computes a temporary and adds it, instead of one fused multiply-add), and
prefetches (`PLD`) the IR spectra that stream from AXI SRAM. `convolver.c` is
built at `-O2` also in Debug (per-file option in `.cproject`). Result: 10 %
CPU at 480 MHz, vs 52 % for the first single-stage version (300 × 32-sample
partitions, memory-bound at ~17 cycles per complex multiply-add).

**IR sets and switching.** `CONV_SETS` = 4 prepared IRs stay in RAM (77.8 KB
each) plus `CONV_DRY`, a unit impulse (input unchanged). `convBuild()` (main
loop) fills a set that is not busy (`convBusy()`); `convSelect()` requests a
switch, the latest request wins. A switch runs a second lane: it starts at a
stage-2 boundary, is "warm" once its first stage-2 block is done, then the two
lanes crossfade linearly over 16 blocks (10.7 ms); at most ~21 ms in total.
Both lanes share the input FDLs, so the new IR is exact at once, tail
included. During a switch the load roughly doubles.

The schedule was checked in a Python model against a direct convolution
(exact to 1e-13, including switches to long and short IRs).

---

## IR loading

`irLoader.c`, in the main loop (polled SD reads; the audio ISR preempts it).

* **File:** the first `.wav` in folder `01` … `10` (directory order). Skipped:
  directories, hidden/system files and names starting with `.` — macOS
  writes `._*.wav` AppleDouble files (4 KB metadata, not audio).
* **Formats:** RIFF/WAVE, PCM 16/24/32-bit or 32-bit float, also
  WAVE_FORMAT_EXTENSIBLE; any channel count (channel 0 is used); 8–192 kHz.
* **Resampling:** other rates than 48 kHz are converted by linear
  interpolation (cab IRs carry little above 20 kHz). Source buffer
  `IR_SRC_MAX` = 19200 frames (200 ms at 96 kHz).
* **Shaping:** longer IRs are cut at `CONV_MAX_TAPS`; the end is faded out
  with a half cosine (up to 10 ms, at most 1/8 of the IR); then the IR is
  normalised to `sqrt(Σh²)` = `IR_LEVEL` (0.5, white-noise gain −6 dB) so
  different IRs play at a similar level.

Results (`irResult`): `IR_OK`, `IR_NO_FILE` (no folder / no usable WAV),
`IR_BAD_FORMAT` (not RIFF/WAVE, unsupported format, silent), `IR_READ_ERROR`.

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
| DTCM (0-wait, no DMA) — `.dtcm_bss` | convolver FDLs (4 KB + 72 KB), lanes, work buffers: ≈ 89 KB of 128 KB |
| RAM_D1 `.dma_buffer` | `adcBuf` / `dacBuf` (I2S DMA), own 2 KB region made **non-cacheable by MPU region 1** |
| RAM_D1 `.bss` | 4 IR spectrum sets (311 KB), `irBuf` (38 KB), loader source buffer (75 KB), FatFs; ≈ 437 KB, plus stack/heap 8.5 KB, of 512 KB |

MPU region 1 is configured in USER CODE 1, before the generated
`MPU_Config()` (which only disables the MPU, sets region 0 and enables it
again, so region 1 survives). Both `.dma_buffer` and `.dtcm_bss` are NOLOAD:
`main()` and `convInit()` clear them. The sections are only in
`STM32H750VBTX_FLASH.ld` (the RAM linker script is not used).

---

## Interim controls (test UI)

| | |
|---|---|
| LED blue | no card (the IR that was playing stays) |
| LED off | loading |
| LED green | IR loaded |
| LED yellow | slot has no usable WAV (previous IR stays) |
| LED red | card not readable (retried after re-inserting) |
| LED red blinking | codec / audio start failed — `codecStatus` = 1 I2C error, 2 wrong chip ID, 3–8 register write failed |
| SW_1 / SW_2 | next / previous slot (on a high → low edge, 20 ms debounce) |

Until a card IR is loaded the convolver plays `CONV_DRY` (dry signal).

## Planned

Three sections like Purgatory, one per LED colour (red / blue / green), each
with three pots:

* **VOL_\*** — section volume (also on the bypass signal).
* **TILT_\*** — tilt EQ (not implemented yet).
* **SEL_\*** — pot with 11 detents: slots 01 … 10, and bypass (dry). A new
  slot loads after the detent is stable for ~150 ms; thresholds between the
  detents with hysteresis; ADC at 12 bits.

Latching footswitches (to GND) select the section: none → red, SW_1 → blue,
SW_2 → green, both → mute (faded). Changing from blue to green passes through
red or mute between the two stomps — accepted. The three selected IRs stay in
RAM (`CONV_SETS` = 3 + 1 spare for loading). LED = colour of the active
section, white when muted, blinking red without a card (SEL changes are then
ignored).

---

## Building

STM32CubeIDE 1.19 (CubeMX 6.15), Debug configuration (`-O0`, `convolver.c`
`-O2`). Code outside USER CODE sections is regenerated from `IRL.ioc`.

CMSIS-DSP: headers in `Drivers/CMSIS/DSP/Include`, the prebuilt
`Drivers/CMSIS/Lib/GCC/libarm_cortexM7lfsp_math.a` (from Purgatory); include
path, library path and library are set in `.cproject` for Debug and Release.
Length-specific FFT inits (`arm_rfft_64_fast_init_f32`,
`arm_rfft_512_fast_init_f32`) keep the other twiddle tables out of flash.
After editing `.cproject` outside the IDE, close and reopen the project.
