# IRL

Firmware for a **standalone impulse-response loader** guitar pedal on an
STM32H750VB: cab IRs are read from a microSD card and convolved with the
guitar signal. Same platform as the sibling pedals Purgatory and Indulgence
(STM32H750 + CS4270 codec + analog front end).

No RTOS — the audio runs in the I2S DMA interrupt, SD access and controls in
the `main()` super-loop.

**Status:** bring-up. SD card (FAT32 read/write) and the audio path (48 kHz /
24-bit passthrough) are tested on the hardware. WAV loading and the
convolution are next.

---

## Hardware

| | |
|---|---|
| MCU | STM32H750VBT6, Cortex-M7 @ 480 MHz, 128 KB flash, 1 MB RAM (D1 512 KB) |
| Audio codec | Cirrus Logic CS4270, I2S2 full-duplex DMA, **48 kHz / 24-bit**, config over I2C4 (addr `0x48`), reset on PB14 |
| Channels | left channel processed, right DAC muted (`REG_CONFIG_SETTINGS` in `codecSetup.c`) |
| SD card | microSD socket (Amphenol GTF4P17131HR, legacy pins only) on SDMMC1, 4-bit, 21 MHz; card detect PC13 (pull-up, low = card) |
| Controls | pots on ADC1 (9 channels, DMA2_Stream0); switches SW_1 / SW_2 on PD1 / PD0 (external pull-ups) |
| LED | RGB, **common anode** (low = on): red PE9, green PE10, blue PE11 |
| Caches | I-cache and D-cache are not enabled → no DMA coherency handling needed today |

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
the IR playback rate — inaudible.

---

## Audio

`AUDIO_FRAMES` = 32 stereo frames per DMA half (0.67 ms); the ring is
2 × 32 × L/R 32-bit words. Samples arrive as 24 bits **right-aligned** in the
32-bit word (CubeMX does not expose the alignment), so `audioFromCodec()`
sign-extends with `(int32_t)(w << 8) >> 8` and scales to ±1.0;
`audioToCodec()` clamps and masks back to 24 bits.

`HAL_I2SEx_TransmitReceive_DMA`'s `Size` is the DMA item count — here 32-bit
words (`AUDIO_WORDS`), despite the HAL comment talking about 16-bit units.

`audioInPeak` keeps the largest input level since startup (1.0 = ADC full
scale) for checking the input gain.

**I2S pin speed.** MCK (PC6) carries 12.3 MHz. At CubeMX's default *Low*
speed it is slew-limited and the CS4270 produces idle tones (lesson from
Purgatory), so all I2S pins are set to *Very High* in the `.ioc`.

---

## SD card / FatFs

CubeMX FatFs (R0.12) with the SD **polling** driver: FAT32 only (no exFAT —
64 GB+ SDXC cards must be reformatted to FAT32), code page 437, long file
names with a static buffer. Hardware flow control is on, so audio interrupts
can't over/underrun the SDMMC FIFO during polled transfers.

Changes made in USER CODE sections (survive regeneration):

* **No boot hang without a card.** The generated `MX_SDMMC1_SD_Init()` calls
  `HAL_SD_Init()`, which ends in `Error_Handler()` when no card is inserted.
  `#define HAL_SD_Init(h) HAL_OK` around the generated call (SDMMC1_Init 1/2)
  keeps only the `hsd1` setup; the card is started by FatFs
  (`f_mount` → `BSP_SD_Init`, after the card-detect check).
* **Stack 0x2000** (`.ioc` Project Manager and both linker scripts): FatFs
  objects on the stack don't fit the default 1 KB.

Known limits (to handle later):

* **Hot swap:** `disk_initialize()` in `diskio.c` only initialises once
  (`disk.is_initialized`), so a re-inserted card isn't set up again.
* **Timeouts:** `sd_diskio.c` waits with `SD_TIMEOUT` = 0xFFFFFFFF ms and an
  unbounded card-state loop — a card pulled mid-access hangs.

### Card layout

Folders `01` … `10`, one WAV each (48 kHz, mono, 24-bit PCM). Cards written
on a Mac also carry `._*.wav` AppleDouble files (4 KB metadata, not audio) —
the loader must skip names starting with `._`.

---

## Bring-up tests in `main.c`

* **SD test** (`sdTest()`): when a card is detected, mount, write 1 MB to
  `IRLTEST.BIN`, read it back and compare. LED: blue = waiting for a card,
  white = running, green = OK, red = mount, yellow = write, magenta =
  read/verify failed. Results in `sdTestStage`, `sdTestFr`, `sdWriteMs`,
  `sdReadMs`, `sdMismatch`.
* **Passthrough:** the left input goes through the float conversion straight
  to the left output.
* **Codec / audio start failure:** LED blinks red; `codecStatus` = 1 I2C
  error, 2 wrong chip ID, 3–8 register write failed.

---

## Building

STM32CubeIDE 1.19 (CubeMX 6.15), Debug configuration. Code outside USER CODE
sections is regenerated from `IRL.ioc`.
