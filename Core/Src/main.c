/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "codecSetup.h"
#include "convolver.h"
#include "irLoader.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Audio: I2S2 full duplex, 48 kHz, 24 bit right-aligned in 32-bit words, L/R interleaved */
#define AUDIO_FRAMES   CONV_BLOCK              /* stereo frames per DMA half (0.33 ms) */
#define AUDIO_WORDS    (4u * AUDIO_FRAMES)     /* whole ring: 2 halves x frames x L/R */
#define AUDIO_FS       47991u                  /* actual codec rate (PLL3, README "Clocks") */

#define IR_FS          48000.0f                /* IRs are prepared for the nominal rate */
#define CARD_SETTLE_MS 250u
#define SW_DEBOUNCE_MS 20u

/* 1: sleep between interrupts (~50 mA less). But the CPU then switches between
 * sleep and the convolution burst at the audio block rate, and that supply
 * swing couples into the analog path as an audible whine - spinning keeps the
 * current even. */
#define MAIN_LOOP_WFI  0

/* Controls: three sections, one per LED colour (README "Controls") */
#define SEC_RED        0u
#define SEC_BLUE       1u
#define SEC_GREEN      2u
#define SECTIONS       3u
#define POTS           9u                      /* ADC1 ranks: SEL red/blue/green, then VOL, TILT per section */
#define POT_SEL(sec)   (sec)
#define POT_VOL(sec)   (3u + 2u * (sec))
#define POT_TILT(sec)  (4u + 2u * (sec))
#define POT_SMOOTH     0.1f                    /* one-pole per ADC scan (TIM3, 400 Hz): ~25 ms */
#define SEL_REVERSED   1                       /* PCB 2026-11-01: SEL pots' outer pins swapped */

#define SEL_DETENTS    11u                     /* bypass, then slots 01..10 */
#define SEL_BYPASS     0u                      /* first detent (fully counter-clockwise) */
#define SEL_NONE       0xFFu
#define SEL_HYST       0.25f                   /* hold a detent until 1/4 of the gap past the midpoint */
#define SEL_SETTLE_MS  150u                    /* a detent must hold this long before it loads */

#define GAIN_SMOOTH    0.002f                  /* output gain, per sample: ~10 ms (VOL, mute, section) */

/* Tilt EQ (README "Controls"): first-order shelf, unity at the pivot,
 * -t dB at low and +t dB at high frequencies, t = +-TILT_MAX_DB. */
#define TILT_PIVOT_HZ  1000.0f
#define TILT_MAX_DB    6.0f
#define TILT_DEAD      0.03f                   /* flat zone around the pot's centre */
#define TILT_SMOOTH    0.025f                  /* per audio block (3 kHz): ~13 ms */
#define LED_BLINK_MS   250u                    /* no card: the colour blinks */
#define LED_CYCLE_MS   300u                    /* mute: red -> blue -> green */
#define ERR_BLINK_MS   80u                     /* slot without a usable WAV: section colour flickers */
#define ERR_SHOW_MS    600u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c4;

I2S_HandleTypeDef hi2s2;
DMA_HandleTypeDef hdma_spi2_tx;
DMA_HandleTypeDef hdma_spi2_rx;

SD_HandleTypeDef hsd1;

TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
/* DMA targets: own MPU non-cacheable region (.dma_buffer in the linker script,
 * region 1 set up in USER CODE 1) - the D-cache is on. NOLOAD: cleared in main. */
__attribute__((section(".dma_buffer"))) static uint32_t adcBuf[AUDIO_WORDS];
__attribute__((section(".dma_buffer"))) static uint32_t dacBuf[AUDIO_WORDS];
__attribute__((section(".dma_buffer"))) static uint16_t potBuf[POTS];

volatile uint8_t codecStatus = 0xFF;   /* Codec_Init(): 0 OK, else the failing step */
volatile HAL_StatusTypeDef audioDmaStatus = HAL_ERROR;
volatile float audioInPeak = 0.0f;     /* largest |input| so far, 1.0 = ADC full scale */
volatile uint32_t audioCycles;         /* CPU cycles of the last audio block (DWT) */
volatile uint32_t audioCyclesMax;      /* ... of the longest one */
volatile uint32_t audioLoadPct;        /* audioCyclesMax relative to the block period */

typedef struct {
  uint8_t sel;                         /* detent applied: SEL_BYPASS (0), 1..10 = slot 01..10; SEL_NONE = none yet */
  uint8_t cand;                        /* detent the pot is on */
  uint32_t candSince;
  uint32_t set;                        /* convolver set with this section's IR, CONV_DRY = dry */
} section;

static section sec[SECTIONS];
static uint8_t setSlot[CONV_SETS];     /* detent whose IR a set holds, SEL_NONE = none */
static float irBuf[CONV_MAX_TAPS];
volatile irResult irStatus = IR_OK;    /* result of the last load */

volatile float potVal[POTS];           /* smoothed, 0..1 */
volatile uint8_t activeSec = SEC_RED;  /* from the footswitches */
volatile bool muted;
static volatile float outGainTarget;   /* VOL of the active section, 0 when muted */
static float outGain;
static volatile float tiltTargetDb;    /* TILT of the active section, 0 in bypass */
static float tiltDb, tiltX1, tiltY1;
static float tiltWc, tiltBilinK;       /* pivot (rad/s), bilinear constant prewarped to it */

extern Disk_drvTypeDef disk;           /* ff_gen_drv.c */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C4_Init(void);
static void MX_I2S2_Init(void);
static void MX_TIM3_Init(void);
static void MX_SDMMC1_SD_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void ledSet(bool r, bool g, bool b)   /* common anode: low = on */
{
  HAL_GPIO_WritePin(LED_red_GPIO_Port,   LED_red_Pin,   r ? GPIO_PIN_RESET : GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED_green_GPIO_Port, LED_green_Pin, g ? GPIO_PIN_RESET : GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED_blue_GPIO_Port,  LED_blue_Pin,  b ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void ledSection(uint32_t s, bool on)
{
  ledSet(on && s == SEC_RED, on && s == SEC_GREEN, on && s == SEC_BLUE);
}

static inline float audioFromCodec(uint32_t w)
{
  return (float)((int32_t)(w << 8) >> 8) * (1.0f / 8388608.0f);   /* sign-extend 24 bit */
}

static inline uint32_t audioToCodec(float x)
{
  float s = x * 8388608.0f;
  if (s > 8388607.0f) s = 8388607.0f;
  else if (s < -8388608.0f) s = -8388608.0f;
  return (uint32_t)(int32_t)s & 0x00FFFFFFu;
}

/* One DMA half: left channel (guitar) through the IR and the section's volume;
 * the right DAC is muted in codecSetup.c */
static void audioProcess(const uint32_t *in, uint32_t *out)
{
  uint32_t t0 = DWT->CYCCNT;
  float x[AUDIO_FRAMES], y[AUDIO_FRAMES];
  for (uint32_t n = 0; n < AUDIO_FRAMES; n++) {
    x[n] = audioFromCodec(in[2u * n]);
    float a = x[n] < 0.0f ? -x[n] : x[n];
    if (a > audioInPeak) audioInPeak = a;
  }
  convProcess(x, y);

  /* Tilt: H(s) = k (s + wc/k) / (s + wc k), k = 10^(t/20) -> 1/k at DC, k at
   * high frequencies, |H| = 1 at wc. Bilinear, coefficients once per block. */
  tiltDb += TILT_SMOOTH * (tiltTargetDb - tiltDb);
  float k = expf(tiltDb * 0.115129255f);               /* ln(10) / 20 */
  float za = tiltWc / k, pb = tiltWc * k, K = tiltBilinK;
  float inv = 1.0f / (K + pb);
  float b0 = k * (K + za) * inv, b1 = k * (za - K) * inv, a1 = (pb - K) * inv;
  float x1 = tiltX1, y1 = tiltY1;

  float g = outGain, gt = outGainTarget;
  for (uint32_t n = 0; n < AUDIO_FRAMES; n++) {
    float t = b0 * y[n] + b1 * x1 - a1 * y1;
    x1 = y[n];
    y1 = t;
    g += GAIN_SMOOTH * (gt - g);
    out[2u * n] = audioToCodec(g * t);
    out[2u * n + 1u] = 0u;
  }
  tiltX1 = x1;
  tiltY1 = y1;
  outGain = g;
  uint32_t c = DWT->CYCCNT - t0;
  audioCycles = c;
  if (c > audioCyclesMax) audioCyclesMax = c;
}

void HAL_I2SEx_TxRxHalfCpltCallback(I2S_HandleTypeDef *hi2s)
{
  (void)hi2s;
  audioProcess(&adcBuf[0], &dacBuf[0]);
}

void HAL_I2SEx_TxRxCpltCallback(I2S_HandleTypeDef *hi2s)
{
  (void)hi2s;
  audioProcess(&adcBuf[2u * AUDIO_FRAMES], &dacBuf[2u * AUDIO_FRAMES]);
}

/* End of an ADC scan (TIM3, 400 Hz): smooth all pots. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1) return;
  for (uint32_t i = 0; i < POTS; i++) {
    float v = (float)potBuf[i] * (1.0f / 4095.0f);
#if SEL_REVERSED
    if (i < SECTIONS) v = 1.0f - v;    /* POT_SEL(sec) == sec */
#endif
    potVal[i] += POT_SMOOTH * (v - potVal[i]);
  }
}

/* VOL pot -> gain: square law, unity at noon, +12 dB at full. */
static float volGain(float v)
{
  return 4.0f * v * v;
}

/* TILT pot -> dB: -TILT_MAX_DB .. +TILT_MAX_DB, flat around the centre. */
static float tiltFromPot(float v)
{
  float x = v - 0.5f;
  if (x > TILT_DEAD) x -= TILT_DEAD;
  else if (x < -TILT_DEAD) x += TILT_DEAD;
  else x = 0.0f;
  return x * (TILT_MAX_DB / (0.5f - TILT_DEAD));
}

/* Pot value (potVal, 0..1) at each SEL detent, measured on SEL_red. Not
 * evenly spaced: the two detents at each end are only ~0.04 apart. */
static const float selCenter[SEL_DETENTS] = {
  0.000f, 0.036f, 0.145f, 0.252f, 0.370f, 0.501f, 0.632f, 0.749f, 0.856f, 0.962f, 1.000f
};

/* SEL pot -> detent 0..10: the nearest centre, but the current detent holds
 * until the pot is SEL_HYST of the gap past the midpoint to its neighbour. */
static uint8_t selDetent(float v, uint8_t cur)
{
  if (cur != SEL_NONE) {
    float lo = -1.0f, hi = 2.0f;
    if (cur > 0u) {
      float gap = selCenter[cur] - selCenter[cur - 1u];
      lo = selCenter[cur] - (0.5f + SEL_HYST) * gap;
    }
    if (cur < SEL_DETENTS - 1u) {
      float gap = selCenter[cur + 1u] - selCenter[cur];
      hi = selCenter[cur] + (0.5f + SEL_HYST) * gap;
    }
    if (v > lo && v < hi) return cur;
  }
  uint8_t d = 0;
  for (uint8_t i = 1; i < SEL_DETENTS; i++) {
    float e = v - selCenter[i], ed = v - selCenter[d];
    if (e * e < ed * ed) d = i;
  }
  return d;
}

/* Convolver set no section uses and the convolver isn't playing, or -1. */
static int32_t freeSet(void)
{
  for (uint32_t t = 0; t < CONV_SETS; t++) {
    bool used = convBusy(t);
    for (uint32_t i = 0; i < SECTIONS; i++) {
      if (sec[i].set == t) used = true;
    }
    if (!used) return (int32_t)t;
  }
  return -1;
}

/* Give section s the IR of detent d. False if the slot has no usable WAV;
 * the section then keeps its previous IR. */
static bool sectionLoad(uint32_t s, uint8_t d)
{
  if (d == SEL_BYPASS) {
    sec[s].set = CONV_DRY;
    return true;
  }
  for (uint32_t t = 0; t < CONV_SETS; t++) {           /* already in RAM (another section, or earlier) */
    if (setSlot[t] == d) {
      sec[s].set = t;
      return true;
    }
  }
  uint32_t len = 0;
  irStatus = irLoadSlot(d, irBuf, CONV_MAX_TAPS, &len, IR_FS);
  if (irStatus != IR_OK) return false;
  int32_t t;
  uint32_t t0 = HAL_GetTick();
  while ((t = freeSet()) < 0) {                        /* the spare is still fading out (~21 ms) */
    if (HAL_GetTick() - t0 > 100u) return false;
  }
  setSlot[t] = SEL_NONE;
  convBuild((uint32_t)t, irBuf, len);
  setSlot[t] = d;
  sec[s].set = (uint32_t)t;
  return true;
}

/* Latching footswitches to GND (external pull-ups): bit 0 = SW_1, bit 1 = SW_2 closed. */
static uint8_t footswitches(uint32_t now)
{
  static uint8_t stable = 0xFFu, last;
  static uint32_t since;
  uint8_t raw = (HAL_GPIO_ReadPin(SW_1_GPIO_Port, SW_1_Pin) == GPIO_PIN_RESET ? 1u : 0u)
              | (HAL_GPIO_ReadPin(SW_2_GPIO_Port, SW_2_Pin) == GPIO_PIN_RESET ? 2u : 0u);
  if (stable == 0xFFu) stable = last = raw;            /* first call: take as is */
  if (raw != last) {
    last = raw;
    since = now;
  } else if (raw != stable && now - since >= SW_DEBOUNCE_MS) {
    stable = raw;
  }
  return stable;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* MPU region 1: the DMA buffers as normal, non-cacheable memory. Set before
   * MPU_Config(), which keeps it (it only disables, adds region 0, enables). */
  extern uint32_t _sdma_buffer;
  MPU_Region_InitTypeDef mpu = {0};
  mpu.Enable           = MPU_REGION_ENABLE;
  mpu.Number           = MPU_REGION_NUMBER1;
  mpu.BaseAddress      = (uint32_t)&_sdma_buffer;
  mpu.Size             = MPU_REGION_SIZE_2KB;
  mpu.SubRegionDisable = 0x00;
  mpu.TypeExtField     = MPU_TEX_LEVEL1;
  mpu.AccessPermission = MPU_REGION_FULL_ACCESS;
  mpu.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
  mpu.IsShareable      = MPU_ACCESS_SHAREABLE;
  mpu.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
  mpu.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&mpu);
  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* Caches on (the convolution streams ~77 KB of IR spectra per block). The
   * SD driver is polled (CPU copies), the only DMA targets are in .dma_buffer. */
  SCB_EnableICache();
  SCB_EnableDCache();

  /* DWT cycle counter for audioCycles */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55u;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C4_Init();
  MX_I2S2_Init();
  MX_TIM3_Init();
  MX_SDMMC1_SD_Init();
  MX_FATFS_Init();
  /* USER CODE BEGIN 2 */
  ledSet(false, false, false);

  memset(adcBuf, 0, sizeof adcBuf);
  memset(dacBuf, 0, sizeof dacBuf);
  memset(potBuf, 0, sizeof potBuf);
  for (uint32_t i = 0; i < SECTIONS; i++) {
    sec[i].sel = sec[i].cand = SEL_NONE;
    sec[i].set = CONV_DRY;
  }
  memset(setSlot, SEL_NONE, sizeof setSlot);
  convInit();                            /* dry until card IRs are loaded */
  tiltWc = 2.0f * 3.14159265f * TILT_PIVOT_HZ;
  tiltBilinK = tiltWc / tanf(tiltWc / (2.0f * (float)AUDIO_FS));

  HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)potBuf, POTS);
  HAL_TIM_Base_Start(&htim3);            /* TRGO starts each ADC scan */

  codecStatus = Codec_Init();
  if (codecStatus == 0) {
    /* Size = DMA items, here 32-bit words */
    audioDmaStatus = HAL_I2SEx_TransmitReceive_DMA(&hi2s2, (uint16_t *)dacBuf, (uint16_t *)adcBuf, AUDIO_WORDS);
  }

  uint32_t cardSince = HAL_GetTick();
  bool cardMounted = false, cardFailed = false;
  uint32_t errUntil = 0, errSec = 0;
  const uint32_t cyclesPerBlock = (uint32_t)((uint64_t)SystemCoreClock * AUDIO_FRAMES / AUDIO_FS);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (codecStatus != 0 || audioDmaStatus != HAL_OK) {
      static bool blink;
      blink = !blink;
      ledSet(blink, false, false);       /* red blinking: codec / audio start failed */
      HAL_Delay(250);
      continue;
    }

    uint32_t now = HAL_GetTick();
    audioLoadPct = audioCyclesMax * 100u / cyclesPerBlock;

    /* Card in/out. Without a card nothing is loaded; the IRs in RAM keep playing. */
    if (BSP_SD_IsDetected() != SD_PRESENT) {
      if (cardMounted) {
        f_mount(NULL, SDPath, 0);
        disk.is_initialized[0] = 0;      /* else diskio never re-inits the next card */
        cardMounted = false;
      }
      cardFailed = false;
      cardSince = now;
    } else if (!cardMounted && !cardFailed && now - cardSince >= CARD_SETTLE_MS) {
      if (f_mount(&SDFatFS, SDPath, 1) == FR_OK) {
        cardMounted = true;
        memset(setSlot, SEL_NONE, sizeof setSlot);      /* maybe another card: load all sections again */
        for (uint32_t i = 0; i < SECTIONS; i++) sec[i].sel = SEL_NONE;
      } else {
        cardFailed = true;               /* retried after the card is re-inserted */
        disk.is_initialized[0] = 0;
      }
    }

    /* Footswitches / Ext SW: SW_1 = blue, SW_2 = red, none = green (so the pedal plays
     * with nothing plugged in), both = mute */
    uint8_t fs = footswitches(now);
    muted = fs == 3u;
    if (fs == 1u) activeSec = SEC_BLUE;
    else if (fs == 2u) activeSec = SEC_RED;
    else if (fs == 0u) activeSec = SEC_GREEN;

    /* SEL pots: a detent that held SEL_SETTLE_MS loads; the active section first. */
    for (uint32_t k = 0; k < SECTIONS; k++) {
      uint32_t i = (activeSec + k) % SECTIONS;
      uint8_t d = selDetent(potVal[POT_SEL(i)], sec[i].cand);
      if (d != sec[i].cand) {
        sec[i].cand = d;
        sec[i].candSince = now;
      }
      if (cardMounted && sec[i].cand != sec[i].sel && now - sec[i].candSince >= SEL_SETTLE_MS) {
        sec[i].sel = sec[i].cand;
        if (!sectionLoad(i, sec[i].sel)) {
          errSec = i;
          errUntil = HAL_GetTick() + ERR_SHOW_MS;
        }
        now = HAL_GetTick();
      }
    }

    convSelect(sec[activeSec].set);      /* crossfades when it changes */
    outGainTarget = muted ? 0.0f : volGain(potVal[POT_VOL(activeSec)]);
    tiltTargetDb = sec[activeSec].set == CONV_DRY ? 0.0f : tiltFromPot(potVal[POT_TILT(activeSec)]);

    /* LED: the active section's colour; mute cycles red -> blue -> green;
     * no card -> that blinks (when muted: next colour each blink, switched
     * while dark); a failed slot flickers in its section's colour. */
    if ((int32_t)(errUntil - now) > 0) {
      ledSection(errSec, (now / ERR_BLINK_MS) & 1u);
    } else {
      uint32_t step = cardMounted ? LED_CYCLE_MS : 2u * LED_BLINK_MS;
      uint32_t colour = muted ? (now / step) % SECTIONS : activeSec;
      ledSection(colour, cardMounted || ((now / LED_BLINK_MS) & 1u));
    }

#if MAIN_LOOP_WFI
    __WFI();
#endif
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 60;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 1;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC|RCC_PERIPHCLK_SDMMC;
  PeriphClkInitStruct.PLL2.PLL2M = 1;
  PeriphClkInitStruct.PLL2.PLL2N = 24;
  PeriphClkInitStruct.PLL2.PLL2P = 4;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.SdmmcClockSelection = RCC_SDMMCCLKSOURCE_PLL2;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 9;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T3_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = ENABLE;
  hadc1.Init.Oversampling.Ratio = 8;
  hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_3;
  hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
  hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_64CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_18;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_19;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = ADC_REGULAR_RANK_6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_7;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = ADC_REGULAR_RANK_8;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_9;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C4_Init(void)
{

  /* USER CODE BEGIN I2C4_Init 0 */

  /* USER CODE END I2C4_Init 0 */

  /* USER CODE BEGIN I2C4_Init 1 */

  /* USER CODE END I2C4_Init 1 */
  hi2c4.Instance = I2C4;
  hi2c4.Init.Timing = 0x107075B0;
  hi2c4.Init.OwnAddress1 = 0;
  hi2c4.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c4.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c4.Init.OwnAddress2 = 0;
  hi2c4.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c4.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c4.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c4, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c4, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C4_Init 2 */

  /* USER CODE END I2C4_Init 2 */

}

/**
  * @brief I2S2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S2_Init(void)
{

  /* USER CODE BEGIN I2S2_Init 0 */

  /* USER CODE END I2S2_Init 0 */

  /* USER CODE BEGIN I2S2_Init 1 */

  /* USER CODE END I2S2_Init 1 */
  hi2s2.Instance = SPI2;
  hi2s2.Init.Mode = I2S_MODE_MASTER_FULLDUPLEX;
  hi2s2.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s2.Init.DataFormat = I2S_DATAFORMAT_24B;
  hi2s2.Init.MCLKOutput = I2S_MCLKOUTPUT_ENABLE;
  hi2s2.Init.AudioFreq = I2S_AUDIOFREQ_48K;
  hi2s2.Init.CPOL = I2S_CPOL_LOW;
  hi2s2.Init.FirstBit = I2S_FIRSTBIT_MSB;
  hi2s2.Init.WSInversion = I2S_WS_INVERSION_DISABLE;
  hi2s2.Init.Data24BitAlignment = I2S_DATA_24BIT_ALIGNMENT_RIGHT;
  hi2s2.Init.MasterKeepIOState = I2S_MASTER_KEEP_IO_STATE_DISABLE;
  if (HAL_I2S_Init(&hi2s2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S2_Init 2 */

  /* USER CODE END I2S2_Init 2 */

}

/**
  * @brief SDMMC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SDMMC1_SD_Init(void)
{

  /* USER CODE BEGIN SDMMC1_Init 0 */

  /* USER CODE END SDMMC1_Init 0 */

  /* USER CODE BEGIN SDMMC1_Init 1 */
  /* Only fill in hsd1 here: the card is brought up by FatFs (BSP_SD_Init, after
   * the card-detect check) when it is mounted. A HAL_SD_Init at boot would end in
   * Error_Handler without a card. */
#define HAL_SD_Init(h) HAL_OK
  /* USER CODE END SDMMC1_Init 1 */
  hsd1.Instance = SDMMC1;
  hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
  hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
  hsd1.Init.BusWide = SDMMC_BUS_WIDE_4B;
  hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
  hsd1.Init.ClockDiv = 2;
  if (HAL_SD_Init(&hsd1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SDMMC1_Init 2 */
#undef HAL_SD_Init
  /* USER CODE END SDMMC1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 30000-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 10-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, LED_red_Pin|LED_green_Pin|LED_blue_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Codec_RST_GPIO_Port, Codec_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : SD_CD_Pin */
  GPIO_InitStruct.Pin = SD_CD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(SD_CD_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SW_2_Pin */
  GPIO_InitStruct.Pin = SW_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SW_2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SW_1_Pin */
  GPIO_InitStruct.Pin = SW_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SW_1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_red_Pin LED_green_Pin LED_blue_Pin */
  GPIO_InitStruct.Pin = LED_red_Pin|LED_green_Pin|LED_blue_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : Codec_RST_Pin */
  GPIO_InitStruct.Pin = Codec_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Codec_RST_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
