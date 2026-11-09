/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define SD_CD_Pin GPIO_PIN_13
#define SD_CD_GPIO_Port GPIOC
#define SEL_red_Pin GPIO_PIN_0
#define SEL_red_GPIO_Port GPIOC
#define SEL_blue_Pin GPIO_PIN_1
#define SEL_blue_GPIO_Port GPIOC
#define SEL_green_Pin GPIO_PIN_4
#define SEL_green_GPIO_Port GPIOA
#define VOL_red_Pin GPIO_PIN_5
#define VOL_red_GPIO_Port GPIOA
#define TILT_red_Pin GPIO_PIN_6
#define TILT_red_GPIO_Port GPIOA
#define VOL_blue_Pin GPIO_PIN_7
#define VOL_blue_GPIO_Port GPIOA
#define TILT_blue_Pin GPIO_PIN_4
#define TILT_blue_GPIO_Port GPIOC
#define VOL_green_Pin GPIO_PIN_5
#define VOL_green_GPIO_Port GPIOC
#define TILT_green_Pin GPIO_PIN_0
#define TILT_green_GPIO_Port GPIOB
#define SW_2_Pin GPIO_PIN_2
#define SW_2_GPIO_Port GPIOB
#define SW_1_Pin GPIO_PIN_7
#define SW_1_GPIO_Port GPIOE
#define LED_red_Pin GPIO_PIN_9
#define LED_red_GPIO_Port GPIOE
#define LED_green_Pin GPIO_PIN_10
#define LED_green_GPIO_Port GPIOE
#define LED_blue_Pin GPIO_PIN_11
#define LED_blue_GPIO_Port GPIOE
#define Codec_RST_Pin GPIO_PIN_14
#define Codec_RST_GPIO_Port GPIOB
#define SD_D0_Pin GPIO_PIN_8
#define SD_D0_GPIO_Port GPIOC
#define SD_D1_Pin GPIO_PIN_9
#define SD_D1_GPIO_Port GPIOC
#define SD_D2_Pin GPIO_PIN_10
#define SD_D2_GPIO_Port GPIOC
#define SD_D3_Pin GPIO_PIN_11
#define SD_D3_GPIO_Port GPIOC
#define SD_CK_Pin GPIO_PIN_12
#define SD_CK_GPIO_Port GPIOC
#define SD_CMD_Pin GPIO_PIN_2
#define SD_CMD_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
