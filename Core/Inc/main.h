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
#include "stm32l4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
typedef enum
{
    AUDIO_EFFECT_NORMAL = 0,
    AUDIO_EFFECT_ROBOT,
    AUDIO_EFFECT_ECHO
} AudioEffect;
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
void audio_set_volume(int32_t percent);
uint32_t audio_get_volume(void);
void audio_update_tilt_volume(float pitch_deg);
void audio_set_effect(AudioEffect effect);
AudioEffect audio_get_effect(void);
void audio_cycle_effect(void);
void audio_update_air_tap(uint32_t distance_mm, uint8_t valid);
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define btn_Pin GPIO_PIN_13
#define btn_GPIO_Port GPIOC
#define btn_EXTI_IRQn EXTI15_10_IRQn
#define WIFI_RST_Pin GPIO_PIN_8
#define WIFI_RST_GPIO_Port GPIOE
#define WIFI_BOOT0_Pin GPIO_PIN_12
#define WIFI_BOOT0_GPIO_Port GPIOB
#define WIFI_WAKEUP_Pin GPIO_PIN_13
#define WIFI_WAKEUP_GPIO_Port GPIOB
#define led_Pin GPIO_PIN_14
#define led_GPIO_Port GPIOB
#define BLE_CS_Pin GPIO_PIN_13
#define BLE_CS_GPIO_Port GPIOD
#define WIFI_CS_Pin GPIO_PIN_0
#define WIFI_CS_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
