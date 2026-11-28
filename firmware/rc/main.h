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
#include "stm32f1xx_hal.h"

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
#define LH_Pin GPIO_PIN_0
#define LH_GPIO_Port GPIOA
#define LV_Pin GPIO_PIN_1
#define LV_GPIO_Port GPIOA
#define RH_Pin GPIO_PIN_2
#define RH_GPIO_Port GPIOA
#define RV_Pin GPIO_PIN_3
#define RV_GPIO_Port GPIOA
#define K11_Pin GPIO_PIN_4
#define K11_GPIO_Port GPIOA
#define K12_Pin GPIO_PIN_5
#define K12_GPIO_Port GPIOA
#define K1_Pin GPIO_PIN_6
#define K1_GPIO_Port GPIOA
#define K2_Pin GPIO_PIN_7
#define K2_GPIO_Port GPIOA
#define K3_Pin GPIO_PIN_0
#define K3_GPIO_Port GPIOB
#define K4_Pin GPIO_PIN_1
#define K4_GPIO_Port GPIOB
#define K5_Pin GPIO_PIN_2
#define K5_GPIO_Port GPIOB
#define K6_Pin GPIO_PIN_10
#define K6_GPIO_Port GPIOB
#define NRF_CE_Pin GPIO_PIN_11
#define NRF_CE_GPIO_Port GPIOB
#define NRF_CSN_Pin GPIO_PIN_12
#define NRF_CSN_GPIO_Port GPIOB
#define NRF_SCK_Pin GPIO_PIN_13
#define NRF_SCK_GPIO_Port GPIOB
#define NRF_MISO_Pin GPIO_PIN_14
#define NRF_MISO_GPIO_Port GPIOB
#define NRF_MOSI_Pin GPIO_PIN_15
#define NRF_MOSI_GPIO_Port GPIOB
#define K7_Pin GPIO_PIN_11
#define K7_GPIO_Port GPIOA
#define K8_Pin GPIO_PIN_12
#define K8_GPIO_Port GPIOA
#define K9_Pin GPIO_PIN_5
#define K9_GPIO_Port GPIOB
#define K10_Pin GPIO_PIN_6
#define K10_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
