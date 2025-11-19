/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32g4xx_hal.h"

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
#define BQ_PWR_EN_Pin GPIO_PIN_0
#define BQ_PWR_EN_GPIO_Port GPIOA
#define BQ_WAKE_Pin GPIO_PIN_1
#define BQ_WAKE_GPIO_Port GPIOA
#define BQ_FAULT_N_Pin GPIO_PIN_4
#define BQ_FAULT_N_GPIO_Port GPIOA
#define LED_G_Pin GPIO_PIN_0
#define LED_G_GPIO_Port GPIOB
#define LED_Y_Pin GPIO_PIN_1
#define LED_Y_GPIO_Port GPIOB
#define LED_R_Pin GPIO_PIN_2
#define LED_R_GPIO_Port GPIOB
#define OUT3_Pin GPIO_PIN_11
#define OUT3_GPIO_Port GPIOB
#define OUT2_Pin GPIO_PIN_12
#define OUT2_GPIO_Port GPIOB
#define OUT1_Pin GPIO_PIN_13
#define OUT1_GPIO_Port GPIOB
#define IN4_Pin GPIO_PIN_14
#define IN4_GPIO_Port GPIOB
#define IN3_Pin GPIO_PIN_15
#define IN3_GPIO_Port GPIOB
#define IN2_Pin GPIO_PIN_8
#define IN2_GPIO_Port GPIOA
#define IN1_Pin GPIO_PIN_9
#define IN1_GPIO_Port GPIOA
#define CAN_SLEEP_Pin GPIO_PIN_10
#define CAN_SLEEP_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
