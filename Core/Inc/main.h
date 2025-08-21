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
#include "stm32f4xx_hal.h"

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
#define STBY_Pin GPIO_PIN_13
#define STBY_GPIO_Port GPIOC
#define X1_Pin GPIO_PIN_0
#define X1_GPIO_Port GPIOA
#define AIN1_Pin GPIO_PIN_1
#define AIN1_GPIO_Port GPIOA
#define AIN2_Pin GPIO_PIN_2
#define AIN2_GPIO_Port GPIOA
#define X2_Pin GPIO_PIN_3
#define X2_GPIO_Port GPIOA
#define X3_Pin GPIO_PIN_4
#define X3_GPIO_Port GPIOA
#define X4_Pin GPIO_PIN_5
#define X4_GPIO_Port GPIOA
#define X5_Pin GPIO_PIN_6
#define X5_GPIO_Port GPIOA
#define X6_Pin GPIO_PIN_7
#define X6_GPIO_Port GPIOA
#define BIN1_Pin GPIO_PIN_4
#define BIN1_GPIO_Port GPIOC
#define BIN2_Pin GPIO_PIN_5
#define BIN2_GPIO_Port GPIOC
#define X7_Pin GPIO_PIN_0
#define X7_GPIO_Port GPIOB
#define X8_Pin GPIO_PIN_1
#define X8_GPIO_Port GPIOB
#define LED_Pin GPIO_PIN_11
#define LED_GPIO_Port GPIOB
#define E2A_Pin GPIO_PIN_12
#define E2A_GPIO_Port GPIOD
#define E2B_Pin GPIO_PIN_13
#define E2B_GPIO_Port GPIOD
#define PWMA_Pin GPIO_PIN_8
#define PWMA_GPIO_Port GPIOA
#define HC_06_TXD_Pin GPIO_PIN_9
#define HC_06_TXD_GPIO_Port GPIOA
#define HC_06_RXD_Pin GPIO_PIN_10
#define HC_06_RXD_GPIO_Port GPIOA
#define PWMB_Pin GPIO_PIN_15
#define PWMB_GPIO_Port GPIOA
#define JY61P_TXD_Pin GPIO_PIN_5
#define JY61P_TXD_GPIO_Port GPIOD
#define JY61P_RXD_Pin GPIO_PIN_6
#define JY61P_RXD_GPIO_Port GPIOD
#define E1A_Pin GPIO_PIN_4
#define E1A_GPIO_Port GPIOB
#define E1B_Pin GPIO_PIN_5
#define E1B_GPIO_Port GPIOB
#define OLED_SCL_Pin GPIO_PIN_6
#define OLED_SCL_GPIO_Port GPIOB
#define OLED_SDA_Pin GPIO_PIN_7
#define OLED_SDA_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
#define M_PI 3.14159265358979323846

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
