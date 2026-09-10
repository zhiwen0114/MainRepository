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
#define BLE_PWRC_Pin GPIO_PIN_13
#define BLE_PWRC_GPIO_Port GPIOC
#define BLE_STAT_Pin GPIO_PIN_14
#define BLE_STAT_GPIO_Port GPIOC
#define LSM6DSO_INT1_Pin GPIO_PIN_4
#define LSM6DSO_INT1_GPIO_Port GPIOC
#define LSM6DSO_INT1_EXTI_IRQn EXTI4_IRQn
#define LSM6DSO_INT2_Pin GPIO_PIN_5
#define LSM6DSO_INT2_GPIO_Port GPIOC
#define LSM6DSO_INT2_EXTI_IRQn EXTI9_5_IRQn
#define BLE_RX_Pin GPIO_PIN_10
#define BLE_RX_GPIO_Port GPIOB
#define BLE_TX_Pin GPIO_PIN_11
#define BLE_TX_GPIO_Port GPIOB
#define Radar_RX_Pin GPIO_PIN_9
#define Radar_RX_GPIO_Port GPIOA
#define Radar_TX_Pin GPIO_PIN_10
#define Radar_TX_GPIO_Port GPIOA
#define ASPRO_RX_Pin GPIO_PIN_10
#define ASPRO_RX_GPIO_Port GPIOC
#define ASPRO_TX_Pin GPIO_PIN_11
#define ASPRO_TX_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
