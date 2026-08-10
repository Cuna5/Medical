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
#define W25Q32_IO2_Pin GPIO_PIN_2
#define W25Q32_IO2_GPIO_Port GPIOE
#define CUN_DIR_Pin GPIO_PIN_11
#define CUN_DIR_GPIO_Port GPIOI
#define GUAN_SDA_Pin GPIO_PIN_0
#define GUAN_SDA_GPIO_Port GPIOF
#define GUAN_SCL_Pin GPIO_PIN_1
#define GUAN_SCL_GPIO_Port GPIOF
#define W25Q32_IO3_Pin GPIO_PIN_6
#define W25Q32_IO3_GPIO_Port GPIOF
#define W25Q32_IO0_Pin GPIO_PIN_8
#define W25Q32_IO0_GPIO_Port GPIOF
#define W25Q32_IO1_Pin GPIO_PIN_9
#define W25Q32_IO1_GPIO_Port GPIOF
#define W25Q32_CLK_Pin GPIO_PIN_10
#define W25Q32_CLK_GPIO_Port GPIOF
#define IMU_SCK_Pin GPIO_PIN_5
#define IMU_SCK_GPIO_Port GPIOA
#define MCU_MISO_Pin GPIO_PIN_6
#define MCU_MISO_GPIO_Port GPIOA
#define MCU_MOSI_Pin GPIO_PIN_7
#define MCU_MOSI_GPIO_Port GPIOA
#define IMU_CS_Pin GPIO_PIN_4
#define IMU_CS_GPIO_Port GPIOC
#define IMU_INT_Pin GPIO_PIN_5
#define IMU_INT_GPIO_Port GPIOC
#define IMU_INT_EXTI_IRQn EXTI9_5_IRQn
#define W25Q32_NCS_Pin GPIO_PIN_10
#define W25Q32_NCS_GPIO_Port GPIOB
#define CHI_SCL_Pin GPIO_PIN_7
#define CHI_SCL_GPIO_Port GPIOH
#define CHI_SDA_Pin GPIO_PIN_8
#define CHI_SDA_GPIO_Port GPIOH
#define GUAN_STEP_Pin GPIO_PIN_10
#define GUAN_STEP_GPIO_Port GPIOH
#define CHI_STEP_Pin GPIO_PIN_12
#define CHI_STEP_GPIO_Port GPIOD
#define CUN_ENA_Pin GPIO_PIN_3
#define CUN_ENA_GPIO_Port GPIOG
#define GUAN_DIR_Pin GPIO_PIN_6
#define GUAN_DIR_GPIO_Port GPIOG
#define CHI_ENA_Pin GPIO_PIN_7
#define CHI_ENA_GPIO_Port GPIOG
#define GUAN_ENA_Pin GPIO_PIN_6
#define GUAN_ENA_GPIO_Port GPIOC
#define CHI_DIR_Pin GPIO_PIN_8
#define CHI_DIR_GPIO_Port GPIOC
#define CUN_SCL_Pin GPIO_PIN_6
#define CUN_SCL_GPIO_Port GPIOB
#define CUN_SDA_Pin GPIO_PIN_7
#define CUN_SDA_GPIO_Port GPIOB
#define CUN_STEP_Pin GPIO_PIN_5
#define CUN_STEP_GPIO_Port GPIOI

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
