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
/* ★ STM32G474RBT3 / BldcClampDouble V2.0 (LQFP64, 双电机)
 *
 *   电机 A(1) 功率级: TIM1  CH1/2/3  = PC0/PC1/PC2
 *                      CH1N/2N/3N  = PA11/PA12/PB9
 *                      BKIN        = PC13
 *   电机 B(2) 功率级: TIM8  CH1/2/3  = PC6/PC7/PC8
 *                      CH1N/2N/3N  = PC10/PC11/PB5
 *                      BKIN        = PD2
 *   电机 A 霍尔: TIM2 CH1/CH2/CH3 = PA15/PB3/PA9
 *   电机 B 霍尔: TIM5 CH1/CH2/CH3 = PA0/PC12/PA2
 *
 * 这些引脚本身的 AF 配置在 tim.c 的 MspInit 里完成(和 CubeMX 生成风格一致);
 * 这里只给出应用层要用的"端口 + 引脚号"。
 */
#define HALL1_U_Pin GPIO_PIN_15
#define HALL1_U_GPIO_Port GPIOA
#define HALL1_V_Pin GPIO_PIN_3
#define HALL1_V_GPIO_Port GPIOB
#define HALL1_W_Pin GPIO_PIN_9
#define HALL1_W_GPIO_Port GPIOA

#define HALL2_U_Pin GPIO_PIN_0
#define HALL2_U_GPIO_Port GPIOA
#define HALL2_V_Pin GPIO_PIN_12
#define HALL2_V_GPIO_Port GPIOC
#define HALL2_W_Pin GPIO_PIN_2
#define HALL2_W_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
