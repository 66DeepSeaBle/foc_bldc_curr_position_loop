/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.h
  * @brief   This file contains all the function prototypes for
  *          the adc.c file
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
#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* ---- 电机 A 相电流(OPAMP1/2/3 内部输出) ----
   ADC1 注入 rank1 = CH13 = OPAMP1_VOUT(U)  —— 与母线电压共用 ADC1 规则通道
   ADC2 注入 rank1 = CH16 = OPAMP2_VOUT(V)
   ADC2 注入 rank2 = CH18 = OPAMP3_VOUT(W) */
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;

/* ---- 电机 B 相电流(OPAMP4/5/6 内部输出) ----
   ADC5 注入 rank1 = CH5 = OPAMP4_VOUT(U)
   ADC5 注入 rank2 = CH3 = OPAMP5_VOUT(V)
   ADC4 注入 rank1 = CH17 = OPAMP6_VOUT(W) */
extern ADC_HandleTypeDef hadc4;
extern ADC_HandleTypeDef hadc5;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_ADC1_Init(void);
void MX_ADC2_Init(void);
void MX_ADC4_Init(void);
void MX_ADC5_Init(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */
