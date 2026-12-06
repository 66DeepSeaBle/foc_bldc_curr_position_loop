/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    opamp.c
  * @brief   This file provides code for the configuration
  *          of the OPAMP instances.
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
#include "opamp.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

OPAMP_HandleTypeDef hopamp1;
OPAMP_HandleTypeDef hopamp2;
OPAMP_HandleTypeDef hopamp3;
OPAMP_HandleTypeDef hopamp4;
OPAMP_HandleTypeDef hopamp5;
OPAMP_HandleTypeDef hopamp6;

/* ==========================================================================
 * 6 路相电流前端 —— 全部是片内 PGA(增益 8), 输出不占引脚(OPAINTOEN=1),
 * 内部直连 ADC(RM0440 Table 71 "Interconnect 21"):
 *   OPAMP1→ADC1_IN13   OPAMP2→ADC2_IN16   OPAMP3→ADC2_IN18(或 ADC3_IN13)
 *   OPAMP4→ADC5_IN5    OPAMP5→ADC5_IN3    OPAMP6→ADC4_IN17
 *
 * ★ 相与运放的对应关系(BldcClampV_2.0 原理图, 别再靠猜):
 *   电机 1: U1 = OPAMP1   V1 = OPAMP2   W1 = OPAMP4
 *   电机 2: U2 = OPAMP3   V2 = OPAMP6   W2 = OPAMP5
 *   (M2 不是顺序的 4/5/6 —— 早期按顺序假设导致 M2 电流反馈指错相, 详见
 *    board_config.h 第 6 节)
 *
 * 同相输入按 BldcClampDouble.ioc 的引脚:
 *   OPAMP1 = PA7(VINP2)   OPAMP2 = PB0(VINP2)   OPAMP3 = PB13(VINP1)
 *   OPAMP4 = PB11(VINP2)  OPAMP5 = PC3(VINP2)   OPAMP6 = PB12(VINP0)
 *
 * PgaConnect 必须为 NO(旧板实测结论): 选 IO0 会把内部增益网络的下端
 * 引到 VINM0 引脚, 与板上外挂的反馈电阻互相干扰, 实际增益远超设定值
 * 导致输出饱和。选 NO 后增益网络全走内部, VINM0 引脚与运放断开。
 * ========================================================================== */
static void OPAMP_InitOne(OPAMP_HandleTypeDef *h, OPAMP_TypeDef *inst,
                          uint32_t vinp)
{
  h->Instance = inst;
  h->Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  h->Init.Mode = OPAMP_PGA_MODE;
  h->Init.NonInvertingInput = vinp;
  h->Init.InternalOutput = ENABLE;      /* 输出内部送 ADC, VOUT 引脚让给其它功能 */
  h->Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  h->Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_NO;
  h->Init.PgaGain = OPAMP_PGA_GAIN_8_OR_MINUS_7;
  h->Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(h) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_OPAMP1_Init(void)
{
  OPAMP_InitOne(&hopamp1, OPAMP1, OPAMP_NONINVERTINGINPUT_IO2);   /* PA7  */
}

void MX_OPAMP2_Init(void)
{
  OPAMP_InitOne(&hopamp2, OPAMP2, OPAMP_NONINVERTINGINPUT_IO2);   /* PB0  */
}

void MX_OPAMP3_Init(void)
{
  OPAMP_InitOne(&hopamp3, OPAMP3, OPAMP_NONINVERTINGINPUT_IO1);   /* PB13 */
}

void MX_OPAMP4_Init(void)
{
  OPAMP_InitOne(&hopamp4, OPAMP4, OPAMP_NONINVERTINGINPUT_IO2);   /* PB11 */
}

void MX_OPAMP5_Init(void)
{
  OPAMP_InitOne(&hopamp5, OPAMP5, OPAMP_NONINVERTINGINPUT_IO2);   /* PC3  */
}

void MX_OPAMP6_Init(void)
{
  OPAMP_InitOne(&hopamp6, OPAMP6, OPAMP_NONINVERTINGINPUT_IO0);   /* PB12 */
}

void HAL_OPAMP_MspInit(OPAMP_HandleTypeDef* opampHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if(opampHandle->Instance==OPAMP1)
  {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* PA7 ------> OPAMP1_VINP, PA3 ------> OPAMP1_VINM0 */
    GPIO_InitStruct.Pin = GPIO_PIN_7|GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
  else if(opampHandle->Instance==OPAMP2)
  {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* PB0 ------> OPAMP2_VINP, PA5 ------> OPAMP2_VINM0 */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_5;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
  else if(opampHandle->Instance==OPAMP3)
  {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* PB13 ------> OPAMP3_VINP, PB2 ------> OPAMP3_VINM0 */
    GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  }
  else if(opampHandle->Instance==OPAMP4)
  {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* PB11 ------> OPAMP4_VINP, PB10 ------> OPAMP4_VINM0 */
    GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  }
  else if(opampHandle->Instance==OPAMP5)
  {
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* PC3 ------> OPAMP5_VINP, PB15 ------> OPAMP5_VINM0 */
    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  }
  else if(opampHandle->Instance==OPAMP6)
  {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* PB12 ------> OPAMP6_VINP, PA1 ------> OPAMP6_VINM0 */
    GPIO_InitStruct.Pin = GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
}

void HAL_OPAMP_MspDeInit(OPAMP_HandleTypeDef* opampHandle)
{
  if(opampHandle->Instance==OPAMP1)
  {
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_7|GPIO_PIN_3);
  }
  else if(opampHandle->Instance==OPAMP2)
  {
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_0);
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_5);
  }
  else if(opampHandle->Instance==OPAMP3)
  {
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_13|GPIO_PIN_2);
  }
  else if(opampHandle->Instance==OPAMP4)
  {
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_11|GPIO_PIN_10);
  }
  else if(opampHandle->Instance==OPAMP5)
  {
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_3);
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_15);
  }
  else if(opampHandle->Instance==OPAMP6)
  {
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_12);
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_1);
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
