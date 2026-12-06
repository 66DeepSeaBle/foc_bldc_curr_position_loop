/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   This file provides code for the configuration
  *          of the TIM instances.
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
#include "tim.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim6;

/* ==========================================================================
 * 中心对齐 PWM 的公共配置(电机 A = TIM1, 电机 B = TIM8)
 * --------------------------------------------------------------------------
 * f = 170MHz / (2 * (Period+1))  ⇒  ARR 8499 → 10000Hz, ARR 4249 → 20kHz
 * ★ 改频必须与 foc_types.h 的 FOC_CTRL_HZ 同步(见那里的说明)。
 * ========================================================================== */
#define TIM_PWM_ARR  8499U        /* 10kHz 双电机同时闭环; 20kHz 时为 4249 */

static void TIM_PWM_CommonInit(TIM_HandleTypeDef *h, TIM_TypeDef *inst)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef      sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  h->Instance = inst;
  h->Init.Prescaler         = 0;
  h->Init.CounterMode       = TIM_COUNTERMODE_CENTERALIGNED1;
  h->Init.Period            = TIM_PWM_ARR;
  h->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  h->Init.RepetitionCounter = 0;
  h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(h) != HAL_OK)
  {
    Error_Handler();
  }

  /* ADC 注入采样的触发源。
     原为 TRGO_UPDATE: 中心对齐下更新事件在谷底和峰顶各发生一次 ——
     峰顶时三个下管全通(低边分流能测到电流), 谷底时上管在通(测不到),
     于是一半采样是废的。改为 OC4REF: 由 CCR4 精确指定采样时刻,
     固定落在峰顶之后, 此时三相下管均导通, 可同时准确采到三相电流。 */
  sMasterConfig.MasterOutputTrigger  = TIM_TRGO_OC4REF;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_OC4REF_RISING_OC6REF_FALLING;
  sMasterConfig.MasterSlaveMode      = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(h, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigOC.OCMode     = TIM_OCMODE_PWM1;
  sConfigOC.Pulse      = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  /* 必须为 LOW: IR2103 的 LIN 是反相输入(LO = NOT(LIN)), 这是它区别于 IR2101 之处。
     用 HIGH 时 CHxN 在 OCREF 为低的 92% 时间里输出高 → LIN 高 → 下管关,
     结果上下管同时关断 92%, 绕组无导通回路。改为 LOW 后 CHxN 反相:
     LIN 低 92% → 下管导通 92%, 死区期间两管均关。
     ⚠ 换栅极驱动芯片时必须复核这一条。 */
  sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_LOW;
  sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(h, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(h, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(h, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }

  /* CH4 不接引脚, 只用来产生 OC4REF 作为 ADC 注入触发。
     PWM1 模式下 OCREF 在 CNT<CCR 时为高, 中心对齐上升计数经过 CCR4 时产生上升沿。
     取 98.85% × ARR 使该上升沿落在峰顶之后不久: 此刻凡占空比低于该值的相,
     上管都已关断、下管导通, 三路分流电阻同时有电流。
     ★ CCR4 必须跟着 ARR 走(原来硬编码 4200 只在 20kHz 下正确,
       改到 25kHz(ARR=3399)后 4200 > ARR 就再也匹配不到 ⇒ ADC 注入彻底停摆)。 */
  sConfigOC.Pulse = (uint32_t)((float)h->Init.Period * 0.9885f);
  if (HAL_TIM_PWM_ConfigChannel(h, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }

  /* 死区 85 拍 = 500ns @170MHz; 与 board_config.h 的 CFG_PWM_DEADTIME_NS 一致。
     BKIN: PC13(电机 A) / PD2(电机 B), 高电平触发, 与 CubeMX 的
     "Activate-Break-Input" 默认一致。若板上故障信号是低有效,
     把 BreakPolarity 改成 TIM_BREAKPOLARITY_LOW 即可。 */
  sBreakDeadTimeConfig.OffStateRunMode  = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel        = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime         = 85;
  sBreakDeadTimeConfig.BreakState       = TIM_BREAK_ENABLE;
  sBreakDeadTimeConfig.BreakPolarity    = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter      = 1;
  sBreakDeadTimeConfig.BreakAFMode      = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State      = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity   = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter     = 0;
  sBreakDeadTimeConfig.Break2AFMode     = TIM_BREAK2_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput  = TIM_AUTOMATICOUTPUT_ENABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(h, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_TIM_MspPostInit(h);
}

/* TIM6 init function
   基本定时器，1kHz周期中断，专门用来定时触发VOFA波形发送(Vofa_SendAvg)。
   170MHz(APB1定时器时钟) / 170 = 1MHz计数，再 /1000 = 1kHz。 */
void MX_TIM6_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 169;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/* 霍尔输入捕获的公共配置(电机 A = TIM2 / 电机 B = TIM5), 见 .ioc 的
   "Input_Capture1/2/3_from_TI1/2/3" + "TIMx_VS_XOR"。
   --------------------------------------------------------------------------
   本工程的霍尔位置是**20kHz 轮询 GPIO 电平**得到的(见 sensor_hall.c),
   这里配置 IC 只是为了:
     ① 让引脚上电就处于 .ioc 指定的复用状态(EXTI 曾经丢边沿, 不可用);
     ② 需要时可以直接读 CCRx 拿到 1µs 精度的边沿时刻做诊断。
   不使能捕获中断, 因此不占中断开销。
   170MHz/170 = 1MHz 计数, ARR=0xFFFF ⇒ 65.5ms 回绕一次。
   XOR: CH1/CH2/CH3 与 TI1 异或(CR2.TI1S), 标准的三相霍尔接法。 */
static void TIM_HallIC_CommonInit(TIM_HandleTypeDef *h, TIM_TypeDef *inst)
{
  TIM_IC_InitTypeDef sConfigIC = {0};

  h->Instance = inst;
  h->Init.Prescaler = 169;
  h->Init.CounterMode = TIM_COUNTERMODE_UP;
  h->Init.Period = 0xFFFF;
  h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(h) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigIC.ICPolarity  = TIM_ICPOLARITY_BOTHEDGE;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter    = 4;   /* 消抖, 与实机抓到的边沿间隔对照后可再调 */
  if (HAL_TIM_IC_ConfigChannel(h, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(h, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(h, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }

  /* CH1/CH2/CH3 接到 TI1 的 XOR 组合(.ioc 里 VP_TIMx_VS_XOR = XOR_enable) */
  inst->CR2 |= TIM_CR2_TI1S;

  if (HAL_TIM_IC_Start(h, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Start(h, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Start(h, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_TIM2_Init(void)
{
  TIM_HallIC_CommonInit(&htim2, TIM2);
}

void MX_TIM5_Init(void)
{
  TIM_HallIC_CommonInit(&htim5, TIM5);
}

/* TIM1 init function —— 电机 A 三相 PWM */
void MX_TIM1_Init(void)
{
  TIM_PWM_CommonInit(&htim1, TIM1);
}

/* TIM8 init function —— 电机 B 三相 PWM */
void MX_TIM8_Init(void)
{
  TIM_PWM_CommonInit(&htim8, TIM8);
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef* tim_pwmHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if(tim_pwmHandle->Instance==TIM1)
  {
    __HAL_RCC_TIM1_CLK_ENABLE();

    /* TIM1_BKIN = PC13 (AF2) */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM1;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  }
  else if(tim_pwmHandle->Instance==TIM8)
  {
    __HAL_RCC_TIM8_CLK_ENABLE();

    /* TIM8_BKIN = PD2 (AF4) */
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF4_TIM8;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
  }
}

void HAL_TIM_MspPostInit(TIM_HandleTypeDef* timHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if(timHandle->Instance==TIM1)
  {
    /* TIM1 输出引脚
    PC0   ------> TIM1_CH1
    PC1   ------> TIM1_CH2
    PC2   ------> TIM1_CH3
    PA11  ------> TIM1_CH1N
    PA12  ------> TIM1_CH2N
    PB9   ------> TIM1_CH3N
    */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM1;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_12;
    GPIO_InitStruct.Alternate = GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Alternate = GPIO_AF12_TIM1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  }
  else if(timHandle->Instance==TIM8)
  {
    /* TIM8 输出引脚
    PC6   ------> TIM8_CH1
    PC7   ------> TIM8_CH2
    PC8   ------> TIM8_CH3
    PC10  ------> TIM8_CH1N
    PC11  ------> TIM8_CH2N
    PB5   ------> TIM8_CH3N
    */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF4_TIM8;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_5;
    GPIO_InitStruct.Alternate = GPIO_AF3_TIM8;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  }
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* tim_baseHandle)
{
  if(tim_baseHandle->Instance==TIM6)
  {
    /* TIM6 clock enable */
    __HAL_RCC_TIM6_CLK_ENABLE();

    /* TIM6 interrupt Init */
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 2, 0);   /* 比 TIM1/DMA/USART 优先级低，不抢控制环 */
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
  }
}

void HAL_TIM_IC_MspInit(TIM_HandleTypeDef* tim_icHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if(tim_icHandle->Instance==TIM2)
  {
    /* 电机 A 霍尔
    PA15  ------> TIM2_CH1 (AF1)
    PB3   ------> TIM2_CH2 (AF1)
    PA9   ------> TIM2_CH3 (AF10)
    ★ 霍尔是开漏输出, 内部上拉必开; 引脚处于 AF 模式时读 IDR 仍然有效,
      所以 sensor_hall.c 继续用 20kHz 轮询 GPIO 电平(EXTI 会丢边沿)。 */
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_3;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Alternate = GPIO_AF10_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
  else if(tim_icHandle->Instance==TIM5)
  {
    /* 电机 B 霍尔
    PA0   ------> TIM5_CH1 (AF2)
    PC12  ------> TIM5_CH2 (AF1)
    PA2   ------> TIM5_CH3 (AF2)
    */
    __HAL_RCC_TIM5_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM5;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_12;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM5;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM5;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
}

void HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef* tim_pwmHandle)
{
  if(tim_pwmHandle->Instance==TIM1)
  {
    __HAL_RCC_TIM1_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_13);
  }
  else if(tim_pwmHandle->Instance==TIM8)
  {
    __HAL_RCC_TIM8_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_2);
  }
}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* tim_baseHandle)
{
  if(tim_baseHandle->Instance==TIM6)
  {
    __HAL_RCC_TIM6_CLK_DISABLE();
    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);
  }
}

void HAL_TIM_IC_MspDeInit(TIM_HandleTypeDef* tim_icHandle)
{
  if(tim_icHandle->Instance==TIM2)
  {
    __HAL_RCC_TIM2_CLK_DISABLE();
  }
  else if(tim_icHandle->Instance==TIM5)
  {
    __HAL_RCC_TIM5_CLK_DISABLE();
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
