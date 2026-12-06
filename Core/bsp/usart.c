/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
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
#include "usart.h"
#include "board_config.h"   /* 串口实例/波特率/引脚/DMA/中断号全部来自这里 */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_tx;

/* USART1 init function
   PB6=USART1_TX / PB7=USART1_RX（AF7），直连 USB 转 TTL 到电脑。
   TX 挂了 DMA：VOFA 波形帧靠 HAL_UART_Transmit_DMA 发送，主循环不用等
   传输完成。SWD 调试用的是 PA13/PA14，不受影响。
   ★ 本函数里的硬件常量全部来自 board_config.h 的 CFG_UART_*, 换串口只改那里。 */
void MX_USART1_UART_Init(void)
{
  CFG_UART_HANDLE.Instance = CFG_UART_INSTANCE;
  CFG_UART_HANDLE.Init.BaudRate = CFG_UART_BAUD;
  CFG_UART_HANDLE.Init.WordLength = UART_WORDLENGTH_8B;
  CFG_UART_HANDLE.Init.StopBits = UART_STOPBITS_1;
  CFG_UART_HANDLE.Init.Parity = UART_PARITY_NONE;
  CFG_UART_HANDLE.Init.Mode = UART_MODE_TX_RX;
  CFG_UART_HANDLE.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  CFG_UART_HANDLE.Init.OverSampling = UART_OVERSAMPLING_16;
  CFG_UART_HANDLE.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  CFG_UART_HANDLE.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  CFG_UART_HANDLE.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&CFG_UART_HANDLE) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&CFG_UART_HANDLE, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&CFG_UART_HANDLE, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&CFG_UART_HANDLE) != HAL_OK)
  {
    Error_Handler();
  }
}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  if(uartHandle->Instance==CFG_UART_INSTANCE)
  {
    /* 串口时钟源: 必须与实际使用的串口对应(换串口时这里自动跟着变) */
#if (CFG_UART_NUM == 1)
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
    PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
#elif (CFG_UART_NUM == 2)
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2;
    PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
#else
#error "board_config.h: 这个串口实例还没在本文件里加时钟源分支"
#endif
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**USART1 GPIO Configuration (引脚/复用号来自 board_config.h)
    PB6     ------> USART1_TX
    PB7     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = CFG_UART_TX_PIN|CFG_UART_RX_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = CFG_UART_AF;
    HAL_GPIO_Init(CFG_UART_GPIO_PORT, &GPIO_InitStruct);

    /* USART1_TX DMA Init */
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    CFG_UART_DMA_HANDLE.Instance = CFG_UART_DMA_INSTANCE;
    CFG_UART_DMA_HANDLE.Init.Request = CFG_UART_DMA_REQUEST;
    CFG_UART_DMA_HANDLE.Init.Direction = DMA_MEMORY_TO_PERIPH;
    CFG_UART_DMA_HANDLE.Init.PeriphInc = DMA_PINC_DISABLE;
    CFG_UART_DMA_HANDLE.Init.MemInc = DMA_MINC_ENABLE;
    CFG_UART_DMA_HANDLE.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    CFG_UART_DMA_HANDLE.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    CFG_UART_DMA_HANDLE.Init.Mode = DMA_NORMAL;
    CFG_UART_DMA_HANDLE.Init.Priority = DMA_PRIORITY_LOW;
    if (HAL_DMA_Init(&CFG_UART_DMA_HANDLE) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle, hdmatx, CFG_UART_DMA_HANDLE);

    HAL_NVIC_SetPriority(CFG_UART_DMA_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CFG_UART_DMA_IRQn);

    /* USART1全局中断：DMA把最后一个字节搬进TDR之后，HAL会转去开
       USART自己的"发送完成"(TC)中断，等移位寄存器真正把最后一位推出去
       才把gState翻回READY——这个中断必须在NVIC里使能，否则gState永远
       卡在BUSY，第一帧发完之后 vofa.c 的 VOFA_Send 就会一直判断"没就绪" */
    HAL_NVIC_SetPriority(CFG_UART_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CFG_UART_IRQn);
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{
  if(uartHandle->Instance==CFG_UART_INSTANCE)
  {
    __HAL_RCC_USART1_CLK_DISABLE();

    HAL_GPIO_DeInit(CFG_UART_GPIO_PORT, CFG_UART_TX_PIN|CFG_UART_RX_PIN);

    HAL_DMA_DeInit(uartHandle->hdmatx);
    HAL_NVIC_DisableIRQ(CFG_UART_DMA_IRQn);
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
