/**
  ******************************************************************************
  * @file    bsp.h
  * @brief   板级支持包(BSP)接口 —— **全工程唯一允许直接碰 HAL / 寄存器的一层**。
  ******************************************************************************
  *
  *  上层(app.c / sensor_*.c / 算法)只调这些函数, 不认识 stm32g4xx_hal.h,
  *  也不认识 TIM1->CCR / ADC1->DR 这种寄存器名。
  *
  *  ★ 双电机: 所有和"某一个电机"相关的接口都多一个 mot 参数:
  *      BSP_MOTOR_A(0) = TIM1 / ADC1+ADC2 / OPAMP1..3 / 霍尔 TIM2
  *      BSP_MOTOR_B(1) = TIM8 / ADC5+ADC4 / OPAMP4..6 / 霍尔 TIM5
  *    公共资源(母线电压 / 串口 / 1kHz 节拍 / 日志)不带参数。
  *
  ****************************************************************************** */
#ifndef __BSP_H__
#define __BSP_H__

/* ★ 2026-12-06 (P0): 只 include motor_config.h(纯参数, 无 HAL)。
   本头文件以前 include board_config.h, 于是"只想要 BSP 接口"的文件也会被拖进
   stm32g4xx_hal.h。board_config.h(引脚/外设句柄)现在只由 bsp_stm32g4.c 自己用。 */
#include "motor_config.h"
#include <stdint.h>

#define BSP_MOTOR_A   0U
#define BSP_MOTOR_B   1U
#define BSP_MOTOR_NUM CFG_MOTOR_NUM

/* ==========================================================================
 * 初始化
 * ========================================================================== */

/* 时钟 + GPIO + ADC + TIM + OPAMP + UART + 调试输出通道的初始化。
   只做"配置", 不启动 PWM/ADC 采样。 */
void     BSP_Init(void);

/* ==========================================================================
 * 功率级(PWM)
 * ========================================================================== */
void     BSP_PWM_Start(uint8_t mot);                            /* 启动互补 PWM 输出 */
void     BSP_PWM_SetDuty3(uint8_t mot, float du, float dv, float dw); /* 0..1, 内部钳位 */
void     BSP_PWM_Off(uint8_t mot);                              /* 关断三相输出 */

/* ==========================================================================
 * 采样
 * ========================================================================== */
void     BSP_ADC_StartCurrentSampling(uint8_t mot);             /* 启动注入通道中断采样(20kHz) */
void     BSP_Analog_Start(uint8_t mot);                         /* 启动该电机的三相电流运放前端 */
void     BSP_ADC_GetCurrentRaw(uint8_t mot, uint16_t *u, uint16_t *v, uint16_t *w);
float    BSP_ADC_ReadVbusVolts(void);                           /* 母线电压(V), <0 = 超时/失败 */
uint16_t BSP_ADC_GetVbusRaw(void);                              /* 母线 ADC 原始码 */

/* ==========================================================================
 * 数字霍尔引脚
 * ========================================================================== */
/* 读该电机三路霍尔电平并合成扇区: 返回 1..6(正常), 0/7 = 非法(接线/未上电)。
   u/v/w 可为 NULL。 */
uint8_t  BSP_Hall_ReadSector(uint8_t mot, uint8_t *u, uint8_t *v, uint8_t *w);

/* ==========================================================================
 * 时间
 * ========================================================================== */
uint32_t BSP_Time_Ms(void);
void     BSP_Time_DelayMs(uint32_t ms);

/* 自由运行的 CPU 周期计数(每 HCLK 周期 +1, 32 位回绕)。
   用途: 控制层做"这段代码花了多少拍"的分段计时。
   ★ 为什么不直接读 DWT->CYCCNT: 那是 Cortex-M3/M4/M7 的私有外设, 换到
     M0/M23 就没有; 由 bsp 提供这层抽象后, 换芯片只改这里。 */
uint32_t BSP_Cycle_Now(void);

/* ==========================================================================
 * 串口(异步发送, 用于 VOFA 波形/调试)
 * ========================================================================== */
uint8_t  BSP_UART_IsTxReady(void);                              /* 1 = 可以发新帧 */
uint8_t  BSP_UART_TxAsync(const uint8_t *buf, uint16_t len);    /* 1 = 已交给 DMA */

/* ==========================================================================
 * 定时任务
 * ========================================================================== */
uint8_t  BSP_WaveTimer_Start(void);   /* 启动波形节拍定时器(TIM6, 1kHz) */

/* ==========================================================================
 * 中断负载率测量(DWT 周期计数器 = CPU 周期)
 * --------------------------------------------------------------------------
 * 用法:
 *   1) BSP_Init() 里已自动调 BSP_Prof_Init();
 *   2) 在每个要测的中断里把"被测代码"夹在两次 DWT->CYCCNT 读数之间,
 *      把差值交给 BSP_Prof_RecordIsr() / BSP_Prof_RecordWave();
 *   3) 主循环里定期 BSP_Prof_Take() 取一次(读并清零, 开新窗口)。
 * 所有周期数都是 HCLK 周期(170MHz ⇒ 1us = 170 周期)。
 * ★ 双电机: 两个电机的控制中断都记进同一个窗口, 所以 [PROF] 的 load
 *   是两台电机的总和。
 * ========================================================================== */
typedef struct {
    uint32_t isr_cycles;   /* 本窗口 20kHz 控制环中断里的总周期数 */
    uint32_t isr_max;      /* 单次最长周期数 */
    uint32_t isr_count;    /* 本窗口进入次数 */
    uint32_t wav_cycles;   /* 本窗口 1kHz VOFA 组帧中断的总周期数 */
    uint32_t wav_max;
    uint32_t wav_count;
    uint32_t win_cycles;   /* 本窗口实际长度(周期数), 用来算百分比 */
} BSP_Prof_t;

void     BSP_Prof_Init(void);
void     BSP_Prof_RecordIsr(uint32_t cyc);    /* 在控制中断里调用 */
void     BSP_Prof_RecordWave(uint32_t cyc);   /* 在 TIM6 中断里调用 */
void     BSP_Prof_Take(BSP_Prof_t *out);      /* 主循环调用: 读并清零, 开新窗口 */

/* ==========================================================================
 * 中断钩子注册
 * --------------------------------------------------------------------------
 * ★ 2026-12-06 架构: bsp 以前直接 #include "app.h" 调 App_OnCurrentSample /
 *   App_OnWaveTick, 形成 bsp → app 的**反向依赖**(依赖环 bsp→app→bsp)。
 *   现在改成"由 app 主动注册回调": bsp 只认识这两个函数指针类型, 不认识 app。
 *   必须在内核中断使能之前(BSP_Init 之后、启动采样之前)注册好。
 * ========================================================================== */
typedef void (*BSP_SampleHook_t)(uint8_t mot); /* 20kHz: 该电机三相电流到齐 */
typedef void (*BSP_TickHook_t)(void);          /* 1kHz : 波形/节拍任务 */

void     BSP_SetSampleHook(BSP_SampleHook_t fn);
void     BSP_SetWaveHook(BSP_TickHook_t fn);

/* ==========================================================================
 * 延迟日志队列(配合 log.h 的 LOG_Printf)
 * --------------------------------------------------------------------------
 * 中断里打的日志先进这个队列, 由主循环 BSP_Log_DeferFlush() 写出。
 * 原因: printf→RTT 一行 20~120us, 放在 20kHz 控制中断里会直接掉拍
 *       (实测 max=116us, 周期只有 50us)。
 * ========================================================================== */
void     BSP_Log_DeferFlush(void);   /* 主循环里每圈调一次 */

/* ★ cal29: RTT 上行缓冲“丢整行”计数(累计, 只增)。
   0 = RTT 缓冲从不丢数据 ⇒ 无需再加 BUFFER_SIZE_UP。
   非 0 = 主机侧读得太慢(或 RTT Viewer 暂停/断连), 再加容量才有意义。 */
uint32_t BSP_Log_GetRttDrop(void);
uint32_t BSP_Log_GetRttBad(void);    /* ★ 2026-10-25: 被判为乱码而丢弃的行数 */

#endif /* __BSP_H__ */
