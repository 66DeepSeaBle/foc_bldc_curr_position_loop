/**
  ******************************************************************************
  * @file    board_config.h
  * @brief   【唯一的功能配置文件】—— 换芯片 / 换串口 / 换传感器 / 换引脚 / 调参数
  *          都只改这一个文件, 上层应用(app.c)和纯算法(foc/pid/…)一个字都不用动。
  ******************************************************************************
  *
  *  当前目标板: BldcClampDouble V2.0 —— STM32G474RBT3 (LQFP64), **双电机** FOC
  *
  *  硬件分配(全部来自 BldcClampDouble.ioc):
  *
  *    电机 A(索引 0)                       电机 B(索引 1)
  *    ├ PWM  TIM1  CH1/2/3 = PC0/PC1/PC2   ├ PWM  TIM8  CH1/2/3 = PC6/PC7/PC8
  *    │      CH1N/2N/3N = PA11/PA12/PB9    │      CH1N/2N/3N = PC10/PC11/PB5
  *    │      BKIN = PC13                   │      BKIN = PD2
  *    ├ 霍尔 TIM2 CH1/2/3 = PA15/PB3/PA9   ├ 霍尔 TIM5 CH1/2/3 = PA0/PC12/PA2
  *    ├ 电流 OPAMP1/2/3 (U/V/W)            ├ 电流 OPAMP4/5/6 (U/V/W)
  *    │  → ADC1_IN13 / ADC2_IN16+IN18      │  → ADC5_IN5+IN3 / ADC4_IN17
  *    └ 触发 TIM1_TRGO(=OC4REF)            └ 触发 TIM8_TRGO(=OC4REF)
  *
  *    公共: 母线电压 PB14/ADC1_IN5(规则通道, 两电机共用一路电源)
  *          调试串口 USART1 = PB6/PB7 (AF7), TX 走 DMA1_Channel1
  *          VOFA 波形节拍 TIM6 1kHz
  *
  ******************************************************************************
  */
#ifndef __BOARD_CONFIG_H__
#define __BOARD_CONFIG_H__
#include "main.h"
#include "foc_types.h"   /* 只为拿到 FOC_CTRL_HZ(控制拍频唯一真源) */

/* ==========================================================================
 * 1) 平台选择
 * ========================================================================== */
#define CFG_PLATFORM_STM32G4      180
#define CFG_PLATFORM_GD32         2
#define CFG_PLATFORM              CFG_PLATFORM_STM32G4

/* ==========================================================================
 * 2) 电机数量
 *    0 = 电机 A(TIM1/ADC1+2/OPAMP1..3/TIM2 霍尔)
 *    1 = 电机 B(TIM8/ADC5+4/OPAMP4..6/TIM5 霍尔)
 * ========================================================================== */
#define CFG_MOTOR_NUM             2

/* ==========================================================================
 * 3) 位置传感器选择
 *    CFG_SENSOR_HALL    : 数字霍尔(3 路, 当前使用的)
 *    CFG_SENSOR_ENCODER : 磁编码器(SPI/I2C/ABZ, 见 sensor_encoder.c 的骨架)
 * ========================================================================== */
#define CFG_SENSOR_HALL           1
#define CFG_SENSOR_ENCODER        2
#define CFG_SENSOR_TYPE           CFG_SENSOR_HALL

/* ==========================================================================
 * 4) 串口(调试/波形输出)
 *    当前: USART1 = PB6(TX)/PB7(RX), AF7, TX 走 DMA1_Channel1
 *    ⚠ 换串口只改这一段; usart.c 里的 MX_USARTx_UART_Init 会照着它配。
 * ========================================================================== */
#define CFG_UART_CONSOLE          1        /* 1 = 串口打印(VOFA/日志) 使能 */
#define CFG_UART_NUM              1        /* 实例编号: 1=USART1, 2=USART2(只用于预编译分支) */
#define CFG_UART_INSTANCE         USART1
#define CFG_UART_HANDLE           huart1
#define CFG_UART_BAUD             921600U  /* VOFA 波形: 1kHz×20B=160kbps, 9600 根本发不出来 */
#define CFG_UART_AF               GPIO_AF7_USART1
#define CFG_UART_GPIO_PORT        GPIOB
#define CFG_UART_TX_PIN           GPIO_PIN_6
#define CFG_UART_RX_PIN           GPIO_PIN_7
#define CFG_UART_DMA_HANDLE       hdma_usart1_tx
#define CFG_UART_DMA_INSTANCE     DMA1_Channel1
#define CFG_UART_DMA_REQUEST      DMA_REQUEST_USART1_TX
#define CFG_UART_IRQn             USART1_IRQn
#define CFG_UART_DMA_IRQn         DMA1_Channel1_IRQn

/* ==========================================================================
 * 5) 功率级 / PWM
 * ========================================================================== */
#define CFG_PWM_A_TIM_HANDLE      htim1
#define CFG_PWM_A_TIM             TIM1
#define CFG_PWM_B_TIM_HANDLE      htim8
#define CFG_PWM_B_TIM             TIM8
/* ★ PWM / 控制频率统一由 foc_types.h 的 FOC_CTRL_HZ 决定
   (改频只改那一处; tim.c 的 TIM_PWM_ARR 也需同步改) */
#define CFG_PWM_FREQ_HZ           ((float)FOC_CTRL_HZ)  /* 中心对齐 PWM 频率 */
#define CFG_CTRL_FREQ_HZ          ((float)FOC_CTRL_HZ)  /* FOC 控制环频率(= ADC 注入中断频率) */
#define CFG_PWM_DEADTIME_NS       500       /* 死区, 与 tim.c 里 DeadTime=85 一致 */
#define CFG_PWM_MAX_DUTY          0.95f     /* 单相占空比上限(留开关裕量) */

/* ==========================================================================
 * 6) ADC / 采样
 *
 *    相电流前端按 BldcClampV_2.0 原理图(PGA 增益 8, 输出走片内到 ADC):
 *      电机 A: U1 = OPAMP1 → ADC1_IN13
 *              V1 = OPAMP2 → ADC2_IN16
 *              W1 = OPAMP4 → ADC5_IN5     (不采样, 由 U/V 推出)
 *      电机 B: U2 = OPAMP3 → ADC2_IN18 / ADC3_IN13   (不采样, 由 V/W 推出)
 *              V2 = OPAMP6 → ADC4_IN17
 *              W2 = OPAMP5 → ADC5_IN3
 *
 *    ★ 为什么两台电机测的不是同一组相?
 *      ADC 的注入触发源一个 ADC 只能选一个: TIM1 属电机 A, TIM8 属电机 B。
 *      OPAMP3(U2) 只挂在 ADC2/ADC3 上, 而 ADC2 被 TIM1 占用;
 *      OPAMP4(W1) 只挂在 ADC5 上, 而 ADC5 分给了电机 B。
 *      所以 A 测 U/V、B 测 V/W —— 两台电机各缺一相, 都用基尔霍夫推出,
 *      与原来"W 相推出"的做法完全等价(见 CFG_MEAS_PHASES_x)。
 *
 *    注入序列的 rank 数决定"谁先转换完":
 *      ADC1(1 rank) 先于 ADC2(2 rank)  ⇒ 电机 A 的环在 ADC2 中断里跑
 *      ADC4(1 rank) 先于 ADC5(2 rank)  ⇒ 电机 B 的环在 ADC5 中断里跑
 *      第 2 个 rank 只是**时序占位**(采样另一台电机不用的那一相, 数值丢弃),
 *      用来保证跑控制环时, 另一片 ADC 的结果一定已经就绪, 不会读到上一拍的值。
 * ========================================================================== */
#define CFG_ADC_A_HANDLE_U        hadc1     /* rank1 = CH13 = OPAMP1 = U1 */
#define CFG_ADC_A_HANDLE_V        hadc2     /* rank1 = CH16 = OPAMP2 = V1, rank2 = 占位 */
#define CFG_ADC_B_HANDLE_V        hadc4     /* rank1 = CH17 = OPAMP6 = V2 */
#define CFG_ADC_B_HANDLE_W        hadc5     /* rank1 = 占位,        rank2 = CH3 = OPAMP5 = W2 */
#define CFG_ADC_VBUS_INSTANCE     ADC1      /* 母线电压: ADC1 规则通道 IN5(PB14) */

/* 每台电机**实测**哪两相(位掩码: bit0=U, bit1=V, bit2=W), 缺的那相由另两相推出 */
#define CFG_MEAS_PHASES_A         0x03u     /* U + V 实测 ⇒ W = -(U+V) */
#define CFG_MEAS_PHASES_B         0x06u     /* V + W 实测 ⇒ U = -(V+W) */

/* ==========================================================================
 * 7) 定时器任务
 * ========================================================================== */
#define CFG_WAVE_TIM_HANDLE       htim6
#define CFG_WAVE_RATE_HZ          1000U     /* VOFA 波形帧率(1kHz) */
#define CFG_HALL_A_IC_TIM_HANDLE  htim2     /* 电机 A 霍尔(输入捕获, 诊断旁路) */
#define CFG_HALL_B_IC_TIM_HANDLE  htim5     /* 电机 B 霍尔(输入捕获, 诊断旁路) */

/* ==========================================================================
 * 8) 霍尔引脚
 * ========================================================================== */
#define CFG_HALL_A_U_PORT         HALL1_U_GPIO_Port
#define CFG_HALL_A_U_PIN          HALL1_U_Pin
#define CFG_HALL_A_V_PORT         HALL1_V_GPIO_Port
#define CFG_HALL_A_V_PIN          HALL1_V_Pin
#define CFG_HALL_A_W_PORT         HALL1_W_GPIO_Port
#define CFG_HALL_A_W_PIN          HALL1_W_Pin

#define CFG_HALL_B_U_PORT         HALL2_U_GPIO_Port
#define CFG_HALL_B_U_PIN          HALL2_U_Pin
#define CFG_HALL_B_V_PORT         HALL2_V_GPIO_Port
#define CFG_HALL_B_V_PIN          HALL2_V_Pin
#define CFG_HALL_B_W_PORT         HALL2_W_GPIO_Port
#define CFG_HALL_B_W_PIN          HALL2_W_Pin

/* ==========================================================================
 * 9) 电机 / 硬件标定参数(实测值, 换电机才需要改)
 *    两个电机按同一型号配置; 若两台电机/采样链路不同, 在 app.c 的
 *    App_ConfigDefaults() 里按电机索引分别覆盖即可。
 * ========================================================================== */
#define CFG_MOTOR_POLE_PAIRS      4         /* 4 对极(42BLH90) */
#define CFG_MOTOR_RS_OHM          0.52f     /* 相电阻 */
#define CFG_SHUNT_R_OHM           0.01f     /* 采样电阻 */
#define CFG_OPAMP_GAIN            8.0f      /* 运放(内部 PGA)增益 */
#define CFG_ADC_VREF              3.3f
#define CFG_ADC_RESOLUTION        4096
#define CFG_CURRENT_SIGN          (-1.0f)   /* 电流采样极性 */
#define CFG_VBUS_DIVIDER          16.5f     /* 母线分压比(万用表实测 24V 标定) */
#define CFG_HALL_DIR_REV          1         /* 霍尔相序方向(实测唯一稳定组合) */
#define CFG_OVER_CURRENT_A        6.0f

/* ==========================================================================
 * 10) 控制默认参数
 * ========================================================================== */
#define CFG_ALIGN_CURRENT_A       2.0f
#define CFG_STARTUP_CURRENT_A     2.5f
#define CFG_STARTUP_HZ            6.0f
#define CFG_IQ_RAMP_A_S           2.0f      /* q 轴电流指令斜坡 */
/* 位置/速度环的调参量属于“纯算法参数”, 统一放在 foc_control.c 顶部的 POS_* 宏里
   (包括数字键默认时长 FOC_POS_DEFAULT_TM_S), 本文件只管“硬件/端口”。 */

/* ==========================================================================
 * 11) 自检快捷键用的测试参数
 * ========================================================================== */
#define CFG_OL_TEST_HZ            15.0f     /* 开环 V/f 测试电频率 */
#define CFG_OL_TEST_AMP_A         1.0f      /* 开环 V/f 合成电流 */
#define CFG_OL_TEST_MS            10000U    /* 自动停止时间 */

/* ==========================================================================
 * 12) 日志
 * ========================================================================== */
#define CFG_LOG_IDLE_MS           500U      /* 静止时 [MAIN] 周期 */
#define CFG_LOG_MOVING_MS         100U      /* 运动时 [MAIN] 周期 */
#define CFG_LOG_VERBOSE_MS        25U       /* 详细模式周期 */
#define CFG_LOG_ADC_MS            5000U     /* [ADCR] 周期 */

#endif /* __BOARD_CONFIG_H__ */
