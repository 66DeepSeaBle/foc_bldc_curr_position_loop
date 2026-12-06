/**
  ******************************************************************************
  * @file    bsp_stm32g4.c
  * @brief   STM32G4 平台的 BSP 实现: 时钟、PWM、ADC、霍尔引脚、串口、调试输出。
  ******************************************************************************
  *
  *  这里是"换芯片时唯一要重写"的文件。上面几层(app.c / sensor_*.c / 算法)
  *  只通过 bsp.h 访问硬件, 所以端口到 GD32 时不需要碰它们。
  *
  *  代码来源: 原先散在 main.c 里的 MotorSetDuty3 / MotorAllOff / Vbus_ReadVolts
  *  / 霍尔引脚读取 / HAL 回调, 原样搬到这里(行为完全不变), 只是把裸寄存器访问
  *  集中到这一处。
  *
  ******************************************************************************
  */
#include "bsp.h"
#include "board_config.h"  /* 引脚 / 外设句柄 / DMA / 定时器 —— 只有本文件需要 */
#include "main.h"
#include "adc.h"
#include "opamp.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "log.h"
#include "SEGGER_RTT.h"
#include <stdio.h>
#include <stdarg.h>       /* ★ LOG_Printf 用 va_list/vsnprintf */

/* 上游 CubeMX 生成的外设句柄(定义在 adc.c / tim.c / usart.c / opamp.c 里) */
extern ADC_HandleTypeDef  hadc1;
extern ADC_HandleTypeDef  hadc2;
extern ADC_HandleTypeDef  hadc4;
extern ADC_HandleTypeDef  hadc5;
extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim8;
extern TIM_HandleTypeDef  htim6;
extern TIM_HandleTypeDef  htim2;
extern TIM_HandleTypeDef  htim5;
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef  hdma_usart1_tx;
extern OPAMP_HandleTypeDef hopamp1;
extern OPAMP_HandleTypeDef hopamp2;
extern OPAMP_HandleTypeDef hopamp3;
extern OPAMP_HandleTypeDef hopamp4;
extern OPAMP_HandleTypeDef hopamp5;
extern OPAMP_HandleTypeDef hopamp6;

/* CubeMX 生成的初始化函数 */
void SystemClock_Config(void);
void MX_GPIO_Init(void);
void MX_ADC1_Init(void);
void MX_ADC2_Init(void);
void MX_ADC4_Init(void);
void MX_ADC5_Init(void);
void MX_TIM1_Init(void);
void MX_TIM8_Init(void);
void MX_TIM2_Init(void);
void MX_TIM5_Init(void);
void MX_TIM6_Init(void);
void MX_USART1_UART_Init(void);
void MX_OPAMP1_Init(void);
void MX_OPAMP2_Init(void);
void MX_OPAMP3_Init(void);
void MX_OPAMP4_Init(void);
void MX_OPAMP5_Init(void);
void MX_OPAMP6_Init(void);

/* ---- 本文件私有状态 ---- */
typedef struct {
    uint16_t iu_raw, iv_raw, iw_raw;   /* 三相电流 ADC 原始码 */
} BSP_AdcRaw_t;

static BSP_AdcRaw_t s_adc_raw[BSP_MOTOR_NUM];
static uint16_t s_vbus_raw = 0U;
static uint8_t  s_pwm_off_logged[BSP_MOTOR_NUM] = { 0U, 0U };

/* 每个电机的 PWM 定时器句柄/实例 */
static TIM_HandleTypeDef *BSP_PwmHandle(uint8_t mot)
{
    return (mot == BSP_MOTOR_B) ? &CFG_PWM_B_TIM_HANDLE : &CFG_PWM_A_TIM_HANDLE;
}

static TIM_TypeDef *BSP_PwmInstance(uint8_t mot)
{
    return (mot == BSP_MOTOR_B) ? CFG_PWM_B_TIM : CFG_PWM_A_TIM;
}

/* ==========================================================================
 * 初始化
 * ========================================================================== */
void BSP_Init(void)
{
    HAL_Init();
    SystemClock_Config();          /* 170MHz: HSE + PLL(见文件末尾), APB1/2 = 85MHz */

    MX_GPIO_Init();

    /* 电流前端(OPAMP)必须先于 ADC 配置: ADC 用的是运放的内部输出通道 */
    MX_OPAMP1_Init();
    MX_OPAMP2_Init();
    MX_OPAMP3_Init();
    MX_OPAMP4_Init();
    MX_OPAMP5_Init();
    MX_OPAMP6_Init();

    MX_ADC1_Init();
    MX_ADC2_Init();
    MX_ADC4_Init();
    MX_ADC5_Init();

    /* ADC 自校准(每片一次)。
       新板 6 路电流分布在 4 片 ADC 上(U 在 ADC1, V/W 在 ADC2; 电机 B 在 ADC5/ADC4),
       不校准的话片间增益/偏置差会直接表现成三相电流不平衡。零点仍由
       App_CalibrateOffsets() 逐相扣除, 这里只消除 ADC 本身的固定误差。 */
    if ((HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) ||
        (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK) ||
        (HAL_ADCEx_Calibration_Start(&hadc4, ADC_SINGLE_ENDED) != HAL_OK) ||
        (HAL_ADCEx_Calibration_Start(&hadc5, ADC_SINGLE_ENDED) != HAL_OK))
    {
        Error_Handler();
    }

    /* 电机 A */
    MX_TIM1_Init();
    /* 电机 B */
    MX_TIM8_Init();                /* 含 HAL_TIM_MspPostInit(TIM8) */
    /* 霍尔输入捕获(引脚复用) */
    MX_TIM2_Init();
    MX_TIM5_Init();
    /* VOFA 1kHz 节拍 */
    MX_TIM6_Init();

    MX_USART1_UART_Init();

    SEGGER_RTT_Init();             /* 调试输出(RTT, 不需要串口) */

    BSP_Prof_Init();               /* DWT 周期计数器: 中断负载率测量 */
}

/* ==========================================================================
 * 中断负载率测量(DWT->CYCCNT)
 * --------------------------------------------------------------------------
 * CYCCNT 是 32 位、每 HCLK 周期 +1。170MHz 下 25.3s 溢出一次 —— 本测量窗口
 * 只有 1s, 而且全部用"无符号减法", 所以溢出不会出错。
 * 累加变量都是 volatile, 中断里写、主循环里带中断屏蔽读并清零 ⇒ 无竞态。
 * ========================================================================== */
static volatile uint32_t s_pf_isr_sum = 0U, s_pf_isr_max = 0U, s_pf_isr_cnt = 0U;
static volatile uint32_t s_pf_wav_sum = 0U, s_pf_wav_max = 0U, s_pf_wav_cnt = 0U;
static volatile uint32_t s_pf_win_start = 0U;

void BSP_Prof_Init(void)
{
    /* 必须先开 TRCENA, 否则 DWT 的寄存器不可访问/不计数 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    s_pf_isr_sum = 0U; s_pf_isr_max = 0U; s_pf_isr_cnt = 0U;
    s_pf_wav_sum = 0U; s_pf_wav_max = 0U; s_pf_wav_cnt = 0U;
    s_pf_win_start = BSP_Cycle_Now();
}

/* 控制层的分段计时入口。所有 DWT 访问都收敛在 bsp 里(见 bsp.h 的说明)。 */
uint32_t BSP_Cycle_Now(void)
{
    return DWT->CYCCNT;
}

void BSP_Prof_RecordIsr(uint32_t cyc)
{
    s_pf_isr_sum += cyc;
    s_pf_isr_cnt++;
    if (cyc > s_pf_isr_max) { s_pf_isr_max = cyc; }
}

void BSP_Prof_RecordWave(uint32_t cyc)
{
    s_pf_wav_sum += cyc;
    s_pf_wav_cnt++;
    if (cyc > s_pf_wav_max) { s_pf_wav_max = cyc; }
}

void BSP_Prof_Take(BSP_Prof_t *out)
{
    if (out == 0) { return; }
    __disable_irq();
    out->isr_cycles = s_pf_isr_sum;  s_pf_isr_sum = 0U;
    out->isr_max    = s_pf_isr_max;  s_pf_isr_max = 0U;
    out->isr_count  = s_pf_isr_cnt;  s_pf_isr_cnt = 0U;
    out->wav_cycles = s_pf_wav_sum;  s_pf_wav_sum = 0U;
    out->wav_max    = s_pf_wav_max;  s_pf_wav_max = 0U;
    out->wav_count  = s_pf_wav_cnt;  s_pf_wav_cnt = 0U;
    out->win_cycles = BSP_Cycle_Now() - s_pf_win_start;
    s_pf_win_start  = BSP_Cycle_Now();
    __enable_irq();
}

/* ==========================================================================
 * 功率级(PWM)
 * ========================================================================== */
void BSP_PWM_Start(uint8_t mot)
{
    TIM_HandleTypeDef *h = BSP_PwmHandle(mot);

    HAL_TIM_PWM_Start(h, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(h, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(h, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(h, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(h, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(h, TIM_CHANNEL_3);
}

/* 三相占空比下发。ARR 是周期值, CCR 用同一计数范围; 上下桥同时使能。 */
void BSP_PWM_SetDuty3(uint8_t mot, float du, float dv, float dw)
{
    TIM_TypeDef *tim = BSP_PwmInstance(mot);
    uint32_t arr = tim->ARR + 1U;

    if (du < 0.0f) du = 0.0f;
    if (du > CFG_PWM_MAX_DUTY) du = CFG_PWM_MAX_DUTY;
    if (dv < 0.0f) dv = 0.0f;
    if (dv > CFG_PWM_MAX_DUTY) dv = CFG_PWM_MAX_DUTY;
    if (dw < 0.0f) dw = 0.0f;
    if (dw > CFG_PWM_MAX_DUTY) dw = CFG_PWM_MAX_DUTY;

    tim->CCR1 = (uint32_t)(du * (float)arr);
    tim->CCR2 = (uint32_t)(dv * (float)arr);
    tim->CCR3 = (uint32_t)(dw * (float)arr);

    tim->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC1NE |
                  TIM_CCER_CC2E | TIM_CCER_CC2NE |
                  TIM_CCER_CC3E | TIM_CCER_CC3NE);

    s_pwm_off_logged[mot] = 0U;   /* 下次关断可以再报一次 */
}

/* 关断三相输出。日志只在每次"开→关"跳变时打一条, 免得故障态反复刷屏。 */
void BSP_PWM_Off(uint8_t mot)
{
    TIM_TypeDef *tim = BSP_PwmInstance(mot);

    tim->CCR1 = 0;
    tim->CCR2 = 0;
    tim->CCR3 = 0;
    tim->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC1NE |
                   TIM_CCER_CC2E | TIM_CCER_CC2NE |
                   TIM_CCER_CC3E | TIM_CCER_CC3NE);

    if (!s_pwm_off_logged[mot]) {
        LOGD("[PWM] M%u MotorAllOff\r\n", (unsigned)(mot + 1U));
        s_pwm_off_logged[mot] = 1U;
    }
}

/* ==========================================================================
 * 采样
 * ========================================================================== */
void BSP_ADC_StartCurrentSampling(uint8_t mot)
{
    /* 注入通道(相电流)由 PWM 定时器的 OC4REF 触发, 回调里跑 FOC 控制环。
       电机 A: ADC1(U1, 无中断) + ADC2(V1 + 占位, 中断)
       电机 B: ADC4(V2, 无中断) + ADC5(占位 + W2, 中断)
       ★ 只有"带 2 个 rank 的那片"开中断: 它必定后完成, 此时伙伴 ADC(1 个 rank)
         的结果已经躺在 JDR1 里, 直接读即可(读即清 JEOC)。这样每拍少 2 次
         HAL_ADC_IRQHandler + 回调派发 —— IDLE 空转时省下的就是这一块。 */
    if (mot == BSP_MOTOR_B) {
        (void)HAL_ADCEx_InjectedStart(&CFG_ADC_B_HANDLE_V);      /* ADC4: 数据源, 无中断 */
        (void)HAL_ADCEx_InjectedStart_IT(&CFG_ADC_B_HANDLE_W);   /* ADC5: 跑控制环 */
    } else {
        (void)HAL_ADCEx_InjectedStart(&CFG_ADC_A_HANDLE_U);      /* ADC1: 数据源, 无中断 */
        (void)HAL_ADCEx_InjectedStart_IT(&CFG_ADC_A_HANDLE_V);   /* ADC2: 跑控制环 */
        /* 规则通道(母线电压), 仅使能, 由 BSP_ADC_ReadVbusVolts 软件触发 */
        HAL_ADC_Start(&CFG_ADC_A_HANDLE_U);
    }
}

/* 返回三相原始码。未被采样的那一相**不写**(恒为 0), 见 board_config.h 的
   CFG_MEAS_PHASES_x —— 调用方必须先看掩码, 缺的那相用基尔霍夫推出。 */
void BSP_ADC_GetCurrentRaw(uint8_t mot, uint16_t *u, uint16_t *v, uint16_t *w)
{
    if (mot >= BSP_MOTOR_NUM) { mot = BSP_MOTOR_A; }

    if (u) *u = s_adc_raw[mot].iu_raw;
    if (v) *v = s_adc_raw[mot].iv_raw;
    if (w) *w = s_adc_raw[mot].iw_raw;
}

/* 三相电流运放前端: 必须在 ADC 采样之前启动, 否则采到的是悬空电平(实测恒 0) */
void BSP_Analog_Start(uint8_t mot)
{
    if (mot == BSP_MOTOR_B) {
        HAL_OPAMP_Start(&hopamp4);
        HAL_OPAMP_Start(&hopamp5);
        HAL_OPAMP_Start(&hopamp6);
    } else {
        HAL_OPAMP_Start(&hopamp1);
        HAL_OPAMP_Start(&hopamp2);
        HAL_OPAMP_Start(&hopamp3);
    }
}

/* 母线电压: ADC1 规则通道。ADC1 已被注入通道占用, HAL_ADC_Start() 会返回
   HAL_BUSY 且不触发转换 ⇒ 这里直接写 ADSTART 位做一次软件触发, 读 DR。
   (注入结果在 JDRx, 规则结果在 DR, 互不干扰。) */
float BSP_ADC_ReadVbusVolts(void)
{
    uint32_t guard = 0;
    float    v;

    CFG_ADC_VBUS_INSTANCE->ISR = ADC_ISR_EOC;          /* 清残留 EOC, 免读到旧值 */
    CFG_ADC_VBUS_INSTANCE->CR |= ADC_CR_ADSTART;       /* 软件触发一次规则转换 */
    while ((CFG_ADC_VBUS_INSTANCE->ISR & ADC_ISR_EOC) == 0U) {
        if (++guard > 200000U) return -1.0f;           /* 超时: 返回负值便于识别 */
    }
    s_vbus_raw = (uint16_t)CFG_ADC_VBUS_INSTANCE->DR;  /* 读 DR 会清 EOC */

    v = (float)s_vbus_raw * CFG_ADC_VREF / (float)(CFG_ADC_RESOLUTION - 1);
    return v * CFG_VBUS_DIVIDER;
}

uint16_t BSP_ADC_GetVbusRaw(void)
{
    return s_vbus_raw;
}

/* ==========================================================================
 * 数字霍尔引脚
 * ========================================================================== */
/* 直接读 IDR(与 HAL_GPIO_ReadPin 完全等价): HAL 那个是跨文件的非内联函数,
   每拍 3 次调用 ×2 电机 = 6 次/拍, 在 10kHz 空转时纯属白花的开销。 */
#define HALL_LVL(port, pin)   ((((port)->IDR & (pin)) != 0U) ? 1U : 0U)

uint8_t BSP_Hall_ReadSector(uint8_t mot, uint8_t *u, uint8_t *v, uint8_t *w)
{
    uint8_t hu, hv, hw;

    if (mot == BSP_MOTOR_B) {
        hu = HALL_LVL(CFG_HALL_B_U_PORT, CFG_HALL_B_U_PIN);
        hv = HALL_LVL(CFG_HALL_B_V_PORT, CFG_HALL_B_V_PIN);
        hw = HALL_LVL(CFG_HALL_B_W_PORT, CFG_HALL_B_W_PIN);
    } else {
        hu = HALL_LVL(CFG_HALL_A_U_PORT, CFG_HALL_A_U_PIN);
        hv = HALL_LVL(CFG_HALL_A_V_PORT, CFG_HALL_A_V_PIN);
        hw = HALL_LVL(CFG_HALL_A_W_PORT, CFG_HALL_A_W_PIN);
    }

    if (u) *u = hu;
    if (v) *v = hv;
    if (w) *w = hw;
    return (uint8_t)((~((hu << 2) | (hv << 1) | hw)) & 0x07U);
}

/* ==========================================================================
 * 时间 / 串口
 * ========================================================================== */
uint32_t BSP_Time_Ms(void)
{
    return HAL_GetTick();
}

void BSP_Time_DelayMs(uint32_t ms)
{
    HAL_Delay(ms);
}

uint8_t BSP_UART_IsTxReady(void)
{
    /* gState 只有 DMA 搬完 + 移位寄存器发完(TC)之后才回 READY。
       ⚠ USART 的 TC 中断必须在 NVIC 里使能, 否则永远卡在 BUSY_TX。 */
    return (CFG_UART_HANDLE.gState == HAL_UART_STATE_READY) ? 1U : 0U;
}

uint8_t BSP_UART_TxAsync(const uint8_t *buf, uint16_t len)
{
    if (CFG_UART_CONSOLE == 0) return 0U;
    if (buf == 0 || len == 0U) return 0U;
    if (!BSP_UART_IsTxReady()) return 0U;              /* 上一帧没发完 ⇒ 让调用者丢帧 */
    return (HAL_UART_Transmit_DMA(&CFG_UART_HANDLE, (uint8_t *)buf, len) == HAL_OK)
               ? 1U : 0U;
}

/* ==========================================================================
 * 调试输出: printf → RTT(缓冲 0)
 * ========================================================================== */
/* ==========================================================================
 * 统一日志出口(★ cal25, 声明在 log.h)
 * --------------------------------------------------------------------------
 * 中断上下文里**不做 RTT 写**: printf→fputc→RTT_PutChar 是逐字符写, 一行要
 * 20~120us, 而 20kHz 控制中断的周期只有 50us ⇒ 实测 max=116us, 直接掉拍。
 * 现在中断里只 vsnprintf 到环形队列(2~6us), 由主循环 BSP_Log_DeferFlush()
 * 一次性写出。主循环里的日志仍直接写, 保证顺序不乱。
 * ⚠ 两个中断都可能是生产者(ADC=0 最高, TIM6=2), 用 busy 旗标互斥;
 *   撞上就丢掉那一条(日志丢一条无所谓, 控制掉拍才是要命的)。
 * ========================================================================== */
#define LOGQ_N     8U
#define LOGQ_LEN   128U

static char              s_logq[LOGQ_N][LOGQ_LEN];
static volatile uint8_t  s_logq_head = 0U;
static volatile uint8_t  s_logq_tail = 0U;
static volatile uint8_t  s_logq_busy = 0U;

/* ★ cal29: RTT 丢行计数 + 行缓冲(定义提前, 因为 BSP_Log_DeferFlush 也要用) */
#define RTT_LINE_MAX   384U

static char              s_rtt_line[RTT_LINE_MAX];
static unsigned          s_rtt_line_len = 0U;
static volatile uint32_t s_rtt_drop     = 0U;   /* 被 SKIP 掉的**行**数 */
static volatile uint32_t s_rtt_bad      = 0U;   /* ★ 2026-10-25 A2e: 乱码行(被丢弃)数 */

/* ---- 极简整数格式化(★ cal27, 只给中断路径用) ----------------------------
   cal26 发现: 把中断日志的 %.1f 换成 %dmA 之后 max 还是 108us —— 说明贵的不
   是浮点, 而是 **ARM 的 vsnprintf 本身**(通用格式引擎要 50~100us)。
   中断日志只用 %d/%u/%x/%X(带 0 填充宽度)、%c、%s, 所以这里自己写一个,
   约 3~6us。**不支持 %f**: 中断日志里出现 %f 会打成 "?f" 提醒你改掉。
   (%f 仍然可以在主循环日志里用 —— 那条路走 vprintf。) */

static int LogFmt_UInt(char *d, int cap, uint32_t v, uint32_t base,
                       uint8_t upper, int width, uint8_t zero)
{
    char tmp[12];
    int  n = 0, i;
    const char *dig = (upper != 0U) ? "0123456789ABCDEF" : "0123456789abcdef";

    do {
        tmp[n++] = dig[(unsigned)(v % base)];
        v /= base;
    } while ((v != 0U) && (n < 11));
    while ((n < width) && (n < 11)) {
        tmp[n++] = (zero != 0U) ? '0' : ' ';
    }
    if (n > (cap - 1)) { n = cap - 1; }
    for (i = 0; i < n; i++) {
        d[i] = tmp[n - 1 - i];
    }
    return n;
}

static int LogFmt(char *d, int cap, const char *fmt, va_list ap)
{
    int n = 0;

    if ((d == 0) || (cap <= 1)) { return 0; }

    while ((*fmt != '\0') && (n < (cap - 2))) {
        if (*fmt != '%') {
            d[n++] = *fmt++;
            continue;
        }
        fmt++;
        {
            uint8_t zero  = 0U;
            uint8_t lng   = 0U;
            int     width = 0;
            char    conv;
            int     w;

            if (*fmt == '0') { zero = 1U; fmt++; }
            while ((*fmt >= '0') && (*fmt <= '9')) {
                width = width * 10 + (int)(*fmt - '0');
                fmt++;
            }
            if (*fmt == 'l') { lng = 1U; fmt++; }
            conv = *fmt;
            if (conv == '\0') { break; }
            fmt++;

            switch (conv) {
            case '%':
                d[n++] = '%';
                break;
            case 'c':
                d[n++] = (char)va_arg(ap, int);
                break;
            case 's':
                {
                    const char *s = va_arg(ap, const char *);
                    if (s == 0) { s = "(null)"; }
                    while ((*s != '\0') && (n < (cap - 2))) { d[n++] = *s++; }
                }
                break;
            case 'd':
            case 'i':
                {
                    int32_t v = (lng != 0U) ? (int32_t)va_arg(ap, long)
                                            : (int32_t)va_arg(ap, int);
                    if (v < 0) {
                        d[n++] = '-';
                        v = -v;
                    }
                    w = LogFmt_UInt(&d[n], cap - n, (uint32_t)v, 10U, 0U, width, zero);
                    n += w;
                }
                break;
            case 'u':
                {
                    uint32_t v = (lng != 0U) ? (uint32_t)va_arg(ap, unsigned long)
                                             : (uint32_t)va_arg(ap, unsigned int);
                    w = LogFmt_UInt(&d[n], cap - n, v, 10U, 0U, width, zero);
                    n += w;
                }
                break;
            case 'x':
            case 'X':
                {
                    uint32_t v = (lng != 0U) ? (uint32_t)va_arg(ap, unsigned long)
                                             : (uint32_t)va_arg(ap, unsigned int);
                    w = LogFmt_UInt(&d[n], cap - n, v, 16U,
                                    (conv == 'X') ? 1U : 0U, width, zero);
                    n += w;
                }
                break;
            default:
                /* 不支持(尤其 %f) ⇒ 打标记提醒, 同时**吞掉**那个参数不现实,
                   所以这里只提示"中断日志里不能用这个转换"。 */
                d[n++] = '?';
                d[n++] = conv;
                break;
            }
        }
    }
    d[n] = '\0';
    return n;
}

int LOG_Printf(const char *fmt, ...)
{
    va_list ap;
    int     n;
    uint8_t in_isr = ((SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk) != 0U) ? 1U : 0U;

    if (fmt == 0) { return 0; }

    if (in_isr == 0U) {
        /* ★ cal27: 主循环走 vprintf → fputc → RTT, **不限行长、不截断**。
           cal26 用 96 字节的 vsnprintf 缓冲, 结果 [MAIN]/[PROF]/[ADCR] 这些
           200~300 字节的行全被砍掉一半, 日志里到处是半句拼接。 */
        va_start(ap, fmt);
        n = vprintf(fmt, ap);
        va_end(ap);
        return n;
    }

    /* ---- 中断上下文: 用极简整数格式化器入队 ---- */
    if (s_logq_busy != 0U) { return 0; }
    s_logq_busy = 1U;
    {
        uint8_t next = (uint8_t)((s_logq_head + 1U) & (LOGQ_N - 1U));
        if (next == s_logq_tail) {          /* 队列满 ⇒ 丢 */
            s_logq_busy = 0U;
            return 0;
        }
        va_start(ap, fmt);
        n = LogFmt(s_logq[s_logq_head], (int)LOGQ_LEN, fmt, ap);
        va_end(ap);
        if (n > 0) {
            s_logq_head = next;
        }
    }
    s_logq_busy = 0U;
    return n;
}

void BSP_Log_DeferFlush(void)
{
    /* ★ cal26: 每次最多写 2 条。
       原来一次把队列里(最多 8 条)全倒出去, 会把 RTT 上行缓冲瞬间打满 ⇒
       NO_BLOCK_SKIP 丢尾巴, 日志里大量出现半句拼接。主循环 10ms 一圈,
       2 条/圈 = 200 条/s, 足够且不会洪泛。 */
    uint8_t n = 2U;

    while ((n-- > 0U) && (s_logq_tail != s_logq_head)) {
        /* ★ cal29: 整串写入是原子的(SKIP 模式要么全进要么全丢),
           返回 0 就是这条被丢了 ⇒ 计数。 */
        if (SEGGER_RTT_WriteString(0, s_logq[s_logq_tail]) == 0U) {
            s_rtt_drop++;
        }
        s_logq_tail = (uint8_t)((s_logq_tail + 1U) & (LOGQ_N - 1U));
    }
}

uint32_t BSP_Log_GetRttDrop(void)
{
    return s_rtt_drop;
}

/* ★ 2026-10-25 A2e: 被判定为“乱码”而丢弃的行数(见 fputc 里的扫描) */
uint32_t BSP_Log_GetRttBad(void)
{
    return s_rtt_bad;
}

/* ==========================================================================
 * ★★★ cal29: fputc 改成“整行缓冲” —— 一行日志 = 一次 RTT 写入
 * --------------------------------------------------------------------------
 * 之前 fputc 是逐字节 SEGGER_RTT_PutChar, 而 AC5 的 vprintf 是**每个字符调
 * 一次 fputc**。⇒ 一行 200 字节的 [PROF] 就是 200 次独立的“缓冲够不够”判定,
 * 而 RTT 处在 NO_BLOCK_SKIP 模式(见 SEGGER_RTT.c 的 SKIP 分支):
 *
 *     Avail < NumBytes  ⇒  这次写入**整次丢弃**
 *
 * 于是缓冲将满时: 前 N 个字符已写进 ring, 中间一段被丢, J-Link 取走几个字节
 * 后 Avail 又 >0 ⇒ 后面的字符**又能写进去** ⇒
 * **一行中间出现一个“洞”**, 表现为:
 *     [PROF] win=1000ms | FO ???乱码??? C@20k load=52.11%
 * 这就是日志里那些“同长度前缀被换成乱码”的真正原因 ——
 * **不是覆盖**(SEGGER_RTT_PutChar 里的 `WrOff != pRing->RdOff` 保证了它从
 * 不覆盖未读数据), **是行内字节被丢**。
 *
 * 改后: 每个字符先攒进 s_rtt_line, 遇 '\n'(或超长)时**一次性**
 * SEGGER_RTT_Write(0, s_rtt_line, len) ⇒ 每行只有 1 次 SKIP 判定:
 *   · 要么整行完整进 buffer;
 *   · 要么整行一条都不留(**只丢整行, 绝不出现半行/洞**)。
 * 顺带把每行 200 次 BASEPRI 加/解锁砉成 1 次。
 *
 * ⚠ 不换掉 vprintf ⇒ %f / %lu 的链接行为完全不动, 零回归风险。
 * ⚠ 中断里万一有人 printf: 直接逐字节直写, 不碰 s_rtt_line
 *   (否则会踩花主循环攒到一半的那行)。
 * ========================================================================== */

int fputc(int ch, FILE *f)
{
    (void)f;

    /* 中断上下文: 不走行缓冲, 逐字节直写 */
    if ((SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk) != 0U) {
        (void)SEGGER_RTT_PutChar(0, (char)ch);
        return ch;
    }

    if ((s_rtt_line_len >= (RTT_LINE_MAX - 1U)) || (ch == '\n')) {
        unsigned len, i;
        uint8_t  bad = 0U;

        s_rtt_line[s_rtt_line_len++] = (char)ch;
        len = s_rtt_line_len;

        /* ★★ 2026-10-25 A2e: 整行健全性检查。
           日志里偶发出现 "€E33S@ / 33S@$" 这种乱码片段(两份日志各有 1~2 处)，
           而 `rttdrop` 始终为 0 ⇒ **不是整行被 SKIP**，而是行缓冲 s_rtt_line
           在写出前内容就被改掉了，或者根本是上位机(RTT Viewer)的显示问题。
           我们的日志全部是可打印 ASCII + \r\n\t，出现其它字节就判定为坏行：
             · 整行丢弃(宁可再生一行，不把乱码送给上位机)
             · 计数进 s_rtt_bad，并在 [PROF] 里打出 rttbad=N
           判读：
             · rttbad 跟着乱码一起涨  ⇒ 目标端内存/缓冲被踩（继续查）
             · rttbad 一直为 0 但仍有乱码 ⇒ 问题在上位机 / J-Link，与固件无关
           代价: 每行一次 ~300 字节扫描，100ms 一次，可以忽略。 */
        for (i = 0U; i < len; i++) {
            unsigned char c = (unsigned char)s_rtt_line[i];
            if ((c >= 0x80U) || (c == 0x7FU) ||
                ((c < 0x20U) && (c != (unsigned char)'\r') &&
                 (c != (unsigned char)'\n') && (c != (unsigned char)'\t'))) {
                bad = 1U;
                break;
            }
        }

        if (bad != 0U) {
            s_rtt_bad++;                        /* 乱码行: 丢弃 */
        } else if (SEGGER_RTT_Write(0, s_rtt_line, len) != len) {
            s_rtt_drop++;                       /* 整行被 SKIP */
        }
        s_rtt_line_len = 0U;
        return ch;
    }
    s_rtt_line[s_rtt_line_len++] = (char)ch;
    return ch;
}

/* ==========================================================================
 * 中断钩子登记(实现见 bsp.h / BSP_SetSampleHook 的说明)
 * ========================================================================== */
static BSP_SampleHook_t s_sample_hook = 0;
static BSP_TickHook_t   s_wave_hook   = 0;

void BSP_SetSampleHook(BSP_SampleHook_t fn)
{
    s_sample_hook = fn;
}

void BSP_SetWaveHook(BSP_TickHook_t fn)
{
    s_wave_hook = fn;
}

/* 波形节拍定时器(TIM6): 只启动“更新中断”, 具体发什么由注册的节拍钩子决定 */
uint8_t BSP_WaveTimer_Start(void)
{
    return (HAL_TIM_Base_Start_IT(&CFG_WAVE_TIM_HANDLE) == HAL_OK) ? 1U : 0U;
}

/* ==========================================================================
 * HAL 中断回调 —— 只做"搬运 + 转调应用层钩子", 不含任何控制逻辑
 * ========================================================================== */

/* 相电流采样完成。每台电机由同一个 PWM 定时器的 OC4REF 同时触发两片 ADC:
     · 电机 A: ADC1(1 rank = U1, 无中断) 先完成; ADC2(2 rank, rank1 = V1) 后完成
     · 电机 B: ADC4(1 rank = V2, 无中断) 先完成; ADC5(2 rank, rank2 = W2) 后完成
   后完成的那片必定晚一个 rank 的时间 ⇒ 到这里伙伴 ADC 的 JDR1 一定已就绪,
   直接读它的寄存器即可(ST 规定读 JDRx 会清对应的 JEOC 标志)。
   另一个 rank 是时序占位(见 board_config.h), 数值直接丢弃。 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == CFG_ADC_A_HANDLE_V.Instance) {
        s_adc_raw[BSP_MOTOR_A].iu_raw = (uint16_t)CFG_ADC_A_HANDLE_U.Instance->JDR1;
        s_adc_raw[BSP_MOTOR_A].iv_raw =
            (uint16_t)HAL_ADCEx_InjectedGetValue(&CFG_ADC_A_HANDLE_V, ADC_INJECTED_RANK_1);
        {
            uint32_t t0 = BSP_Cycle_Now();
            if (s_sample_hook != 0) { s_sample_hook(BSP_MOTOR_A); } /* U1+V1 都到齐了 ⇒ 跑控制环 */
            BSP_Prof_RecordIsr(BSP_Cycle_Now() - t0);
        }
    } else if (hadc->Instance == CFG_ADC_B_HANDLE_W.Instance) {
        s_adc_raw[BSP_MOTOR_B].iv_raw = (uint16_t)CFG_ADC_B_HANDLE_V.Instance->JDR1;
        s_adc_raw[BSP_MOTOR_B].iw_raw =
            (uint16_t)HAL_ADCEx_InjectedGetValue(&CFG_ADC_B_HANDLE_W, ADC_INJECTED_RANK_2);
        {
            uint32_t t0 = BSP_Cycle_Now();
            if (s_sample_hook != 0) { s_sample_hook(BSP_MOTOR_B); } /* V2+W2 都到齐了 ⇒ 跑控制环 */
            BSP_Prof_RecordIsr(BSP_Cycle_Now() - t0);
        }
    }
}

/* 霍尔边沿: 边沿检测已改成 20kHz 轮询(见 sensor_hall.c)。本板没有 EXTI 中断,
   保留这个弱回调的空实现只是为了让 HAL_GPIO_EXTI_IRQHandler 有落点。 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    (void)GPIO_Pin;
}

/* TIM6(1kHz): 波形发送节拍 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == CFG_WAVE_TIM_HANDLE.Instance) {
        /* ★ 中断负载率: 包住 FireWater 组帧 + 启动 DMA */
        if (s_wave_hook != 0) {
            uint32_t t0 = BSP_Cycle_Now();
            s_wave_hook();
            BSP_Prof_RecordWave(BSP_Cycle_Now() - t0);
        }
    }
}

/* ==========================================================================
 * 系统时钟: 170MHz(HSE 8MHz → PLL N=85 / P=2), APB1/APB2 = 85MHz
 * ========================================================================== */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    uint32_t hse_retry;

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = RCC_PLLM_DIV2;
    RCC_OscInitStruct.PLL.PLLN       = 85;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR       = RCC_PLLR_DIV2;

    /* HSE 偶发起振失败(板上晶振/负载问题), 最多重试 10 次: 每次先关再开 */
    for (hse_retry = 0; hse_retry < 10U; hse_retry++) {
        if (HAL_RCC_OscConfig(&RCC_OscInitStruct) == HAL_OK) {
            break;
        }
        __HAL_RCC_HSE_CONFIG(RCC_HSE_OFF);
        HAL_Delay(5);
    }
    if (hse_retry >= 10U) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }

    /* ★★★ 2026-10-24 性能关键(削峰第一步): 打开 Flash 预取 + I-Cache + D-Cache
       ------------------------------------------------------------------
       HAL_RCC_ClockConfig 只写了 4 个等待周期(LATENCY), **没有**打开缓存。
       本工程 SystemClock_Config 是手写的(CubeMX 那种会带这三句), 于是一直以
       "4WS + 无缓存 + 无预取" 在 170MHz 跑: 每条取指都要等好几拍,
       常量表(sin/cos 512 点表, 2KB)每拍被读 4 次也全走 Flash。

       这和实测对得上: [PROF] 里 IDLE 时中断 4.1us(几乎不执行代码),
       一旦进位置环就 23~30us —— 差 6~7 倍, 而代码量并没有增加 6 倍。

       这三句是纯性能开关, 对程序完全透明, 不改任何控制逻辑/时序:
         · ICEN  = 指令缓存(1KB), 循环体/热点函数不再反复等 Flash
         · DCEN  = 数据缓存(1KB), sin/cos 表、PID 系数等常量读命中
         · PRFTEN= 预取缓冲
       回归方法: 把这三句注释掉就回到原状态。 */
    __HAL_FLASH_INSTRUCTION_CACHE_ENABLE();
    __HAL_FLASH_DATA_CACHE_ENABLE();
    __HAL_FLASH_PREFETCH_BUFFER_ENABLE();
}
