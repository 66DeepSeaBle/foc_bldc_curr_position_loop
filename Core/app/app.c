/**
  ******************************************************************************
  * @file    app.c
  * @brief   应用层: 参数装配、零电流标定、按键、日志上报、霍尔验证、波形节拍。
  ******************************************************************************
  *
  *  这里**不出现任何 HAL 函数或寄存器名** —— 硬件访问全部走 bsp.h,
  *  位置/速度全部走 sensor.h。所以换芯片只改 bsp_xxx.c, 换传感器只改
  *  sensor_xxx.c, 本文件不用动。
  *
  *  结构(自上而下):
  *    App_Init()            ← main() 调一次
  *    App_Loop()            ← main() 的 while(1) 里反复调
  *      ├ App_PollKeys()    按键 + t<角度>d<秒> 命令缓冲
  *      ├ App_ReportSlow()  [ADCR]/[MAN]/[OL] 低频日志
  *      ├ HallVerify_Poll() 手动盘轴霍尔验证(可选模式)
  *      └ App_ReportMain()  [MAIN] 状态行 + [ANG]
  *    App_OnCurrentSample() ← 20kHz 中断钩子
  *    App_OnWaveTick()      ← 1kHz  中断钩子
  *
  ******************************************************************************
  */
#include "app.h"
#include "board_config.h"
#include "bsp.h"
#include "foc_app.h"     /* ★ P3: 应用层只认识门面 —— 不再 include foc_control.h/sensor.h */
#include "vofa.h"
#include "log.h"
#include "SEGGER_RTT.h"

#include <math.h>
#include <stdio.h>

/* 固件版本标签: 开机打一次, 并跟着 [ADCR] 每秒打一次 —— 只截日志中段也能确认
   跑的是哪一版(反复吃过"烧的不是当前源码"的亏)。 */
#define FW_BUILD_TAG  "2026-12-28b G474 dual 10k appff115"

/* 零电流标定采样点数 */
#define APP_CAL_SAMPLES   128U

/* ==========================================================================
 * 应用状态
 * ========================================================================== */
/* ★ P3: 电机实例**不再由 app 持有** —— FOC_Control_t 数组已经搬进 foc 层
   (foc_control.c 的 s_inst[]), 应用层只能按电机索引调用 FOC_App_xxx +
   FOC_App_GetSnap()。这样控制层的内部结构改动不会连锁改这里的日志。 */

/* s_sel = 键盘/命令目标电机(用户用 'x' 切换);
   s_cur = 当前正在处理上下文的电机(日志刷新时逐台切)。
   中断里一律用显式 mot 参数, 不碰这两个变量。 */
static uint8_t s_sel = 0U;
static uint8_t s_cur = 0U;

/* 采样链路常数(初始化时从 FOC_App_GetConfig 取一次, 中断里不再查表):
   k = current_sign * vref / ((res-1) * shunt*gain)  ⇒ 每 ADC 码多少安培 */
static float s_amp_per_lsb[CFG_MOTOR_NUM];

/* 相电流零点(ADC 码)与"标定完成"标志 —— 每台电机一套 */
static uint16_t s_off_u[CFG_MOTOR_NUM], s_off_v[CFG_MOTOR_NUM], s_off_w[CFG_MOTOR_NUM];
static uint8_t  s_off_ok[CFG_MOTOR_NUM];

/* 每台电机**实测**的相(位掩码 bit0=U bit1=V bit2=W)。硬件决定的采样拓扑,
   见 board_config.h 第 6 节: A 测 U/V(推 W), B 测 V/W(推 U)。 */
static const uint8_t s_meas_phases[CFG_MOTOR_NUM] = {
    CFG_MEAS_PHASES_A,
    CFG_MEAS_PHASES_B
};

/* ★★ 2026-10-25 A2e: “六路全关”(idle-off)状态下的第二套零点。
   标定是在 **0% 占空比 = 下管全通** 下做的（BSP_PWM_SetDuty3(0,0,0)）:
   采样电阻下端接 GND、运放输入共模 ≈0V。
   而 idle-off 走 BSP_PWM_Off() ⇒ CCxE/CCxNE **全清 = 六路全关**，
   运放输入共模完全不同 ⇒ 零点整体漂移。
   全关断时电机里确实没有电流，所以可以放心把这一套零点跟踪到当前读数。
   注意：**只有在 po=1 时用它**。PWM 重新使能后必须立即切回 s_off_*。 */
static uint16_t s_offo_u[CFG_MOTOR_NUM], s_offo_v[CFG_MOTOR_NUM], s_offo_w[CFG_MOTOR_NUM];
static int32_t  s_ofq_u[CFG_MOTOR_NUM],  s_ofq_v[CFG_MOTOR_NUM],  s_ofq_w[CFG_MOTOR_NUM]; /* Q8 低通状态 */

/* 20kHz 控制环门控: 该电机零电流标定完成前不跑(否则会拿全 0 偏置去算电流 → 误报过流) */
static volatile uint8_t s_foc_loop_en[CFG_MOTOR_NUM];

/* 日志节流状态(每台电机一套) */
static uint32_t s_last_main_ms[CFG_MOTOR_NUM];
static uint32_t s_last_adcr_ms[CFG_MOTOR_NUM];
static uint32_t s_last_ol_ms[CFG_MOTOR_NUM];
static uint32_t s_last_ang_ms[CFG_MOTOR_NUM];
static uint32_t s_log_seq      = 0U;
static float    s_last_mech[CFG_MOTOR_NUM];
static float    s_last_tgt[CFG_MOTOR_NUM];
static uint8_t  s_last_hall[CFG_MOTOR_NUM];
static uint8_t  s_log_verbose  = 0U;

/* 手动盘轴霍尔验证模式(电机不通电, 作用于当前选中的电机) */
static volatile uint8_t s_hall_verify = 0U;

/* 相序邻接表(与 angle_observer.c 一致) */
static const uint8_t H_FWD[8] = { 0, 3, 6, 2, 5, 1, 4, 0 };
static const uint8_t H_BWD[8] = { 0, 5, 3, 1, 6, 4, 2, 0 };

typedef struct {
    uint8_t  prev_st;      /* 上一次霍尔扇区 */
    uint32_t t_cnt;        /* 总跳变次数 */
    uint32_t fwd_cnt;      /* 落在正向邻格的次数 */
    uint32_t bwd_cnt;      /* 落在反向邻格的次数 */
    uint32_t bad_cnt;      /* 0/7 或跨格/丢步次数 */
    float    total_deg;    /* 按判定方向累计电角度(deg) */
    uint32_t last_live;    /* 上次实时行打印时间 */
} HallVerify_t;
static HallVerify_t g_hv;

/* `t<角度> d<秒>` 命令缓冲 */
static char    s_cmd_buf[24];
static uint8_t s_cmd_len     = 0U;
static uint8_t s_cmd_pending = 0U;   /* 1 = 正在收命令(首字符 t/T) */

/* ==========================================================================
 * 1) 参数装配 —— 全部来自 board_config.h
 * ========================================================================== */
static void App_ConfigDefaults(uint8_t mot, FOC_Config_t *config)
{
    config->motor_id      = mot;
    config->pwm_freq      = CFG_PWM_FREQ_HZ;
    config->vref          = CFG_ADC_VREF;
    config->shunt_r       = CFG_SHUNT_R_OHM;
    config->op_gain       = CFG_OPAMP_GAIN;
    config->adc_resolution = CFG_ADC_RESOLUTION;
    config->current_scale = CFG_SHUNT_R_OHM * CFG_OPAMP_GAIN;
    config->current_sign  = CFG_CURRENT_SIGN;
    config->vbus_divider  = CFG_VBUS_DIVIDER;
    config->pole_pairs    = (mot == 0U) ? CFG_M1_POLE_PAIRS : CFG_M2_POLE_PAIRS;
    config->rs_ohm        = (mot == 0U) ? CFG_M1_RS_OHM     : CFG_M2_RS_OHM;
    config->hall_dir_rev  = (mot == 0U) ? CFG_M1_HALL_DIR_REV : CFG_M2_HALL_DIR_REV;
    /* ★ 2026-12-27u: 轨迹前馈/逼近段的电机本体参数(每台一份, 不改 M1 的原值) */
    config->tm_k_deg_s2_per_a = (mot == 0U) ? CFG_M1_TM_K_DEG_S2_PER_A : CFG_M2_TM_K_DEG_S2_PER_A;
    config->tm_fric_static_a  = (mot == 0U) ? CFG_M1_TM_FRIC_STATIC_A  : CFG_M2_TM_FRIC_STATIC_A;
    config->tm_fric_slide_a   = (mot == 0U) ? CFG_M1_TM_FRIC_SLIDE_A   : CFG_M2_TM_FRIC_SLIDE_A;
    config->tm_ff_lag_deg     = (mot == 0U) ? CFG_M1_TM_FF_LAG_DEG     : CFG_M2_TM_FF_LAG_DEG;
    config->tm_vapp_deg_s     = (mot == 0U) ? CFG_M1_TM_VAPP_DEG_S     : CFG_M2_TM_VAPP_DEG_S;
    config->tm_app_ff_a       = (mot == 0U) ? CFG_M1_TM_APP_FF_A       : CFG_M2_TM_APP_FF_A;
    config->arrive_tol_deg    = (mot == 0U) ? CFG_M1_ARRIVE_TOL_DEG    : CFG_M2_ARRIVE_TOL_DEG;
    config->hall_offset_deg = 0.0f;
    config->overcurrent_amp = CFG_OVER_CURRENT_A;
    config->align_current   = CFG_ALIGN_CURRENT_A;
    config->startup_current = CFG_STARTUP_CURRENT_A;
    config->startup_hz      = CFG_STARTUP_HZ;
    config->iq_ramp_rate    = CFG_IQ_RAMP_A_S;

    /* 死区补偿 = 正反馈陷阱, 实测必须关掉(拿测到的电流符号去修正电压, 会自激):
       实测 v=0(三相同占空比, 绕组短接)时 du/dv/dw 被修成 0.520/0.520/0.480,
       且 |I| 从 8.75A 涨到 17.9A ⇒ 一律禁用。 */
    config->deadtime_ns = 0.0f;
}

/* 开机关键标定值打印: 一眼确认烧的是哪一版、哪个分压比/极对数 */
static void App_PrintCalib(void)
{
    const FOC_Config_t *c = FOC_App_GetConfig(s_cur);

    if (c == 0) { return; }
    LOGD("[FW] M%u vbus_div=%.1f vref=%.2f shunt=%.4fOhm gain=%.1f pp=%d rs=%.2fOhm dir_rev=%d align=%.1fA startup=%.1fA\r\n",
         (unsigned)(s_cur + 1U),
         c->vbus_divider, c->vref, c->shunt_r,
         c->op_gain, (int)c->pole_pairs, c->rs_ohm,
         (int)c->hall_dir_rev,
         c->align_current, c->startup_current);
    LOGD("[FW] M%u tm: K=%.0fdeg/s2/A fric=%.2f/%.2fA lag=%.2fdeg vapp=%.1fdeg/s appff=%.2fA arrive_tol=%.1fdeg\r\n",
         (unsigned)(s_cur + 1U),
         (double)c->tm_k_deg_s2_per_a, (double)c->tm_fric_static_a,
         (double)c->tm_fric_slide_a, (double)c->tm_ff_lag_deg,
         (double)c->tm_vapp_deg_s, (double)c->tm_app_ff_a,
         (double)c->arrive_tol_deg);
}

/* ==========================================================================
 * 2) 零电流偏置标定
 *    必须在 PWM / ADC 注入 / 运放都启动之后: 0% 占空比 = 三个下管全通, 把
 *    采样电阻下端接到 GND, 得到确定的 0A 状态, 运放输出即零点偏置(≈ADC 中值)。
 * ========================================================================== */
static void App_CalibrateOffsets(uint8_t mot)
{
    uint16_t ru = 0U, rv = 0U, rw = 0U;
    uint32_t sum_u = 0U, sum_v = 0U, sum_w = 0U;
    uint16_t i;

    BSP_PWM_SetDuty3(mot, 0.0f, 0.0f, 0.0f);   /* 下管制动: 0A 基准 */
    BSP_Time_DelayMs(50);                      /* 等运放/采样稳定 */

    for (i = 0U; i < APP_CAL_SAMPLES; i++) {
        BSP_ADC_GetCurrentRaw(mot, &ru, &rv, &rw);
        sum_u += ru;
        sum_v += rv;
        sum_w += rw;
        BSP_Time_DelayMs(1);
    }
    s_off_u[mot] = (uint16_t)(sum_u / APP_CAL_SAMPLES);
    s_off_v[mot] = (uint16_t)(sum_v / APP_CAL_SAMPLES);
    s_off_w[mot] = (uint16_t)(sum_w / APP_CAL_SAMPLES);
    s_off_ok[mot] = 1U;

    /* 第二套(“六路全关”)零点先等于标定值，之后 idle-off 期间自适应跟踪 */
    s_offo_u[mot] = s_off_u[mot];
    s_offo_v[mot] = s_off_v[mot];
    s_offo_w[mot] = s_off_w[mot];
    s_ofq_u[mot]  = ((int32_t)s_off_u[mot]) << 8;
    s_ofq_v[mot]  = ((int32_t)s_off_v[mot]) << 8;
    s_ofq_w[mot]  = ((int32_t)s_off_w[mot]) << 8;

    LOGD("[Calib] M%u Offset: U=%u V=%u W=%u (zero-current, meas=0x%02X)\r\n",
         (unsigned)(mot + 1U), s_off_u[mot], s_off_v[mot], s_off_w[mot],
         (unsigned)s_meas_phases[mot]);
}

/* ==========================================================================
 * 3) 一键启动: 不在闭环里(含 IDLE/FAULT)时自动做一次 "r"
 * ========================================================================== */
static void AutoStartIfIdle(void)
{
    FOC_State_t st = FOC_App_GetState(s_cur);

    if (st == FOC_STATE_IDLE || st == FOC_STATE_FAULT) {
        /* reset_target=0: 用户刚设的目标要保留 */
        FOC_App_ClearFaultAndAlign(s_cur, 0U);
        LOGD("[CMD] auto-start -> ALIGN (or press 'r')\n");
    }
}

/* ==========================================================================
 * 4) 手动盘轴霍尔验证模式(纯手动, 电机不通电)
 *    作用: ① U/V/W 与合成扇区是否正常(不应出现 0/7);
 *          ② 跳变是否都在合法相序表上(bad 应为 0);
 *          ③ 电角度方向对不对(elec 递增方向 ↔ 期望正转方向);
 *          ④ 手转一整圈后 pole_pairs = (fwd+bwd)/6, 可核对极对数。
 * ========================================================================== */
static void HallVerify_Enter(void)
{
    /* 必须"清故障 + enabled=0 + 进 IDLE(关三相)" —— 盘轴时绝不能带电 */
    FOC_App_ForceIdle(s_cur);
    s_hall_verify       = 1U;

    g_hv.prev_st   = BSP_Hall_ReadSector(s_sel, 0, 0, 0);
    g_hv.t_cnt     = 0U;
    g_hv.fwd_cnt   = 0U;
    g_hv.bwd_cnt   = 0U;
    g_hv.bad_cnt   = 0U;
    g_hv.total_deg = 0.0f;
    g_hv.last_live = 0U;

    LOGD("\r\n[HALL] ==== Manual hall-spin verify (drive DISABLED) ====\r\n");
    LOGD("[HALL] Spin the rotor slowly & evenly by hand.\r\n");
    LOGD("[HALL] Watch st=1..6 sequence and U V W; no 0/7 expected.\r\n");
    LOGD("[HALL] elec = angle, current code convention (deg, 0..360)\r\n");
    LOGD("[HALL] rev  = mirrored angle if hall order were reversed\r\n");
    LOGD("[HALL] total = accumulated elec deg; spin EXACTLY one turn and\r\n");
    LOGD("[HALL]         pole_pairs = (fwd+bwd)/6  -> set cfg pole_pairs\r\n");
    LOGD("[HALL] bad should stay 0 (0/7 or skipped sector = wiring/order).\r\n");
    LOGD("[HALL] ONLY 'q' works in this mode -> press 'q' to exit/re-align.\r\n");
}

static void HallVerify_Exit(void)
{
    s_hall_verify       = 0U;
    FOC_App_ClearFault(s_cur, 1U);            /* 清故障 + enabled=1 */
    FOC_App_SetState(s_cur, FOC_STATE_ALIGN);
    LOGD("[HALL] Verify exit -> ALIGN again.\r\n");
}

static void HallVerify_Poll(uint32_t now)
{
    uint8_t ru = 0U, rv = 0U, rw = 0U, st, p;
    float elec, rev;
    FOC_AppSnap_t s;

    FOC_App_GetSnap(s_cur, &s);
    st = BSP_Hall_ReadSector(s_sel, &ru, &rv, &rw);

    /* 观测电角度: 与正式运行共用同一套观测器(蠕动已抑制) */
    elec = s.elec_theta_deg;
    rev  = 360.0f - elec;
    if (rev >= 360.0f) rev -= 360.0f;
    if (rev < 0.0f)    rev += 360.0f;

    if (st != g_hv.prev_st) {
        p = g_hv.prev_st;
        g_hv.t_cnt++;
        if (st == 0U || st == 7U || p == 0U || p == 7U) {
            g_hv.bad_cnt++;
            LOGD("[HALL] #%u U%uV%uW%u st=%u  BAD(0/7)\r\n",
                 (unsigned)g_hv.t_cnt, ru, rv, rw, st);
        } else if (st == H_FWD[p]) {
            g_hv.fwd_cnt++;
            g_hv.total_deg += 60.0f;
            LOGI("[HALL] #%u U%uV%uW%u st=%u  %u->%u FWD elec=%.1f\r\n",
                 (unsigned)g_hv.t_cnt, ru, rv, rw, st, p, st, elec);
        } else if (st == H_BWD[p]) {
            g_hv.bwd_cnt++;
            g_hv.total_deg -= 60.0f;
            LOGI("[HALL] #%u U%uV%uW%u st=%u  %u->%u BWD elec=%.1f\r\n",
                 (unsigned)g_hv.t_cnt, ru, rv, rw, st, p, st, elec);
        } else {
            g_hv.bad_cnt++;
            LOGI("[HALL] #%u U%uV%uW%u st=%u  %u->%u GAP(bad)\r\n",
                 (unsigned)g_hv.t_cnt, ru, rv, rw, st, p, st);
        }
        g_hv.prev_st = st;
    }

    if ((now - g_hv.last_live) >= 250U) {
        g_hv.last_live = now;
        LOGD("[HALL] U%uV%uW%u st=%u syn=%d elec=%.1f rev=%.1f fwd=%u bwd=%u bad=%u total=%.0fdeg\r\n",
             ru, rv, rw, st, (int)s.synced, elec, rev,
             (unsigned)g_hv.fwd_cnt, (unsigned)g_hv.bwd_cnt,
             (unsigned)g_hv.bad_cnt, g_hv.total_deg);
    }
}

/* ==========================================================================
 * 5) 命令解析: `t<角度> d<秒>` + 回车
 *    必须"回车才解析": t 与 d 是同一时刻的参数。若边收边执行, t 先到就会按
 *    普通移动起步, 等 d 到了再改时长 = 边走边改, 轨迹就不再是一条曲线了。
 * ========================================================================== */
static const char *Cmd_Num(const char *p, float *out)
{
    float sgn = 1.0f, val = 0.0f, frac = 0.0f, div = 1.0f;

    if (*p == '+') {
        p++;
    } else if (*p == '-') {
        sgn = -1.0f;
        p++;
    }
    while (*p >= '0' && *p <= '9') {
        val = val * 10.0f + (float)(*p - '0');
        p++;
    }
    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9') {
            div *= 10.0f;
            frac += (float)(*p - '0') / div;
            p++;
        }
    }
    *out = sgn * (val + frac);
    return p;
}

/* 解析 `t<deg> d<sec>`。★ 2026-10-24 重写: 允许
     · 任意顺序: `t180 d2` / `d2 t180`
     · 大小写混用: `T180 D2`
     · 分隔符可省/可为空格或 = 或 :  —— `t180d2` `t=180 d:2` `T180 D2`
   返回位掩码(见 CMD_HAS_*) */
#define CMD_HAS_T   0x01U
#define CMD_HAS_D   0x02U

static uint8_t Cmd_ParseTimed(const char *buf, float *tgt, float *dur)
{
    const char *p = buf;
    uint8_t flags = 0U;

    *tgt = 0.0f;
    *dur = 0.0f;
    while (*p != '\0') {
        char c = *p;

        if (c == 't' || c == 'T' || c == 'd' || c == 'D') {
            const char *q = p + 1;
            const char *q0;
            float v = 0.0f;

            /* 跳过分隔符: t=180 / t:180 / t 180 都能认 */
            while ((*q == ' ') || (*q == '=') || (*q == ':')) { q++; }
            q0 = q;
            if (*q == '+' || *q == '-') { q++; }
            if ((*q >= '0' && *q <= '9') || *q == '.') {
                q = Cmd_Num(q0, &v);
                if (c == 't' || c == 'T') {
                    *tgt = v;
                    flags |= CMD_HAS_T;
                } else {
                    *dur = v;
                    flags |= CMD_HAS_D;
                }
                p = q - 1;              /* 循环末尾统一 p++ */
            }
        }
        p++;
    }
    return flags;
}

/* 命令缓冲超时: 原来按了 't' 却忘了回车, 之后所有单键都会被吞进缓冲
   (用户感受就是"按键都不管用了"), 只能靠回车才能恢复。现在 3s 没继续输入就丢。 */
#define CMD_TIMEOUT_MS   3000U
static uint32_t s_cmd_last_ms = 0U;

/* 把一条定时命令真正执行掉(见下面的 App_FeedCommand)
   ★ 2026-10-24: 核心需求 —— **D 做不到就只执行 T**:
     给的 d 不可用(没给 / 超范围) ⇒ 用当前「速度档」自动算时长, 目标照样执行。 */
static void App_ExecTimed(float tgt, uint8_t has_d, float dur)
{
    float now_deg = FOC_App_GetPos(s_cur);
    float de      = tgt - now_deg;
    float T;

    if (has_d && (dur > 0.0f) && (dur <= 60.0f)) {
        LOGD("[CMD] timed: t%.1f d%.2f (now=%.1f dist=%.1f)\r\n",
             tgt, dur, now_deg, de);
        FOC_App_SetTimedTarget(s_cur, tgt, dur);
        AutoStartIfIdle();
        return;
    }
    if (has_d) {
        LOGD("[CMD] d%.2f unusable (valid 0.05~60s) -> use speed band %.0f deg/s\r\n",
             dur, FOC_App_GetSpeed());
    }

    T = FOC_App_EstimateTime(de, 0.0f);
    if (T <= 0.0f) {
        LOGD("[CMD] already at %.1fdeg (dist=%.2f) -> hold\r\n", tgt, de);
        FOC_App_SetPosTarget(s_cur, tgt);
        AutoStartIfIdle();
        return;
    }
    LOGD("[CMD] t%.1f -> dist=%.1f | speed %.0f deg/s -> T=%.2fs\r\n",
         tgt, de, FOC_App_GetSpeed(), T);
    FOC_App_SetTimedTarget(s_cur, tgt, T);
    AutoStartIfIdle();
}

/* 把字符喂给命令缓冲。返回 1 = 已消费(不再走单键处理) */
static uint8_t App_FeedCommand(char ch)
{
    uint32_t now = BSP_Time_Ms();

    /* ★ 超时丢弃 */
    if (s_cmd_pending && ((now - s_cmd_last_ms) > CMD_TIMEOUT_MS)) {
        LOGD("[CMD] command timeout -> dropped\r\n");
        s_cmd_pending = 0U;
        s_cmd_len     = 0U;
        s_cmd_buf[0]  = '\0';
    }

    if (!s_cmd_pending && !s_hall_verify && (ch == 't' || ch == 'T')) {
        s_cmd_pending = 1U;
        s_cmd_len     = 0U;
        s_cmd_buf[0]  = '\0';
    }
    if (!s_cmd_pending) {
        return 0U;
    }
    s_cmd_last_ms = now;

    if (ch == '\r' || ch == '\n') {
        float tgt = 0.0f, dur = 0.0f;
        uint8_t f;
        uint8_t was_len = s_cmd_len;
        char    was_0   = s_cmd_buf[0];

        f = Cmd_ParseTimed(s_cmd_buf, &tgt, &dur);

        s_cmd_pending = 0U;
        s_cmd_len     = 0U;
        s_cmd_buf[0]  = '\0';

        if ((f & CMD_HAS_T) != 0U) {
            App_ExecTimed(tgt, (uint8_t)(((f & CMD_HAS_D) != 0U) ? 1U : 0U), dur);
        } else if ((f & CMD_HAS_D) != 0U) {
            LOGD("[CMD] only d%.2f given, missing t<deg> -> ignored\r\n", dur);
        } else if ((was_len == 1U) && ((was_0 == 't') || (was_0 == 'T'))) {
            /* 只按 't' + 回车 = 原来的"停止开环测试"语义 */
            if (FOC_App_IsOpenLoopActive(s_cur)) {
                FOC_App_StopOpenLoopTest(s_cur, "key T");
            } else {
                LOGD("[CMD] no open-loop test running\n");
            }
        } else if (was_len != 0U) {
            LOGD("[CMD] unknown command (use: t<deg> [d<sec>] + Enter)\r\n");
        }
        return 1U;
    }
    if ((ch == 8 || ch == 127) && s_cmd_len > 0U) {   /* 退格 */
        s_cmd_buf[--s_cmd_len] = '\0';
        return 1U;
    }
    if (ch >= 32 && ch < 127 && s_cmd_len < (uint8_t)(sizeof(s_cmd_buf) - 1U)) {
        s_cmd_buf[s_cmd_len++] = ch;
        s_cmd_buf[s_cmd_len]   = '\0';
    }
    return 1U;
}

/* ==========================================================================
 * 6) 单键处理(每个键一个分支, 保持"一键一功能")
 * ========================================================================== */
static void App_HandleKey(int ch)
{
    if (s_hall_verify) {
        if (ch == 'q' || ch == 'Q') {
            HallVerify_Exit();
        }
        return;                      /* 验证模式下只认 'q' */
    }

    if (ch == 'c' || ch == 'C') {
        HallVerify_Enter();
    } else if (ch == 'x' || ch == 'X') {
        /* ★ 双电机: 切换键盘命令/日志/VOFA 波形的目标电机 */
        FOC_AppSnap_t s;

        if (s_hall_verify) {
            HallVerify_Exit();
        }
        s_sel = (uint8_t)((s_sel + 1U) % CFG_MOTOR_NUM);
        s_cur = s_sel;
        FOC_App_GetSnap(s_cur, &s);
        LOGD("[CMD] selected M%u (st=%d flt=%d Pos=%.2f)\r\n",
             (unsigned)(s_sel + 1U), (int)s.state, (int)s.fault, s.mech_deg);
    } else if (ch == 'v' || ch == 'V') {
        /* 详细日志开关: 默认 500ms/条(不动) / 100ms/条(在动), v 切 25ms/条 */
        s_log_verbose = s_log_verbose ? 0U : 1U;
        LOGD("[CMD] verbose log %s (%ums/line)\r\n",
             s_log_verbose ? "ON" : "OFF",
             (unsigned)(s_log_verbose ? CFG_LOG_VERBOSE_MS : CFG_LOG_IDLE_MS));
    } else if (ch == 'w' || ch == 'W') {
        /* VOFA 波形输出开关 */
        VOFA_SetEnable(VOFA_GetEnable() ? 0U : 1U);
        LOGD("[CMD] VOFA wave %s (frames=%lu drops=%lu)\r\n",
             VOFA_GetEnable() ? "ON" : "OFF",
             (unsigned long)VOFA_GetFrameCount(),
             (unsigned long)VOFA_GetDropCount());
    } else if (ch == 'D') {
        /* 只认大写 'D': 小写 d 与命令 `t180 d2` 里的 d 同字, 误触发会把整个
           方向翻反(实测 ALIGN 偏移从 156.1° 变 203.9°, 之后全部失控)。 */
        FOC_AppSnap_t s;

        FOC_App_FlipHallDir(s_cur);
        FOC_App_GetSnap(s_cur, &s);
        LOGD("[CMD] dir_rev -> %d (torque=%d)\n",
             (int)s.hall_dir_rev, (int)s.torque_dir);
    } else if (ch == 's' || ch == 'S') {
        FOC_App_StartOpenLoopTest(s_cur, CFG_OL_TEST_HZ, CFG_OL_TEST_AMP_A,
                                  CFG_OL_TEST_MS);
    } else if (ch == 't' || ch == 'T') {
        if (FOC_App_IsOpenLoopActive(s_cur)) {
            FOC_App_StopOpenLoopTest(s_cur, "key T");
        } else {
            LOGD("[CMD] no open-loop test running\n");
        }
    } else if (ch == 'y' || ch == 'Y') {
        FOC_AppSnap_t s;

        FOC_App_FlipTorqueDir(s_cur);
        FOC_App_GetSnap(s_cur, &s);
        LOGD("[CMD] torque_dir -> %d (dir=%d)\n",
             (int)s.torque_dir, (int)s.hall_dir_rev);
    } else if (ch == 'o' || ch == 'O') {
        FOC_App_StartManualTest(s_cur);
    } else if (ch == 'u' || ch == 'U') {
        FOC_App_ManualAdjust(s_cur, +0.01f, 0.0f);
    } else if (ch == 'i' || ch == 'I') {
        FOC_App_ManualAdjust(s_cur, -0.01f, 0.0f);
    } else if (ch == 'n' || ch == 'N') {
        FOC_App_ManualAdjust(s_cur, +0.05f, 0.0f);
    } else if (ch == 'm' || ch == 'M') {
        FOC_App_ManualAdjust(s_cur, -0.05f, 0.0f);
    } else if (ch == 'h' || ch == 'H') {
        FOC_App_ManualAdjust(s_cur, 0.0f, +1.0f);
    } else if (ch == 'l' || ch == 'L') {
        FOC_App_ManualAdjust(s_cur, 0.0f, -1.0f);
    } else if (ch == 'p' || ch == 'P') {
        FOC_App_StartPwmSmokeTest(s_cur);    /* 三相 50%, 不转, 按 t 停 */
    } else if (ch == 'f' || ch == 'F') {
        FOC_App_FlipOpenLoopDir(s_cur);
    } else if (ch == 'r' || ch == 'R') {
        /* 清故障 + 重新 ALIGN。单独按 'r' = "原地重新对齐并保持"(目标清零) */
        FOC_App_ClearFaultAndAlign(s_cur, 1U);
        LOGD("[CMD] fault cleared -> ALIGN (target reset to hold)\n");
    } else if (ch == 'z' || ch == 'Z') {
        FOC_App_SetTimedTarget(s_cur, 0.0f, FOC_POS_DEFAULT_TM_S);
        LOGD("[CMD] Zero position\n");
        AutoStartIfIdle();
    } else if (ch == 'A') {
        /* ★ 2026-10-24 到位静音(PWM 关断)开关 —— 用来判定静止啸叫是不是
           PWM 载波引起的。只认大写 'A', 避免 RTT 乱码里的小写 a 误触发
           (与 'D' 的教训一致)。 */
        FOC_App_SetPwmIdleOff(s_sel, FOC_App_GetPwmIdleOff(s_sel) ? 0U : 1U);
        LOGD("[CMD] M%u PWM idle-off %s (silent hold at target)\r\n",
             (unsigned)(s_sel + 1U),
             FOC_App_GetPwmIdleOff(s_sel) ? "ON" : "OFF");
    } else if (ch == 'j' || ch == 'J') {
        FOC_App_SetTorqueProbe(s_cur, +2.5f, 600);   /* +Iq 探针 */
    } else if (ch == 'k' || ch == 'K') {
        FOC_App_SetTorqueProbe(s_cur, -2.5f, 600);   /* -Iq 探针 */
    } else if (ch == ']') {
        FOC_App_SetTorque(FOC_App_GetTorque() + 0.1f);
        LOGD("[CMD] torque band -> %.2fA (%.2f~%.2f) | drive=%.2f trim=%.2f damp=%.2f kick=%.2f\r\n",
             FOC_App_GetTorque(),
             (double)FOC_APP_TORQUE_MIN_A, (double)FOC_APP_TORQUE_MAX_A,
             FOC_App_GetIqLimitDrive(), FOC_App_GetIqLimitTrim(),
             FOC_App_GetIqLimitDamp(), FOC_App_GetIqLimitKick());
    } else if (ch == '[') {
        FOC_App_SetTorque(FOC_App_GetTorque() - 0.1f);
        LOGD("[CMD] torque band -> %.2fA | drive=%.2f trim=%.2f damp=%.2f kick=%.2f\r\n",
             FOC_App_GetTorque(),
             FOC_App_GetIqLimitDrive(), FOC_App_GetIqLimitTrim(),
             FOC_App_GetIqLimitDamp(), FOC_App_GetIqLimitKick());
    } else if (ch == '}') {
        FOC_App_SetSpeed(FOC_App_GetSpeed() + 20.0f);
        LOGD("[CMD] speed band -> %.0f deg/s\r\n", FOC_App_GetSpeed());
    } else if (ch == '{') {
        /* ★ 2026-10-25 原 'E' 精度模式键已删除。
           理由(实测, tag `20k A2c`): 把 arrive_tol 从 6° 收到 1° 后一切
           限幅都按预期跟进了(日志可见 hl=0, 死区已释放), 但转子就是不动:
             齿槽周期 15°, 稳定平衡点在 73.34°, 目标 70° 落在两齿槽之间的
             **斜坡**上; 要把它按在那里需要持续输出 ≈1.9A 对抗齿槽弹簧,
             而近目标可用电流只有 POS_INTEG_MAX_A=0.8A / POS_SOFT_IQ_A=1.30A
             ⇒ 顶不动, Iqref 恒为 0, 打 `[POS] BLOCKED?`。
           若强行放开这些限幅, 73.34 <-> 55.65 的粘滞-滑移极限环会立刻
           回来(= T70 振动, A2c 刚修好)。
           ⇒ 这是机构物理上限, 不是软件参数问题: **定位精度 = 一个齿槽内
           的残差(实测 1.8~3.4°)**。上层必须用 FOC_App_GetPos() 读实际位置,
           不能假设它等于目标。要做 ±1° 只能换编码器。 */
        FOC_App_SetSpeed(FOC_App_GetSpeed() - 20.0f);
        LOGD("[CMD] speed band -> %.0f deg/s\r\n", FOC_App_GetSpeed());
    } else if (ch == '>' || ch == '<') {
        /* ★ 2026-12-06i 运行时调参(免烧录): 逼近段阻尼倍率 */
        FOC_App_SetApproachDampMult(FOC_App_GetApproachDampMult()
                                    + ((ch == '>') ? 0.25f : -0.25f));
        LOGD("[CMD] M%u appr damp -> %.2fx\r\n", (unsigned)(s_sel + 1U),
             (double)FOC_App_GetApproachDampMult());
    } else if (ch == '.' || ch == ',') {
        /* 逼近段"只破一格"驱动侧上限 */
        FOC_App_SetApproachIqMax(FOC_App_GetApproachIqMax()
                                 + ((ch == '.') ? 0.05f : -0.05f));
        LOGD("[CMD] M%u appr iq cap -> %.2fA\r\n", (unsigned)(s_sel + 1U),
             (double)FOC_App_GetApproachIqMax());
    } else if (ch == ':' || ch == ';') {
        /* 收尾踢驱动侧上限 */
        FOC_App_SetTailIqMax(FOC_App_GetTailIqMax()
                             + ((ch == ':') ? 0.05f : -0.05f));
        LOGD("[CMD] M%u tail kick cap -> %.2fA\r\n", (unsigned)(s_sel + 1U),
             (double)FOC_App_GetTailIqMax());
    } else if (ch == '+' || ch == '-') {
        /* 逼近段限流的误差门限(35° 时 30° 的滞后也能夹住, 见 2026-12-06j) */
        FOC_App_SetApproachGuardDeg(FOC_App_GetApproachGuardDeg()
                                    + ((ch == '+') ? 5.0f : -5.0f));
        LOGD("[CMD] M%u appr guard -> %.0fdeg\r\n", (unsigned)(s_sel + 1U),
             (double)FOC_App_GetApproachGuardDeg());
    } else if (ch >= '0' && ch <= '9') {
        /* 数字键 = 45°×n。
           ★★★ cal20 (2026-10-18) —— **一律走定时轨迹**。
           原来 `|de| > 360.5°` 就退回 `SetPosTarget`(老的单扇区爬行律,
           Iqref 在 ±2.5A 之间打摆)。而转子在 360° 附近几乎总是停在
           360.6~361.6°(超调), 于是按 `0` 时 de = -361.x° **必然** > 360.5
           ⇒ 每次都掉进老律 —— 这就是"输入 0 转动不平滑"的唯一原因。
           日志铁证(好几个版本都一样):
             [CMD] Set target 0.0deg | now=360.65 err=-360.65 -> moving
           上面**没有 [TM] 行** ⇒ 轨迹根本没启动。
           SetTimedTarget 自己会处理 D<1°(already at target) 与 T 太短的情况,
           所以不需要这个门。 */
        float target = (float)(ch - '0') * 45.0f;
        float now_deg = FOC_App_GetPos(s_cur);
        float de = target - now_deg;
        /* ★ cal20: 时间按行程比例给, 让"巡航速度"大致恒定, 而不是固定 1.5s
           (固定 1.5s 时 360° 只有 416°/s、45° 只有 38°/s, 都在齿槽"一顿一顿"
            的区间; 速度越慢越一顿)。分档参考:
              |de|=360° ⇒ 1.00s ⇒ v≈632°/s    ← 用户实测"平滑很多"
              |de|= 90° ⇒ 0.35s ⇒ v≈410°/s
              |de|= 45° ⇒ 0.35s ⇒ v≈250°/s
           短行程到不了高速是"4 段轨迹 + 加速度上限 8000°/s²"的物理限制,
           不是参数能解决的(要根治只能加齿槽补偿表或换磁编码器)。 */
        {
            float dur = fabsf(de) / 360.0f;
            if (dur < 0.35f) dur = 0.35f;
            if (dur > FOC_POS_DEFAULT_TM_S) dur = FOC_POS_DEFAULT_TM_S;
            FOC_App_SetTimedTarget(s_cur, target, dur);
        }
        /* 把按键那一瞬的位置/误差一起打出来: 反复出现的"按了没动"多数是
           "本来就在容差内"(位置环在 |err|<容差 时故意撤力矩)。 */
        {
            FOC_AppSnap_t s;
            FOC_App_GetSnap(s_cur, &s);
            LOGD("[CMD] Set target %.1fdeg | now=%.2f err=%.2f -> %s\r\n",
                 target, now_deg, de,
                 (fabsf(de) < s.arrive_tol_deg)
                     ? "ALREADY at target (no motion)" : "moving");
        }
        AutoStartIfIdle();
    }
}

/* ==========================================================================
 * 7) 按键扫描(RTT 键盘) —— 每个字符先回显, 再交给命令缓冲/单键处理
 * ========================================================================== */
static void App_PollKeys(void)
{
    int ch;

    while ((ch = SEGGER_RTT_GetKey()) >= 0) {
        FOC_AppSnap_t s;

        /* 每个收到的字符都回显: 一眼分清"主机没把键送进来"和"收到但控制没动" */
        FOC_App_GetSnap(s_cur, &s);
        LOGD("[KEY] '%c' (0x%02X) M%u st=%d flt=%d\r\n",
             (ch >= 32 && ch < 127) ? ch : '.', (unsigned)ch,
             (unsigned)(s_sel + 1U), (int)s.state, (int)s.fault);

        if (App_FeedCommand((char)ch)) {
            continue;
        }
        App_HandleKey(ch);
    }
}

/* ==========================================================================
 * 8) 低频日志: [ADCR] / [MAN] / [OL]
 * ========================================================================== */
static void App_ReportSlow(uint32_t now)
{
    uint16_t ru = 0U, rv = 0U, rw = 0U;
    const uint8_t mot = s_cur;
    const FOC_Config_t *cfg = FOC_App_GetConfig(mot);
    FOC_AppSnap_t s;

    /* ⚠ 必须每次进来都取一次最新原始码: [MAN]/[OL] 两条日志也要用它。 */
    BSP_ADC_GetCurrentRaw(mot, &ru, &rv, &rw);
    FOC_App_GetSnap(mot, &s);

    /* ---- ADC 原始值诊断 ---- */
    if ((now - s_last_adcr_ms[mot]) >= (s_log_verbose ? 1000U : CFG_LOG_ADC_MS)) {
        float vbus_v = BSP_ADC_ReadVbusVolts();
        s_last_adcr_ms[mot] = now;

        if (vbus_v >= 0.0f) {
            FOC_App_SetBusVolts(mot, vbus_v);
        }
        {
            uint8_t  po_now = s.pwm_idle_off;
            uint16_t eo_u = (po_now != 0U) ? s_offo_u[mot] : s_off_u[mot];
            uint16_t eo_v = (po_now != 0U) ? s_offo_v[mot] : s_off_v[mot];
            uint16_t eo_w = (po_now != 0U) ? s_offo_w[mot] : s_off_w[mot];
            /* ★ 2026-10-25 A2e: 打**当前生效**的那套零点（见 s_offo_* 说明）。 */
            LOGD("[ADCR] M%u fw=%s ph=0x%02X vbraw=%u vb=%.1fV | cntU=%u cntV=%u cntW=%u | offU=%u offV=%u offW=%u po=%u | Iu=%.2f Iv=%.2f Iw=%.2f | shunt=%.4f gain=%.1f\r\n",
                 (unsigned)(mot + 1U), FW_BUILD_TAG, (unsigned)s_meas_phases[mot],
                 (unsigned)BSP_ADC_GetVbusRaw(), vbus_v,
                 (unsigned)ru, (unsigned)rv, (unsigned)rw,
                 (unsigned)eo_u, (unsigned)eo_v, (unsigned)eo_w, (unsigned)po_now,
                 s.iu, s.iv, s.iw,
                 (cfg != 0) ? cfg->shunt_r : 0.0f,
                 (cfg != 0) ? cfg->op_gain : 0.0f);
        }

        /* 负载下母线塌陷是"电流环顶到限幅也拉不到目标"的头号嫌疑 */
        if (vbus_v >= 0.0f && vbus_v < 8.0f && s.state != FOC_STATE_IDLE) {
            LOGW("[VBUS] M%u LOW %.1fV while driving (raw=%u) - supply current-limit / sag?!\r\n",
                 (unsigned)(mot + 1U), vbus_v, (unsigned)BSP_ADC_GetVbusRaw());
        }
    }

    /* ---- 手动开环日志(200ms) ---- */
    if (s.ol_active && s.ol_manual && (now - s_last_ol_ms[mot]) >= 200U) {
        s_last_ol_ms[mot] = now;
        LOGD("[MAN] M%u st=%d v=%.4f Vll=%.2fV f=%.1fHz dir=%+d th=%6.1f | |I|=%.2f (Iu=%+.2f Iv=%+.2f Iw=%+.2f) raw=%u/%u/%u | du=%.3f dv=%.3f dw=%.3f | vb=%.1fV\r\n",
             (unsigned)(mot + 1U), (int)s.state, s.ol_man_v,
             1.7320508f * s.ol_man_v * s.vbus,
             s.ol_man_hz, (int)s.ol_dir,
             s.ol_theta_deg, s.ol_i_meas,
             s.iu, s.iv, s.iw,
             (unsigned)ru, (unsigned)rv, (unsigned)rw,
             s.du, s.dv, s.dw,
             s.vbus);
    }

    /* ---- 自动开环测试日志(200ms) ---- */
    if (s.ol_active && !s.ol_manual && (now - s_last_ol_ms[mot]) >= 200U) {
        s_last_ol_ms[mot] = now;
        LOGD("[OL] M%u t=%.2fs ph=%d dir=%+d th=%6.1f v=%.4f Vll=%.2fV | |I|=%.2f (Iu=%+.2f Iv=%+.2f Iw=%+.2f) raw=%u/%u/%u | du=%.3f dv=%.3f dw=%.3f | vb=%.1fV\r\n",
             (unsigned)(mot + 1U),
             (cfg != 0) ? ((float)s.ol_tick / cfg->pwm_freq) : 0.0f,
             (int)s.ol_phase, (int)s.ol_dir,
             s.ol_theta_deg, s.ol_v_amp,
             1.7320508f * s.ol_v_amp * s.vbus,
             s.ol_i_meas,
             s.iu, s.iv, s.iw,
             (unsigned)ru, (unsigned)rv, (unsigned)rw,
             s.du, s.dv, s.dw,
             s.vbus);
    }
}

/* ==========================================================================
 * 9) 主状态日志: [MAIN](按变化节流) + [ANG]
 * ========================================================================== */
static void App_ReportMain(uint32_t now)
{
    uint32_t print_ms;
    const uint8_t mot = s_cur;
    FOC_AppSnap_t s;
    float    mech;
    uint8_t  hh;
    float    tgt;
    uint8_t  moving;

    FOC_App_GetSnap(mot, &s);
    mech = s.mech_deg;
    hh   = s.sector;
    tgt  = s.target_deg;
    moving = (fabsf(mech - s_last_mech[mot]) > 0.02f) ||
             (hh != s_last_hall[mot]) ||
             (fabsf(tgt - s_last_tgt[mot]) > 0.001f);

    /* 按"内容有没有变"定节拍: 变了 100ms, 完全不动 500ms, 详细模式 25ms。
       原来"err 超差就 25ms 一条"会在堵转时每秒 40 条把 RTT 上行缓冲打满,
       NO_BLOCK_SKIP 会直接丢日志(连 [CMD]/[KEY] 回显都丢)。 */
    print_ms = s_log_verbose ? CFG_LOG_VERBOSE_MS
                             : (moving ? CFG_LOG_MOVING_MS : CFG_LOG_IDLE_MS);
    s_last_mech[mot] = mech;
    s_last_hall[mot] = hh;
    s_last_tgt[mot]  = tgt;

    if ((now - s_last_main_ms[mot]) >= print_ms) {
        const FOC_Config_t *cfg = FOC_App_GetConfig(mot);

        s_last_main_ms[mot] = now;
        LOGD("[MAIN] M%u t=%lums st=%d flt=%d fc=0x%04X h=%d arr=%d Pos=%.2f Tgt=%.2f err=%.2f th=%.1f Id=%.2f Iq=%.2f Iqref=%.2f vd=%.3f vq=%.3f du=%.3f spd=%.0f fb=%.0f Ipos=%.2f vsp=%.0f | ob=%.0f vp=%.0f adv=%.2f dte=%.0f | mv=%d jp=%u vs=%.0f | hl=%d gv=%d bh=%d cr=%u tm=%u sl=%u ps=%u | tv=%.1f ff=%.2f tr=%.2f vob=%.0f po=%d\r\n",
             (unsigned)(mot + 1U), (unsigned long)now,
             s.state, s.fault, (unsigned)s.fault_code,
             (int)s.hall_state,
             (int)s.arrived,
             mech, tgt, s.pos_err_deg,
             s.elec_theta_deg,          /* 电流矢量用的电角度 */
             s.id,
             s.iq,
             s.iq_ref_applied,          /* 实际施加值(已乘 torque_dir) */
             s.vd,
             s.vq,
             s.du,
             s.spd_ref_erpm,
             s.spd_erpm,
             s.pos_integ_a,
             s.pos_erpm,
             s.erpm,
             s.velpos_erpm,
             s.adv_deg,
             (cfg != 0) ? ((float)(s.tick - s.hall_edge_tick) / (cfg->pwm_freq / 1000.0f))
                        : 0.0f,
             (int)s.move,
             (unsigned)s.jump_cnt,
             s.velwin_erpm,
             (int)s.hold,
             (int)s.give,
             (int)s.block,
             (unsigned)s.hop_cnt,
             (unsigned)s.timed_phase,
             (unsigned)s.settle,
             (unsigned)s.pos_sub,
             s.td_verr, s.td_ff, s.td_trim, s.td_vobs,
             (int)s.pwm_idle_off);
    }

    /* ---- [ANG] 10ms(INFO 级, 默认不打印; 要看把 log.h 的等级调到 INFO) ---- */
    if ((now - s_last_ang_ms[mot]) >= 10U) {
        if (s.state == FOC_STATE_ALIGN ||
            s.state == FOC_STATE_STARTUP ||
            s.state == FOC_STATE_CURRENT_LOOP ||
            s.state == FOC_STATE_SPEED_LOOP ||
            s.state == FOC_STATE_POSITION_LOOP) {
            s_last_ang_ms[mot] = now;
            LOGI("[ANG] %u,%u,%d,%d,%d,%.2f,%.4f,%.1f\r\n",
                 (unsigned)s_log_seq++,
                 (unsigned)(mot + 1U),
                 (int)s.state,
                 (int)s.hall_state,
                 (int)s.synced,
                 s.elec_theta_deg,
                 mech,
                 s.erpm);
        }
    }
}

/* ==========================================================================
 * 10) ISR 钩子
 * ========================================================================== */

/* 20kHz: 三相电流到齐 ⇒ 换算电流 → 传感器轮询 → 控制环
   ★ 双电机: 由 bsp 的 ADC 注入完成回调按 mot 分别调用; 中断里**不碰** s_cur/
   s_sel(主循环随时会改), 也不持有任何 FOC_Control_t 指针。 */
void App_OnCurrentSample(uint8_t mot)
{
    uint16_t ru = 0U, rv = 0U, rw = 0U;
    uint8_t ph;

    if (mot >= CFG_MOTOR_NUM) { return; }
    ph = s_meas_phases[mot];

    BSP_ADC_GetCurrentRaw(mot, &ru, &rv, &rw);

    if (s_off_ok[mot]) {
        /* ★ 2026-10-24: 把 vref/((res-1)*scale)*sign 折成一个常数(s_amp_per_lsb 在
           App_Init 里算好), 中断里只乘一次。 */
        const float k = s_amp_per_lsb[mot];

        float ou = (float)s_off_u[mot];
        float ov = (float)s_off_v[mot];
        float ow = (float)s_off_w[mot];

        /* ★★ 2026-10-25 A2e: 六路全关(idle-off)期间用第二套零点, 并让它自适应。
           原因见 s_offo_* 的注释: 标定态是"下管全通", idle-off 是"六路全关",
           运放共模不同 ⇒ 静止时读出 ~0.6A 假矢量。全关断时电机里没有电流,
           所以可以放心把零点跟踪到当前读数(一阶低通, tau = 128 拍 = 6.4ms)。 */
        if (FOC_App_GetPwmIdleOffActive(mot) != 0U) {
            s_ofq_u[mot] += ((((int32_t)ru) << 8) - s_ofq_u[mot]) >> 7;
            s_ofq_v[mot] += ((((int32_t)rv) << 8) - s_ofq_v[mot]) >> 7;
            s_ofq_w[mot] += ((((int32_t)rw) << 8) - s_ofq_w[mot]) >> 7;
            s_offo_u[mot] = (uint16_t)(s_ofq_u[mot] >> 8);
            s_offo_v[mot] = (uint16_t)(s_ofq_v[mot] >> 8);
            s_offo_w[mot] = (uint16_t)(s_ofq_w[mot] >> 8);
            ou = (float)s_offo_u[mot];
            ov = (float)s_offo_v[mot];
            ow = (float)s_offo_w[mot];
        }

        /* 未实测的那一路: raw 与零点都恒为 0 ⇒ 先算成 0, 下面再按基尔霍夫补上 */
        float iu = ((float)ru - ou) * k;
        float iv = ((float)rv - ov) * k;
        float iw = ((float)rw - ow) * k;

        if (ph == CFG_MEAS_PHASES_B) {
            iu = -(iv + iw);          /* 电机 B 测 V/W ⇒ 推 U */
        } else if (ph == CFG_MEAS_PHASES_A) {
            iw = -(iu + iv);          /* 电机 A 测 U/V ⇒ 推 W */
        } else {
            iv = -(iu + iw);
        }

        /* 三相和恒为 0(基尔霍夫不变量) */
        FOC_App_SetPhaseCurrents(mot, iu, iv, iw);
    }

    if (s_foc_loop_en[mot]) {
        /* 传感器轮询 + 控制环(门面内部做 g_sensor.Poll + FOC_Control_Run) */
        FOC_App_Run(mot, 1.0f / CFG_CTRL_FREQ_HZ);
    }
}

/* ==========================================================================
 * VOFA 显示用一阶低通 —— ★ 只影响波形, 不参与控制 ★
 *
 * 为什么加:
 *   送出去的是 20kHz 控制环里的**瞬时值**, 而 ADC 每个 PWM 周期只在
 *   CCR4=98.85%*ARR 这一固定相位采一次, 采到的是相电流纹波的某个瞬时点,
 *   不是平均电流。本机 L=0.31mH / 23.8V / 20kHz 下纹波
 *       ΔIpp ≈ Vdc*D(1-D)*T/L ≈ 0.96A  (±0.5A)
 *   ⇒ 画出来就是 ±0.3~0.5A 的一层毛刺。
 *
 * τ 取 2ms (转折 79.6Hz) 的取舍:
 *   · 500Hz 处衰减 6.4 倍, 1kHz(Nyquist) 处衰减 12.6 倍 ⇒ 吃掉纹波/采样毛刺
 *   · 10Hz 附近几乎不衰减 ⇒ **不会掩盖 trim 的 ±1.5A 摆动**
 *   这样两层(纹波 vs 位置台阶引起的指令尖峰)仍然能分开看。
 *   想恢复原样(直送瞬时值): 把 VOFA_LPF_TAU_MS 改成 0.0f。
 * ========================================================================== */
#define VOFA_LPF_TAU_MS   2.0f      /* 0.0f = 关闭滤波; 5.0f = 更平滑但拖尾 */
#define VOFA_TICK_MS      1.0f      /* TIM6 节拍 = 1kHz */

/* ★ 2026-11-02 A2g-W2: 改成"诊断帧"(默认)。
 *
 * 为什么改 —— A2g-W1 加了 τ=2ms 低通, 实测波形**一点没变**。原因很清楚:
 *   τ=2ms 的转折是 79.6Hz, 只能砍 ≥500Hz 的东西; 而日志里的尖峰是
 *   **2.5~5Hz、±1.2~1.5A 的真实电流**(见 [MAIN] 的 tr=Iqref+0.35, tr≈0.04*tv),
 *   正好落在通带里 ⇒ 滤波器按设计就碰不到它。
 *
 * 所以这一版不再猜, 而是把四个关键量摆到同一帧上, 一眼分开:
 *   ch1 = Iu 原始(20kHz 瞬时值, 不滤波)
 *   ch2 = Iu 一阶低通(τ=2ms)
 *        ⇒ ch1 与 ch2 **重合** = 尖峰是真电流; ch2 明显更平 = 尖峰是噪声
 *   ch3 = Iqref 实际施加值(A)
 *        ⇒ 尖峰在这里也出现 ⇒ 是控制指令在跳, 与采样无关
 *   ch4 = vsp 位置环速度(机械 °/s)
 *        ⇒ 塌到 0 的时刻就是 trim 顶起来的时刻
 *   ch5 = Pos 机械角度(°)
 *
 * 要回到"三相电流 + 速度 + 位置"的老帧: 把 VOFA_FRAME_DIAG 改成 0。
 * ========================================================================== */
#define VOFA_FRAME_DIAG   1         /* 1 = 诊断帧(推荐); 0 = 老的三相电流帧 */

/* 1kHz: VOFA 波形一帧(只送"当前选中的电机", 用 'x' 切换) */
void App_OnWaveTick(void)
{
    static float   s_viu = 0.0f;
    static uint8_t s_vfirst = 1U;
    /* ★ 中断里不碰 s_cur 宏上下文, 也不持有实例指针; 只取一份快照 */
    FOC_AppSnap_t s;
    const uint8_t mot = s_sel;

    if (VOFA_GetEnable() == 0U) {
        s_vfirst = 1U;      /* 关掉再打开时从当前值重新起步, 不从旧值拖尾 */
        return;
    }

    FOC_App_GetSnap(mot, &s);
    {
        float iu = s.iu;
        float iv = s.iv;
        float iw = s.iw;
        /* eRPM → 机械°/s 的换算按**本台电机**的极对数(两台可不同型号) */
        const FOC_Config_t *cfgv = FOC_App_GetConfig(mot);
        float deg_s_per_erpm = (cfgv != 0)
                             ? CFG_MECH_DEG_S_PER_ERPM_PP(cfgv->pole_pairs)
                             : CFG_MECH_DEG_S_PER_ERPM;

        /* U 相一阶低通(只用来看 ch1 与 ch2 的差, 不参与任何控制) */
        if (s_vfirst != 0U) {
            s_viu = iu;     /* 首帧直接对齐, 避免从上电的 0 慢慢爬上来 */
            s_vfirst = 0U;
        } else if (VOFA_LPF_TAU_MS > 0.0f) {
            const float a = VOFA_TICK_MS / (VOFA_LPF_TAU_MS + VOFA_TICK_MS);
            s_viu += (iu - s_viu) * a;
        } else {
            s_viu = iu;     /* 滤波关闭: 直送瞬时值 */
        }

#if (VOFA_FRAME_DIAG != 0)
        (void)iv;
        (void)iw;
        VOFA_Send5(iu,                                   /* ch1 原始  */
                   s_viu,                                /* ch2 滤波  */
                   s.iq_ref_applied,                     /* ch3 指令 */
                   s.pos_erpm * deg_s_per_erpm,          /* ch4 vsp   */
                   s.mech_deg);                          /* ch5 Pos   */
#else
        (void)s_viu;
        VOFA_Send5(iu, iv, iw,
                   s.pos_erpm * deg_s_per_erpm,
                   s.mech_deg);
#endif
    }
}

/* ==========================================================================
 * 11) 初始化 / 主循环
 * ========================================================================== */
static void App_PrintBanner(void)
{
    LOGD("\r\n===== FOC Control System (dual motor) =====\r\n");
    LOGD("MCU: STM32G474RBT3, 170MHz (platform layer: bsp_stm32g4.c)\r\n");
    LOGD("PWM: %.0fkHz Center-Aligned, control loop: %.0fkHz, motors=%u\r\n",
         (double)(CFG_PWM_FREQ_HZ / 1000.0f), (double)(CFG_CTRL_FREQ_HZ / 1000.0f),
         (unsigned)CFG_MOTOR_NUM);
    LOGD("[FW] build %s\r\n", FW_BUILD_TAG);
    LOGD("[FW] sensor=%s\r\n", FOC_App_GetSensorName());
    LOGD("[FW] M1=TIM1/ADC1+2/OPAMP1(U1)+2(V1)/HALL PA15,PB3,PA9 | M2=TIM8/ADC4+5/OPAMP6(V2)+5(W2)/HALL PA0,PC12,PA2\r\n");
}

static void App_PrintKeys(void)
{
    FOC_AppSnap_t s;

    FOC_App_GetSnap(s_sel, &s);
    LOGD("[MAIN] FOC ready (IDLE). M%u selected. dir_rev=%d torque_dir=%d. 's'=open-loop test  'c'=manual hall verify\r\n",
         (unsigned)(s_sel + 1U), (int)s.hall_dir_rev, (int)s.torque_dir);
    LOGD("[MAIN] Keys: x=switch motor A/B (命令/日志/波形都跟着切换)\r\n");
    LOGD("[MAIN] Keys: o=MANUAL  u/i=V+/-0.01  n/m=V+/-0.05  h/l=freq +/-1Hz  f=dir  t=stop\r\n");
    LOGD("[MAIN] Keys: s=auto V/f test  p=PWM smoke test  r=re-align  D=dir_rev(cap)  y=torque\r\n");
    LOGD("[MAIN] Keys: j=+Iq pulse  k=-Iq pulse  z=target 0  0~9=digit*45deg(auto-start)  c=hall verify\r\n");
    LOGD("[MAIN] Keys: t<deg> [d<sec>] + Enter = timed move (d optional, order free)\r\n");
    LOGD("[MAIN] Keys: 0~9/z default timed move: any angle in %.1fs (ramp-to-zero)\r\n",
         (double)FOC_POS_DEFAULT_TM_S);
    LOGD("[MAIN] Keys: v=verbose log(25ms)  w=VOFA wave on/off  A=PWM idle-off @target\r\n");
    LOGD("[MAIN] Keys: ]/ [ = torque band +/-0.1A   }/ { = speed band +/-20 deg/s\r\n");
    LOGD("[MAIN] Keys: >/< = approach damp x +/-0.25   ./ , = approach iq cap +/-0.05A   :/ ; = tail kick cap +/-0.05A\r\n");
    LOGD("[MAIN] Keys: +/- = approach guard deg +/-5\r\n");
    LOGD("[MAIN] appr tunable: damp=%.2fx iq=%.2fA guard=%.0fdeg tail=%.2fA\r\n",
         (double)FOC_App_GetApproachDampMult(),
         (double)FOC_App_GetApproachIqMax(),
         (double)FOC_App_GetApproachGuardDeg(),
         (double)FOC_App_GetTailIqMax());
    LOGD("[MAIN] Band now: torque=%.2fA (max %.2f) speed=%.0f deg/s\r\n",
         FOC_App_GetTorque(), (double)FOC_APP_TORQUE_MAX_A, FOC_App_GetSpeed());
    LOGD("[ANG] idx,motor,state,hall,synced,elec_deg,mech_deg,erpm\r\n");
}

/* 开机 5s 窗口: 等 'c'(手动盘轴验证) 或 's'(立即开环测试), 超时则待机 */
static void App_BootWindow(void)
{
    uint32_t boot = BSP_Time_Ms();
    uint8_t  start_ol = 0U;

    while (!s_hall_verify && !start_ol && (BSP_Time_Ms() - boot) < 5000U) {
        int ch;
        while ((ch = SEGGER_RTT_GetKey()) >= 0) {
            if (ch == 'c' || ch == 'C')      HallVerify_Enter();
            else if (ch == 's' || ch == 'S') start_ol = 1U;
        }
        BSP_Time_DelayMs(10);
    }
    if (start_ol) {
        FOC_App_StartOpenLoopTest(s_cur, CFG_OL_TEST_HZ, CFG_OL_TEST_AMP_A,
                                  CFG_OL_TEST_MS);
    }
}

void App_Init(void)
{
    FOC_Config_t config;
    uint8_t m;

    (void)s_log_seq;      /* [ANG] 是 INFO 级(默认编译掉) ⇒ 序号可能没人用 */

    /* ---- 0) 把两个 ISR 钩子交给 bsp(打断 bsp→app 的反向依赖, 见 bsp.h) ----
       必须在启动 ADC 注入采样之前注册, 否则第一拍中断里钩子是空的。 */
    BSP_SetSampleHook(App_OnCurrentSample);
    BSP_SetWaveHook(App_OnWaveTick);

    /* ---- 1) 两台电机的控制上下文/参数(实例归 foc 层所有, 这里只装配参数) ---- */
    for (m = 0U; m < CFG_MOTOR_NUM; m++) {
        const FOC_Config_t *c;

        App_ConfigDefaults(m, &config);
        FOC_App_Attach(m, &config);

        /* 采样链路常数(原来看门狗式地在 ISR 里第一次算, 现在一次性算好) */
        c = FOC_App_GetConfig(m);
        if (c != 0) {
            const float scale_m = c->shunt_r * c->op_gain;
            const float res     = (float)c->adc_resolution;
            s_amp_per_lsb[m] = c->current_sign * c->vref / ((res - 1.0f) * scale_m);
        } else {
            s_amp_per_lsb[m] = 0.0f;
        }

        s_last_mech[m] = 1.0e9f;
        s_last_tgt[m]  = 1.0e9f;
    }
    FOC_App_Init();                 /* 力矩档/速度档(两台共用)回到默认 */

    s_cur = 0U;
    s_sel = 0U;
    App_PrintBanner();
    for (m = 0U; m < CFG_MOTOR_NUM; m++) {
        s_cur = m;
        App_PrintCalib();
    }
    s_cur = 0U;

    /* ---- 2) 功率级与采样: 先 PWM, 再注入采样, 再运放前端, 最后标定零点 ---- */
    for (m = 0U; m < CFG_MOTOR_NUM; m++) {
        BSP_PWM_Start(m);
        BSP_ADC_StartCurrentSampling(m);
        BSP_Analog_Start(m);
    }
    BSP_Time_DelayMs(50);           /* 运放上电稳定后再一起标定 */

    for (m = 0U; m < CFG_MOTOR_NUM; m++) {
        App_CalibrateOffsets(m);
    }
    for (m = 0U; m < CFG_MOTOR_NUM; m++) {
        s_foc_loop_en[m] = 1U;      /* 标定完成 ⇒ 放行该电机的 20kHz 控制环 */
    }

    /* 开机**不自动进 ALIGN**(维修阶段自动驱动桥臂会把带故障的半桥一直烧着),
       必须按键才启动: s=自动 V/f / o=手动开环 / p=PWM 烟测 */
    for (m = 0U; m < CFG_MOTOR_NUM; m++) {
        FOC_App_SetEnabled(m, 0U);
        FOC_App_SetState(m, FOC_STATE_IDLE);
    }
    App_PrintKeys();

    App_BootWindow();

    if (!s_hall_verify && !FOC_App_IsOpenLoopActive(s_cur)) {
        LOGD("[MAIN] IDLE - NOT auto-started. press 'x' to select M1/M2, then 'o'/'s'/'p'\r\n");
    }

    /* VOFA 波形输出: 标定完成后才启动, 免得标定期的乱流先刷一屏 */
    VOFA_Init();
    if (!BSP_WaveTimer_Start()) {
        LOGW("[VOFA] wave timer start failed -> no waveform output\r\n");
    } else {
        LOGD("[VOFA] wave ON: UART @ %ubps, FireWater %uch = Iu,Iu_lpf,Iqref,vsp,Pos, %uHz DMA (selected motor)\r\n",
             (unsigned)CFG_UART_BAUD, (unsigned)VOFA_CHANNELS,
             (unsigned)CFG_WAVE_RATE_HZ);
    }
}

/* ==========================================================================
 * 中断负载率报告(见 bsp.h 的 BSP_Prof_*)
 * --------------------------------------------------------------------------
 * 只走 RTT, 不上 VOFA。每秒一条。
 *   负载 = 该中断在窗口内花费的周期 / 窗口总周期。
 *   ⚠ 若 TIM6 优先级高于 ADC, 且两者相邻触发, ADC 测得的时间会包含 TIM6
 *     的耗时(保守偏大)。看"总和"是否 <100% 就能判断有没有溢出。
 * ========================================================================== */
static uint32_t App_CycToUsX100(uint32_t cyc)
{
    /* 周期数 → 1/100 微秒。 SystemCoreClock = 170000000 ⇒ 170 周期/us */
    uint32_t mhz = (uint32_t)(SystemCoreClock / 1000000U);
    if (mhz == 0U) { mhz = 170U; }
    return (uint32_t)(((unsigned long long)cyc * 100ULL) / (unsigned long long)mhz);
}

static void App_ReportProf(uint32_t now)
{
    static uint32_t s_pf_last_ms = 0U;
    static uint32_t s_pf_drop    = 0U;      /* ★ cal29: 上一窗口的 RTT 丢行数 */
    BSP_Prof_t p;

    if ((now - s_pf_last_ms) < 1000U) {
        return;
    }
    s_pf_last_ms = now;

    BSP_Prof_Take(&p);
    if ((p.win_cycles == 0U) || (p.isr_count == 0U)) {
        return;
    }
    {
        unsigned long long w   = (unsigned long long)p.win_cycles;
        uint32_t isr_pm = (uint32_t)((unsigned long long)p.isr_cycles * 10000ULL / w);
        uint32_t wav_pm = (uint32_t)((unsigned long long)p.wav_cycles * 10000ULL / w);
        uint32_t idl_pm = (isr_pm + wav_pm < 10000U) ? (10000U - isr_pm - wav_pm) : 0U;
        uint32_t clk1000 = (uint32_t)(SystemCoreClock / 1000U);
        uint32_t isr_avg = (p.isr_count != 0U) ? (p.isr_cycles / p.isr_count) : 0U;
        uint32_t wav_avg = (p.wav_count != 0U) ? (p.wav_cycles / p.wav_count) : 0U;
        uint32_t rtt_now = BSP_Log_GetRttDrop();
        uint32_t rtt_drop = rtt_now - s_pf_drop;   /* 本窗口(1s)丢掉的行数 */
        s_pf_drop = rtt_now;

        /* ★ 2026-10-24: 一拍三段拆分计时(DWT), 用来定位最坏一拍的归属
           ⚠ 上次只计 LAW, 但打印时实参顺序写成 idle→LAW, 而格式串是 LAW→idle
             ⇒ 整段数字错位(日志里出现 avg=5.10002us 这种)。此处一并纠正。 */
        FOC_AppSplitProf_t sp;
        sp.pre_avg = 0U; sp.pre_max = 0U; sp.pre_n = 0U;
        sp.ang_avg = 0U; sp.ang_max = 0U; sp.ang_n = 0U;
        sp.law_avg = 0U; sp.law_max = 0U; sp.law_n = 0U;
        sp.cur_avg = 0U; sp.cur_max = 0U; sp.cur_n = 0U;
        FOC_App_TakeSplitProf(s_sel, &sp);
        uint32_t pre_avg = App_CycToUsX100(sp.pre_avg);
        uint32_t pre_max = App_CycToUsX100(sp.pre_max);
        uint32_t ang_avg = App_CycToUsX100(sp.ang_avg);
        uint32_t ang_max = App_CycToUsX100(sp.ang_max);
        uint32_t law_avg = App_CycToUsX100(sp.law_avg);
        uint32_t law_max = App_CycToUsX100(sp.law_max);
        uint32_t cur_avg = App_CycToUsX100(sp.cur_avg);
        uint32_t cur_max = App_CycToUsX100(sp.cur_max);

        LOGD("[PROF] win=%lums | FOC@%luk n=%lu load=%lu.%02lu%% tot=%lums avg=%lu.%02luus max=%lu.%02luus"
             " | VOFA@1k n=%lu load=%lu.%02lu%% tot=%lums avg=%lu.%02luus max=%lu.%02luus"
             " | ANG n=%lu avg=%lu.%02luus max=%lu.%02luus"
             " | PRE n=%lu avg=%lu.%02luus max=%lu.%02luus"
             " | LAW n=%lu avg=%lu.%02luus max=%lu.%02luus"
             " | CUR n=%lu avg=%lu.%02luus max=%lu.%02luus"
             " | idle=%lu.%02lu%% | rttdrop=%lu rttbad=%lu\r\n",
             (unsigned long)(p.win_cycles / clk1000),
             (unsigned long)(FOC_CTRL_HZ / 1000U),
             (unsigned long)p.isr_count,
             (unsigned long)(isr_pm / 100U), (unsigned long)(isr_pm % 100U),
             (unsigned long)(p.isr_cycles / clk1000),
             (unsigned long)(App_CycToUsX100(isr_avg) / 100U),
             (unsigned long)(App_CycToUsX100(isr_avg) % 100U),
             (unsigned long)(App_CycToUsX100(p.isr_max) / 100U),
             (unsigned long)(App_CycToUsX100(p.isr_max) % 100U),
             (unsigned long)p.wav_count,
             (unsigned long)(wav_pm / 100U), (unsigned long)(wav_pm % 100U),
             (unsigned long)(p.wav_cycles / clk1000),
             (unsigned long)(App_CycToUsX100(wav_avg) / 100U),
             (unsigned long)(App_CycToUsX100(wav_avg) % 100U),
             (unsigned long)(App_CycToUsX100(p.wav_max) / 100U),
             (unsigned long)(App_CycToUsX100(p.wav_max) % 100U),
             (unsigned long)sp.ang_n,
             (unsigned long)(ang_avg / 100U), (unsigned long)(ang_avg % 100U),
             (unsigned long)(ang_max / 100U), (unsigned long)(ang_max % 100U),
             (unsigned long)sp.pre_n,
             (unsigned long)(pre_avg / 100U), (unsigned long)(pre_avg % 100U),
             (unsigned long)(pre_max / 100U), (unsigned long)(pre_max % 100U),
             (unsigned long)sp.law_n,
             (unsigned long)(law_avg / 100U), (unsigned long)(law_avg % 100U),
             (unsigned long)(law_max / 100U), (unsigned long)(law_max % 100U),
             (unsigned long)sp.cur_n,
             (unsigned long)(cur_avg / 100U), (unsigned long)(cur_avg % 100U),
             (unsigned long)(cur_max / 100U), (unsigned long)(cur_max % 100U),
             (unsigned long)(idl_pm / 100U), (unsigned long)(idl_pm % 100U),
             (unsigned long)rtt_drop, (unsigned long)BSP_Log_GetRttBad());
    }
}

/* ★ 2026-10-24: 到位静音(PWM 关断/使能)事件改成主循环打印。
   原来这两条 LOGD 是在 20kHz 中断里调的, 走 vsnprintf + RTT 写入,
   实测会把那一拍的 CUR 从 8.3us 拉到 17us —— [PROF] 的 max 因此虚高。 */
static void App_PollPwmEvent(void)
{
    uint8_t m;

    for (m = 0U; m < CFG_MOTOR_NUM; m++) {
        int32_t pos_mdeg = 0;
        int32_t err_mdeg = 0;
        uint8_t ev = FOC_App_TakePwmEvent(m, &pos_mdeg, &err_mdeg);

        if (ev == 1U) {
            LOGD("[PWM] M%u idle-off @Pos=%ldmdeg (silent hold)\r\n",
                 (unsigned)(m + 1U), (long)pos_mdeg);
        } else if (ev == 2U) {
            LOGD("[PWM] M%u idle-on  @Pos=%ldmdeg err=%ldmdeg\r\n",
                 (unsigned)(m + 1U), (long)pos_mdeg, (long)err_mdeg);
        }

        /* ★ 2026-10-24: 定时轨迹的客观指标(原来是 ISR 里打印, 会把 LAW max 抬高 4us) */
        {
            int32_t tv = 0, iq = 0, band = 0, drive = 0;
            if (FOC_App_TakeMoveStats(m, &tv, &iq, &band, &drive) != 0U) {
                LOGD("[TM] M%u done: max|tv|=%.1fdeg max|Iqref|=%.2fA | band=%.2fA drive=%.2fA%s\r\n",
                     (unsigned)(m + 1U),
                     (double)((float)tv / 1000.0f),
                     (double)((float)iq / 1000.0f),
                     (double)((float)band / 1000.0f),
                     (double)((float)drive / 1000.0f),
                     (iq >= drive) ? "  <== DRIVE SATURATED" : "");
            }
        }
    }
}

void App_Loop(void)
{
    uint32_t now = BSP_Time_Ms();
    uint8_t  m;

    s_cur = s_sel;             /* 键盘命令作用于"选中的电机" */
    App_PollKeys();
    App_PollPwmEvent();        /* ★ 2026-10-24: PWM 关断/使能事件改到主循环打印 */
    BSP_Log_DeferFlush();      /* ★ cal25: 把中断里攒下的日志一次性写出 */

    /* 手动盘轴验证: 高频采样(2ms), 不打常规状态行 */
    if (s_hall_verify) {
        App_ReportSlow(now);
        HallVerify_Poll(now);
        BSP_Time_DelayMs(2);
        return;
    }

    /* 两台电机的低频日志/[MAIN] 都刷, 每行都带 M<索引> 前缀 */
    for (m = 0U; m < CFG_MOTOR_NUM; m++) {
        s_cur = m;
        App_ReportSlow(now);
        App_ReportMain(now);
    }
    s_cur = s_sel;

    App_ReportProf(now);
    BSP_Time_DelayMs(10);
}
