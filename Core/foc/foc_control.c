/**
  * @file    foc_control.c
  * @brief   FOC 控制核心: 状态机 + 电流/速度/位置环 + 定时轨迹
  */
#include "foc_control.h"
#include "foc_app.h"
#include "transform.h"
#include "pid.h"
#include "sensor.h"      /* 位置传感器抽象: ALIGN 零点标定走 g_sensor(换编码器不用改这里) */
#include "bsp.h"         /* 只为 BSP_Cycle_Now()(分段计时) —— DWT 的抽象层 */
#include "log.h"
#include "motor_config.h"  /* 电机/控制参数(A/B 相电流拓扑等); 不含任何 HAL */
#include <math.h>
#include <string.h>

/* ==========================================================================
 * ★ 双电机: 每台电机独立的控制内部状态
 * --------------------------------------------------------------------------
 * 下面这些量原来都是文件级 static(单电机时代只有一份)。现在按电机索引分开存,
 * 用宏 s_xxx → (s_priv[mi].xxx) 保持原有算法代码一字不改:
 * 每个用到它们的函数在入口处取  mi = foc->config.motor_id  (或 API 的 motor 参数)。
 * 不放进这里的是两台电机共享的东西:
 *   · 力矩档/速度档等 7 个 cap(foc_app.h 的公开调参, 两台电机统一)
 *   · s_tm_exp 摩擦前馈查表(只读常量表, 上电初始化一次)
 * ========================================================================== */
typedef struct {
    uint32_t  ang_cyc_cnt;
    uint32_t  ang_cyc_max;
    uint32_t  ang_cyc_sum;
    uint32_t  cur_cyc_cnt;
    uint32_t  cur_cyc_max;
    uint32_t  cur_cyc_sum;
    float     cur_dt_s;
    float     erpm_filt;
    uint32_t  law_cyc_cnt;
    uint32_t  law_cyc_max;
    uint32_t  law_cyc_sum;
    uint8_t   law_div;
    uint32_t  law_t0;
    uint32_t  man_oc_cnt;
    uint8_t   oc_cnt;
    float     pos_a_cmd;
    uint32_t  pos_allow_tick;
    uint32_t  pos_arm_tick;
    uint32_t  pos_block_tick;
    uint8_t   pos_blocked_hard;
    uint8_t   pos_blocked_logged;
    uint32_t  pos_brake_end;
    int8_t    pos_dir_last;
    uint16_t  pos_dir_run;
    uint32_t  pos_edge_seen;
    float     pos_erpm_filt;
    float     pos_err_allow;
    uint32_t  pos_err_flip_tick;
    uint32_t  pos_err_run_tick;
    int8_t    pos_err_sign;
    uint8_t   pos_esc_stalled;
    uint32_t  pos_fast_cnt;
    uint8_t   pos_fly_cnt;
    uint8_t   pos_flying;
    uint32_t  pos_freeze_t0;
    uint32_t  pos_freeze_tick;
    uint8_t   pos_frozen;
    uint8_t   pos_hold;
    uint32_t  pos_hold_in_tick;
    uint8_t   pos_hop_cnt;
    uint8_t   pos_hop_give;
    float     pos_integ;
    float     pos_iq_prev;
    uint16_t  pos_jump_cnt;
    uint16_t  pos_jump_seen;
    uint16_t  pos_kick_cnt;
    uint32_t  pos_kick_edge_tick;
    uint32_t  pos_kick_end_tick;
    uint8_t   pos_kick_fail;
    uint32_t  pos_kick_next_tick;
    uint8_t   pos_move;
    int32_t   pos_sect_prev;
    uint32_t  pos_sect_tick;
    uint32_t  pos_settle_etick;
    uint32_t  pos_settle_tick;
    uint8_t   pos_settling;
    uint8_t   pos_sub;          /* ★ P1: FOC_PosSub_t —— 位置环子状态(出力/撤力仲裁) */
    int8_t    pos_soft_dir;
    uint32_t  pos_soft_end_tick;
    uint32_t  pos_soft_etick0;
    uint8_t   pos_soft_on;
    int32_t   pos_soft_sect0;
    float     pos_soft_start_deg;
    uint32_t  pos_soft_tick;
    uint32_t  pos_tail_brake_end;   /* ★ 越过目标仍在往前冲时的刹车脉冲截止 tick(0=无) */
    uint8_t   pos_tail_log;         /* ★ 本次轨迹已打印过的诊断: bit0=逼近段限流 bit1=刹车 */
    float     pos_tgt_seen;
    float     pos_v_cmd;
    float     pos_v_sect;
    float     pos_vdiff_deg;
    uint32_t  pos_vdiff_tick;
    float     pos_vpos_raw;
    uint16_t  pos_win10_edges;
    uint32_t  pre_cyc_cnt;
    uint32_t  pre_cyc_max;
    uint32_t  pre_cyc_sum;
    uint32_t  pre_t0;
    uint8_t   pwm_evt;
    int32_t   pwm_evt_err;
    int32_t   pwm_evt_pos;
    uint8_t   pwm_idle_en;
    uint8_t   pwm_idle_off;
    uint32_t  pwm_idle_tick;
    uint8_t   pwm_on;
    uint32_t  pwm_on_tick;
    uint32_t  tm_Ttick;
    uint8_t   tm_active;
    float     tm_dbg_ff;
    float     tm_dbg_trim;
    float     tm_dbg_verr;
    float     tm_deg0;
    int32_t   tm_done_band;
    int32_t   tm_done_drive;
    uint8_t   tm_done_evt;
    int32_t   tm_done_iq;
    int32_t   tm_done_tv;
    float     tm_iq;
    float     tm_max_drive;
    float     tm_max_iq;
    float     tm_max_tverr;
    uint8_t   tm_phase;
    float     tm_posobs;
    int8_t    tm_sgn;
    uint32_t  tm_t0;
    float     tm_ta;
    float     tm_tapp;
    float     tm_tc;
    float     tm_td;
    float     tm_trim_out;
    float     tm_vapp;
    float     tm_vc;
    float     tm_vobs;
    float     tm_vprev;
    uint8_t   tm_vprev_valid;
} FOC_Priv_t;

static FOC_Priv_t s_priv[CFG_MOTOR_NUM];

#define s_ang_cyc_cnt          (s_priv[mi].ang_cyc_cnt)
#define s_ang_cyc_max          (s_priv[mi].ang_cyc_max)
#define s_ang_cyc_sum          (s_priv[mi].ang_cyc_sum)
#define s_cur_cyc_cnt          (s_priv[mi].cur_cyc_cnt)
#define s_cur_cyc_max          (s_priv[mi].cur_cyc_max)
#define s_cur_cyc_sum          (s_priv[mi].cur_cyc_sum)
#define s_cur_dt_s             (s_priv[mi].cur_dt_s)
#define s_erpm_filt            (s_priv[mi].erpm_filt)
#define s_law_cyc_cnt          (s_priv[mi].law_cyc_cnt)
#define s_law_cyc_max          (s_priv[mi].law_cyc_max)
#define s_law_cyc_sum          (s_priv[mi].law_cyc_sum)
#define s_law_div              (s_priv[mi].law_div)
#define s_law_t0               (s_priv[mi].law_t0)
#define s_man_oc_cnt           (s_priv[mi].man_oc_cnt)
#define s_oc_cnt               (s_priv[mi].oc_cnt)
#define s_pos_a_cmd            (s_priv[mi].pos_a_cmd)
#define s_pos_allow_tick       (s_priv[mi].pos_allow_tick)
#define s_pos_arm_tick         (s_priv[mi].pos_arm_tick)
#define s_pos_block_tick       (s_priv[mi].pos_block_tick)
#define s_pos_blocked_hard     (s_priv[mi].pos_blocked_hard)
#define s_pos_blocked_logged   (s_priv[mi].pos_blocked_logged)
#define s_pos_brake_end        (s_priv[mi].pos_brake_end)
#define s_pos_dir_last         (s_priv[mi].pos_dir_last)
#define s_pos_dir_run          (s_priv[mi].pos_dir_run)
#define s_pos_edge_seen        (s_priv[mi].pos_edge_seen)
#define s_pos_erpm_filt        (s_priv[mi].pos_erpm_filt)
#define s_pos_err_allow        (s_priv[mi].pos_err_allow)
#define s_pos_err_flip_tick    (s_priv[mi].pos_err_flip_tick)
#define s_pos_err_run_tick     (s_priv[mi].pos_err_run_tick)
#define s_pos_err_sign         (s_priv[mi].pos_err_sign)
#define s_pos_esc_stalled      (s_priv[mi].pos_esc_stalled)
#define s_pos_fast_cnt         (s_priv[mi].pos_fast_cnt)
#define s_pos_fly_cnt          (s_priv[mi].pos_fly_cnt)
#define s_pos_flying           (s_priv[mi].pos_flying)
#define s_pos_freeze_t0        (s_priv[mi].pos_freeze_t0)
#define s_pos_freeze_tick      (s_priv[mi].pos_freeze_tick)
#define s_pos_frozen           (s_priv[mi].pos_frozen)
#define s_pos_hold             (s_priv[mi].pos_hold)
#define s_pos_hold_in_tick     (s_priv[mi].pos_hold_in_tick)
#define s_pos_hop_cnt          (s_priv[mi].pos_hop_cnt)
#define s_pos_hop_give         (s_priv[mi].pos_hop_give)
#define s_pos_integ            (s_priv[mi].pos_integ)
#define s_pos_iq_prev          (s_priv[mi].pos_iq_prev)
#define s_pos_jump_cnt         (s_priv[mi].pos_jump_cnt)
#define s_pos_jump_seen        (s_priv[mi].pos_jump_seen)
#define s_pos_kick_cnt         (s_priv[mi].pos_kick_cnt)
#define s_pos_kick_edge_tick   (s_priv[mi].pos_kick_edge_tick)
#define s_pos_kick_end_tick    (s_priv[mi].pos_kick_end_tick)
#define s_pos_kick_fail        (s_priv[mi].pos_kick_fail)
#define s_pos_kick_next_tick   (s_priv[mi].pos_kick_next_tick)
#define s_pos_move             (s_priv[mi].pos_move)
#define s_pos_sect_prev        (s_priv[mi].pos_sect_prev)
#define s_pos_sect_tick        (s_priv[mi].pos_sect_tick)
#define s_pos_settle_etick     (s_priv[mi].pos_settle_etick)
#define s_pos_settle_tick      (s_priv[mi].pos_settle_tick)
#define s_pos_settling         (s_priv[mi].pos_settling)
#define s_pos_sub              (s_priv[mi].pos_sub)
#define s_pos_soft_dir         (s_priv[mi].pos_soft_dir)
#define s_pos_soft_end_tick    (s_priv[mi].pos_soft_end_tick)
#define s_pos_soft_etick0      (s_priv[mi].pos_soft_etick0)
#define s_pos_soft_on          (s_priv[mi].pos_soft_on)
#define s_pos_soft_sect0       (s_priv[mi].pos_soft_sect0)
#define s_pos_soft_start_deg   (s_priv[mi].pos_soft_start_deg)
#define s_pos_soft_tick        (s_priv[mi].pos_soft_tick)
#define s_pos_tail_brake_end   (s_priv[mi].pos_tail_brake_end)
#define s_pos_tail_log         (s_priv[mi].pos_tail_log)
#define s_pos_tgt_seen         (s_priv[mi].pos_tgt_seen)
#define s_pos_v_cmd            (s_priv[mi].pos_v_cmd)
#define s_pos_v_sect           (s_priv[mi].pos_v_sect)
#define s_pos_vdiff_deg        (s_priv[mi].pos_vdiff_deg)
#define s_pos_vdiff_tick       (s_priv[mi].pos_vdiff_tick)
#define s_pos_vpos_raw         (s_priv[mi].pos_vpos_raw)
#define s_pos_win10_edges      (s_priv[mi].pos_win10_edges)
#define s_pre_cyc_cnt          (s_priv[mi].pre_cyc_cnt)
#define s_pre_cyc_max          (s_priv[mi].pre_cyc_max)
#define s_pre_cyc_sum          (s_priv[mi].pre_cyc_sum)
#define s_pre_t0               (s_priv[mi].pre_t0)
#define s_pwm_evt              (s_priv[mi].pwm_evt)
#define s_pwm_evt_err          (s_priv[mi].pwm_evt_err)
#define s_pwm_evt_pos          (s_priv[mi].pwm_evt_pos)
#define s_pwm_idle_en          (s_priv[mi].pwm_idle_en)
#define s_pwm_idle_off         (s_priv[mi].pwm_idle_off)
#define s_pwm_idle_tick        (s_priv[mi].pwm_idle_tick)
#define s_pwm_on               (s_priv[mi].pwm_on)
#define s_pwm_on_tick          (s_priv[mi].pwm_on_tick)
#define s_tm_Ttick             (s_priv[mi].tm_Ttick)
#define s_tm_active            (s_priv[mi].tm_active)
#define s_tm_dbg_ff            (s_priv[mi].tm_dbg_ff)
#define s_tm_dbg_trim          (s_priv[mi].tm_dbg_trim)
#define s_tm_dbg_verr          (s_priv[mi].tm_dbg_verr)
#define s_tm_deg0              (s_priv[mi].tm_deg0)
#define s_tm_done_band         (s_priv[mi].tm_done_band)
#define s_tm_done_drive        (s_priv[mi].tm_done_drive)
#define s_tm_done_evt          (s_priv[mi].tm_done_evt)
#define s_tm_done_iq           (s_priv[mi].tm_done_iq)
#define s_tm_done_tv           (s_priv[mi].tm_done_tv)
#define s_tm_iq                (s_priv[mi].tm_iq)
#define s_tm_max_drive         (s_priv[mi].tm_max_drive)
#define s_tm_max_iq            (s_priv[mi].tm_max_iq)
#define s_tm_max_tverr         (s_priv[mi].tm_max_tverr)
#define s_tm_phase             (s_priv[mi].tm_phase)
#define s_tm_posobs            (s_priv[mi].tm_posobs)
#define s_tm_sgn               (s_priv[mi].tm_sgn)
#define s_tm_t0                (s_priv[mi].tm_t0)
#define s_tm_ta                (s_priv[mi].tm_ta)
#define s_tm_tapp              (s_priv[mi].tm_tapp)
#define s_tm_tc                (s_priv[mi].tm_tc)
#define s_tm_td                (s_priv[mi].tm_td)
#define s_tm_trim_out          (s_priv[mi].tm_trim_out)
#define s_tm_vapp              (s_priv[mi].tm_vapp)
#define s_tm_vc                (s_priv[mi].tm_vc)
#define s_tm_vobs              (s_priv[mi].tm_vobs)
#define s_tm_vprev             (s_priv[mi].tm_vprev)
#define s_tm_vprev_valid       (s_priv[mi].tm_vprev_valid)

/* 把一台电机的内部状态恢复成上电默认值(只由 FOC_Control_Init 调用) */
static void FOC_Priv_Reset(uint8_t mi);
/* ★ 2026-12-06 (P1): 状态进入动作集中定义在文件后半, 先声明 */
static void FOC_State_OnEnter(FOC_Control_t *foc, FOC_State_t state);


/* ---- 各状态的执行体(每拍一个) ---- */
static void FOC_DoIdle(FOC_Control_t *foc);
static void FOC_DoAlign(FOC_Control_t *foc, float dt_s);
static void FOC_DoStartup(FOC_Control_t *foc, float dt_s);
static void FOC_DoCurrentLoop(FOC_Control_t *foc, float dt_s);
static void FOC_DoSpeedLoop(FOC_Control_t *foc, float dt_s);
static void FOC_DoPositionLoop(FOC_Control_t *foc, float dt_s);
static void TM_ExpInit(void);          /* 摩擦前馈 exp 查表初始化(定义在文件后半) */
static void FOC_DoBrake(FOC_Control_t *foc, float dt_s);
static void FOC_DoFault(FOC_Control_t *foc);
static void FOC_DoOpenLoop(FOC_Control_t *foc, float dt_s);
static void FOC_DoManual(FOC_Control_t *foc, float i_amp);
static void FOC_UpdateAngle(FOC_Control_t *foc, float *erpm_out);
static void FOC_UpdateCurrent(FOC_Control_t *foc);

/* 三相输出是否已使能(正在驱动). 输出未使能(三相浮空/停止)时 ADC 采到的
   电流无意义(浮空基线≠0A基准), 不能拿去做过流判断, 否则会误报过流. */


/* 过流去抖 + 开通消隐.
   电流采样在开关瞬间有尖峰(静止时噪声已有 ±0.5A, PWM 刚开通的瞬态更大),
   单次采样超门限就跳闸会误保护 —— 实测 ALIGN 一开始就立刻 FAULT, 而当时
   vd 只有 -0.070(环路并未饱和), 即"先出现大电流读数、环路才去拉", 属采样
   尖峰/瞬态而非环路失控. 对策: (a) 使能输出后先消隐 ~100ms;
   (b) 必须连续 4 次(200us)都超门限才判过流. */


static const uint8_t  OC_DEBOUNCE = 4U;
static const uint32_t OC_BLANK_TICKS = (100U * FOC_TICKS_PER_MS);   /* = 100ms */

/* ==========================================================================
 * ★ 2026-10-24 到位静音: 用来判定“静止啸叫”是不是 PWM 载波引起的
 * --------------------------------------------------------------------------
 * 现象(15kHz 日志铁证): 到位后 `arr=1 / Iqref=0.00`, 但 `du=0.500`
 *   ⇒ 三相半桥仍在硬开关 ⇒ 绕组对地 ±12V 方波(相间电压≈零, 没有真电流)
 *   ⇒ 磁致伸缩啸叫, **与电流大小无关**; 20k/15k 只是换了音调。
 * 做法: 位置环已到位 + 轨迹没在跑 + |iq_ref| 很小 + |err| < 1.5°,
 *      连续 ARM_TICKS(150ms) 满足 ⇒ PWM_Output_Disable() 三相全关。
 * 恢复: |iq_ref| 变大 / 位置漂出 1.5° / 状态离开位置环 / 轨迹启动
 *      ⇒ 立刻重新使能(下一次 PWM_Output_Apply 自己会打开 CCER)。
 * 运行时开关: 大写 'A' 切换(FOC_Control_SetPwmIdleOff)。
 * ========================================================================== */
/* ⚠ 2026-12-06: 下面两个"按误差角"的进入/退出门限已废弃不再使用 ——
   进入改为"位置律已判 arrived(即 |err| < arrive_tol) + 电流指令≈0",
   退出用 PWM_HOLD_SILENT_DEG(15°)。保留数值只为读旧日志时对照。 */
#define PWM_IDLE_OFF_DEG        4.0f    /* (已废弃) 旧的进入门限 */
#define PWM_IDLE_OFF_EXIT_DEG   6.0f    /* (已废弃) 旧的退出门限 */
#define PWM_IDLE_OFF_CUR_A      0.06f   /* |iq_ref| 超它就重新使能 */
#define PWM_IDLE_OFF_ARM_TICKS  (100U * FOC_TICKS_PER_MS)   /* 零电流持续 100ms 才关断 */
/* ★ 2026-12-06 加一条"轨迹已收工且误差很小"的快速静音通道 ---------------------
 * 实测(10kHz 日志): 到点后 `du=0.500` 的三相硬开关还要持续 **约 1000ms** 才关断
 *   —— 因为 `arrived` 要求 |err|<arrive_tol(6°) 连续 500ms, 而收尾时转子会
 *   滑过一个齿槽(实测 360.26 → 375.48, 差 15.48°), 一超出 6° 就把 arrived
 *   计数清零, 再等 500ms; 之后还要再攒 150ms 的零电流。
 * 而磁致伸缩啸叫**只跟"桥臂还在硬开关"有关, 与电流大小无关**(见上面说明),
 *   10kHz 载波正好在人耳最敏感的频段 ⇒ 用户听到"到位后噪声大"。
 * 所以: 轨迹已结束 + |err| < 2° + |iq_ref| < CUR 时就允许走静音通道, 不必等
 *   那个 6°/500ms 的粗 arrived。误差门限取得比 arrive_tol 严得多(2° vs 6°),
 *   且仍然要求零电流指令, 不会出现"还在动就撤力"。
 *   实测效果: 静音时刻从 ~1000ms 提前到 ~200ms。 */
#define PWM_IDLE_OFF_QUIET_DEG  2.0f
/* ★★ 2026-12-06 死区"永久嗡嗡"洞 -------------------------------------------
 * 实测(10kHz 日志 t=22892~27067, **持续 4 秒以上**):
 *     Pos=6.74 Tgt=0.00 err=-6.74 arr=0 Iqref=-0.00 po=0 du=0.496
 *   ⇒ 桥臂一直硬开关, 电机一直啸叫, 但一点力矩都没给。
 * 成因: 位置律的"到位死区"用 POS_HOLD_OUT_DEG(13°) 退出、而 arrived 要求
 *   |err| < arrive_tol(6°)。落在 **6°~13° 这个夹缝**里时:
 *   位置律认为"在死区里, 撤力"(Iqref=0) ⇒ 但 arrived 永远不置位 ⇒
 *   po 永远不关断 ⇒ **载波噪声无限期响下去**。
 * 修法: 位置律已经在死区里撤力(Iqref≈0)时, 关断桥臂在机械上没有任何区别,
 *   所以允许直接静音; 退出用 PWM_HOLD_SILENT_DEG(15°, 略大于一个齿距)兜底,
 *   并且一旦有新轨迹/要出力/状态变化就立刻恢复。
 * -------------------------------------------------------------------------- */
#define PWM_HOLD_SILENT_DEG     15.0f




/* ★ 2026-10-24: 关断/使能事件改为"只置标志", 由主循环打印
   实测: 原来在中断里 LOGD(走 vsnprintf + RTT) 会把那一拍的 CUR 从
   8.3us 拉到 17us —— 这是 [PROF] 里 max 虚高的主因之一。 */




/* ★ 2026-10-24 位置律耗时统计(DWT 打点, 只给 [PROF] 诊断用, 不参与控制)
   s_law_t0 在分频门里置位, 在外层律结束时相减 ⇒ 得到“外层位置律独占”的周期数。
   目的: 搞清 43 µs 的最坏一拍到底是 轨迹/爬行/电流环 哪一块占的, 再决定搬哪块。 */





/* ★ 2026-10-24 拆分计时的另两段
     PRE: FOC_DoPositionLoop 入口 → 分频门(每拍都跑)
     CUR: FOC_UpdateCurrent 全程(每拍都跑) */








/* ANG: FOC_UpdateAngle(角度观测器)单独计时 —— 用来把 PRE 再拆一刀 */






static void FOC_ProfAcc(uint32_t cyc, uint32_t *sum, uint32_t *pmax, uint32_t *cnt)
{
    *sum += cyc;
    (*cnt)++;
    if (cyc > *pmax) { *pmax = cyc; }
}

void FOC_Control_SetPwmIdleOff(uint8_t motor, uint8_t en)
{
    uint8_t mi = motor;
    s_pwm_idle_en = en ? 1U : 0U;
    s_pwm_idle_tick = 0U;
}

uint8_t FOC_Control_GetPwmIdleOff(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pwm_idle_en;
}

uint8_t FOC_Control_GetPwmIdleOffActive(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pwm_idle_off;
}

/* 读并清零拆分计时(主循环调) */
void FOC_Control_TakeSplitProf(uint8_t motor, FOC_SplitProf_t *out)
{
    uint8_t mi = motor;
    uint32_t pre_s, pre_m, pre_c;
    uint32_t ang_s, ang_m, ang_c;
    uint32_t law_s, law_m, law_c;
    uint32_t cur_s, cur_m, cur_c;

    if (out == 0) { return; }

    __disable_irq();
    pre_s = s_pre_cyc_sum;  s_pre_cyc_sum = 0U;
    pre_m = s_pre_cyc_max;  s_pre_cyc_max = 0U;
    pre_c = s_pre_cyc_cnt;  s_pre_cyc_cnt = 0U;
    ang_s = s_ang_cyc_sum;  s_ang_cyc_sum = 0U;
    ang_m = s_ang_cyc_max;  s_ang_cyc_max = 0U;
    ang_c = s_ang_cyc_cnt;  s_ang_cyc_cnt = 0U;
    law_s = s_law_cyc_sum;  s_law_cyc_sum = 0U;
    law_m = s_law_cyc_max;  s_law_cyc_max = 0U;
    law_c = s_law_cyc_cnt;  s_law_cyc_cnt = 0U;
    cur_s = s_cur_cyc_sum;  s_cur_cyc_sum = 0U;
    cur_m = s_cur_cyc_max;  s_cur_cyc_max = 0U;
    cur_c = s_cur_cyc_cnt;  s_cur_cyc_cnt = 0U;
    __enable_irq();

    out->pre_avg = (pre_c != 0U) ? (pre_s / pre_c) : 0U;
    out->pre_max = pre_m;
    out->pre_n   = pre_c;
    out->ang_avg = (ang_c != 0U) ? (ang_s / ang_c) : 0U;
    out->ang_max = ang_m;
    out->ang_n   = ang_c;
    out->law_avg = (law_c != 0U) ? (law_s / law_c) : 0U;
    out->law_max = law_m;
    out->law_n   = law_c;
    out->cur_avg = (cur_c != 0U) ? (cur_s / cur_c) : 0U;
    out->cur_max = cur_m;
    out->cur_n   = cur_c;
}

/* ★ 2026-10-24: 取走待打印的 PWM 关断/使能事件(主循环调, 读即清) */
uint8_t FOC_Control_TakePwmEvent(uint8_t motor, int32_t *pos_mdeg, int32_t *err_mdeg)
{
    uint8_t mi = motor;
    uint8_t ev;

    __disable_irq();
    ev = s_pwm_evt;
    s_pwm_evt = 0U;
    if (pos_mdeg != 0) { *pos_mdeg = s_pwm_evt_pos; }
    if (err_mdeg != 0) { *err_mdeg = s_pwm_evt_err; }
    __enable_irq();
    return ev;
}

/* 开环速度测试参数. 全部只用"电流幅值"做判断, 对 dq 符号/相序免疫. */
/* 段0 升压上限 (占空比量).
   为什么放到 0.35 这么高: 实测相电阻 0.52Ω, 若"占空比×母线"真的加到电机上,
   只要 0.067 duty(1.3V) 就能推到 2.5A。如果升到 0.35 duty 才凑到冻结电流,
   说明**实际加到电机上的电压远小于命令值**(高边没真正开通/驱动坏), 而不是
   电流读数偏小 —— 这一条直接把两种可能分开。 */
static const float    OL_DC_VMAX     = 0.35f;
static const float    OL_DC_I_FREEZE = 2.0f;     /* 电流到这就冻结电压 */
static const uint32_t OL_SETTLE_MS   = 500U;     /* 段0 先三相短接放电 */
static const uint32_t OL_DC_RAMP_MS  = 2500U;    /* 段0 升压时间 */
static const uint32_t OL_DC_HOLD_MS  = 1500U;    /* 段0 稳压平均时间(留出量万用表的时间) */
static const uint32_t OL_ACC_RAMP_MS = 4000U;    /* 段1 升速时间 */
static const float    OL_TRIP_A      = 4.0f;     /* 硬限流, 超过立即停 */
static const float    OL_I_REG_KI    = 2.5e-5f;  /* duty/(A·tick) ≈ 0.5 duty/(A·s) */
static const float    OL_V_AMP_MIN   = 0.010f;
static const float    OL_V_AMP_MAX   = 0.300f;
/* 手动开环模式的软限流: 超了就把电压打八折(不中止, 免得打断手动操作) */
static const float    OL_MAN_ILIM    = 3.0f;
/* 手动模式的硬保护: 持续大电流 = 功率级有硬伤。
   实测 W 下管击穿时, 即使 v=0(三相都是 50% 占空比)也会持续 12A —— 电流经
   U/V 上管 → 电机 → 击穿的 W 下管 → 采样电阻回流, 几十秒就能把 MOS 烧到
   70~80°C。所以必须能真的关 PWM, 不能只软限流(软限流降的是施加电压, 而
   v=0 时根本没有电压可降)。按任意手动键(o/u/i/h/l)可重新进入。 */
static const float    OL_MAN_TRIP_A  = 6.0f;
static const uint32_t OL_MAN_TRIP_MS = 300U;

/* 转速反馈低通状态: 霍尔在扇区边界抖动时, 瞬时 omega=扇区宽/dt 会大幅正负跳变
   (每拍 ±数百 eRPM 的假转速). 速度环若直接用会被噪声驱动 → 电流在 ±限幅间打满
   → 电机剧烈振动(bang-bang 极限环). 用 ~100ms 时间常数滤波后再喂速度环.
   20kHz 下 alpha = dt/(tau+dt) ≈ 50us/100ms ≈ 0.0005. */


/* 手动模式的持续大电流计数(见 OL_MAN_TRIP_*) */


/* ---- 初始化: 装配置 + 清全部状态 + 初始化四个环 ---- */
void FOC_Control_Init(FOC_Control_t *foc, const FOC_Config_t *config)
{
    foc->config = *config;
    uint8_t mi = foc->config.motor_id;

    /* 该电机的内部状态(轨迹/爬行/到位静音/诊断计数…)恢复默认值 */
    FOC_Priv_Reset(mi);

    /* ★ 初始化正弦查表(Park/逆Park/TM_Profile4 都用它)。
       必须在任何控制中断启动之前调 —— 万一忘了, FOC_SinCos 里有兜底自动初始化,
       但那第一拍会多花 ~0.5ms。 */
    FOC_Math_Init();
    TM_ExpInit();          /* ★ 建议③: 摩擦前馈的 exp 查表 */

    foc->flags.enabled = 0;
    foc->flags.aligned = 0;
    foc->flags.hall_synced = 0;
    foc->flags.fault = 0;
    foc->flags.overcurrent = 0;
    foc->flags.calibrating = 0;
    s_pwm_on = 0;
    s_erpm_filt = 0.0f;
    /* 力矩方向: 实测只有 dir_rev=1 + torque_dir=-1 一组稳定(不振动、能 hold),
       其余组合要么剧烈振动要么跑飞 → 默认 -1. */
    /* 力矩方向(2026-09-30 修正为 +1):
       手动开环 V/f 走 InvPark(0, +v, theta), **不经过 torque_dir**, 实测能把
       电机平稳拖转(hall 按 1->3->2->6->4->5 顺序走、89s 内 2201 个边沿);
       而 STARTUP/闭环走 iq_ref*torque_dir: 取 -1 时等于把矢量放到 theta-90°,
       拖动方向与 theta 斜坡相反 → 转子原地抖动、拖不动 → 6s 超时 FAULT。
       旧的 "-1" 结论是在 W 相半桥损坏(下管击穿/缺相)期间测出来的, 不可信。
       现场若发现方向相反或跑飞, 按 'y' 现场翻转即可。 */
    foc->torque_dir = 1;

    /* ★ 初始化时直接落状态(不经 SetState): 这里还没有跑控制拍, 不需要进入动作。
       SetState 的 fault 守卫依赖 flags, 而 flags 在上面刚清过, 两者等价。 */
    foc->state = FOC_STATE_IDLE;
    foc->tick = 0;
    foc->fault_code = 0;

    foc->pos_target_deg_cmd = 0.0f;
    foc->pos_target_user_set = 0U;
    foc->speed_ref_erpm_cmd = 0.0f;
    foc->iq_ref_cmd = 0.0f;

    foc->align_done = 0;
    foc->startup_done = 0;
    foc->align_tick = 0;
    foc->startup_tick = 0;
    foc->startup_omega = 0.0f;

    /* 清霍尔状态 */
    foc->hall.u = 0;
    foc->hall.v = 0;
    foc->hall.w = 0;
    foc->hall.state = 0;
    foc->hall.prev_state = 0;
    foc->hall.edge_tick = 0;
    foc->hall.prev_dt = 0;
    foc->hall.dir = 1;

    /* 角度观测器(扇区表/测速/外推状态都在 foc->angle 里) */
    AngleObserver_Init(&foc->angle, config->hall_offset_deg,
                       config->hall_dir_rev);

    /* 电流环参数
       kp/ki 单位 = duty/A 与 duty/(A·s)(vd/vq 直接就是占空比量, 见 SVPWM).
       按实测硬件(母线 24V, 相电阻 0.3Ω)标定: 被控对象直流增益
       K = Vbus/R ≈ 80 A/duty, 故环路增益 = kp*K 必须 ≲1 才稳定.
         kp=0.06 -> 环路增益 ≈4.8 → 严重过冲(实测 id 指令 3A 冲到 7.2A, 相位
         电流越过 6A 过流门限 → 进 FAULT);
         kp=0.02 -> 环路增益 ≈1.6, 仍偏高且 ki=0.0005 时积分几乎不工作(静差大).
       取 kp=0.010(环路增益 ≈0.8, 稳定且不过冲), ki=0.30(1A 误差下 0.3 duty/s,
       约 0.2s 补足静差; 积分零点 ki/kp=30rad/s 远低于电流环带宽, 不会振).
       ★ 2026-12-27: 这两个数不再写死, 改由 motor_config.h 按相电阻推导
       (CFG_CURR_LOOP_KP = CFG_CURR_LOOP_GAIN*R/Vbus, CFG_CURR_LOOP_KI = kp*30);
       R=0.52/24V 时算出 0.00997 / 0.299, 与原来手调的 0.010 / 0.300 一致。
       ★ 2026-12-27p: 改成按**本台电机**的 config->rs_ohm 现算 —— 两台电机可以
       不同型号(R=0.52 → kp 0.00997 / ki 0.299; R=1.45 → 0.0278 / 0.834)。 */
    {
        float ckp = CFG_CURR_LOOP_GAIN * foc->config.rs_ohm / CFG_BUS_NOMINAL_V;
        float cki = ckp * 30.0f;
        CurrentLoop_Init(&foc->current_loop, ckp, cki, 0.45f, 0.0f, 0.0f);
    }

    /* 速度环参数
       ki 原来 0.20 太大: 霍尔边沿任何时候都可能给出几百~上千 eRPM 的瞬时值,
       ki*err 能到几十~几百/s, 积分在 0.1s 内就从 +1.5 打到 -1.5 = 满力矩反拉,
       于是"冲一下→被打回→再冲"的快速左右摆. 位置环转速尺度提上来后(见下),
       转速误差本身有几百 eRPM, kp 项足够起启动/阻尼作用, 积分只需慢慢消静差,
       故 ki 降到 0.05.
       限流 1.5A→分区: 运动/爬行时(未稳定)用 iq_max_zone=3.5A —— 实测满 1.5A
       时转子仍"一走一停"(每步 1 个霍尔扇区 2.31°)、且能卡在静摩擦大的位置
       完全不动、超调后也刹不住, 说明力矩裕量不足; 过流保护在 6A, align 已用
       2A, 3.5A 有裕量(注意堵转会发热, 调试用可以, 长期要回落).
       稳定后(转速误差连续 200ms 小于 10eRPM)回落到 iq_max_normal=1.5A 保持. */
    SpeedLoop_Init(&foc->speed_loop, 0.004f, 0.02f,
                   0.5f, 1.2f, 10.0f, 200U, 1000.0f);

    /* 位置环参数
       kp=0.3 eRPM/deg 太小: 45° 误差只给 13.5 eRPM(≈2.5°/s), 而霍尔瞬时速度
       是几百~上千 eRPM, 差 100 倍以上 → 速度环永远处于 bang-bang.
       提到 4.0: 45° → 180 eRPM(≈42°/s, 约 1.1s 到位), 与实际速度同量级;
       decel 150→2000 让 √(2*a*dist) 限速曲线不再一上来就把指令压死. */
    /* 2026-09-30 大降增益(实测硬件修好、方向改对后出现的"剧烈来回摆"):
       现象: 目标 0°、位置在 -90°~+105° 之间以 ~5Hz 大幅摆动, Iqref 在
       ±3.5A 之间翻, 机构明显在两端硬限位上撞。
       原因: ①位置反馈只有 6 步/电周期(霍尔扇区 ≈15° 机械阶梯)且带滞后,
             ②速度反馈来自多边沿窗口 + 100ms 低通, 相位滞后很大,
             ③位置环 kp=4.0(eRPM/deg) + 速度环 iq_cap=3.5A ⇒ 环路增益远
               高于反馈能支撑的带宽 ⇒ 饱和式 limit cycle(一冲一撞)。
       修改: kp 4.0→1.0, 限速 2000→300eRPM(≈75rpm 机械, 温和),
             decel 2000→400, 到位容差 3°→6°(与 15° 阶梯匹配);
             速度环 iq_cap 3.5→1.2A / 1.5→0.5A, kp 0.008→0.004,
             ki 0.05→0.02, 斜坡 2000→1000 eRPM/s。
       目标是"先不撞、不震", 稳了之后再逐级往上加。 */
    /* ★ 2026-12-06: arrive_tol 6.0→8.0°, arrive_ms 500→200ms。
       ① 齿槽间距 15.47°, **一半是 7.7°** ⇒ 残差 <8° 时转子本来就停在"离目标更近
          的那一齿"上, 再拿 1.45A 去推只会跳一整个齿槽(实测 363.02 / 6.74 / 8.49
          都是这个区间)。所以 <8° 一律算"到位", 静默接受;
       ② arrive_tol 同时被 POS_ACCEPT_BAND_DEG / POS_HOLD_IN_DEG 夹取, 所以
          "半个齿距内卡住 ⇒ 静默接受"也自动跟着放宽到 8°, 6~8° 那个"谁也不管"
          的夹缝就没了;
       ③ arrive_ms 500 太长: 到点后要它才允许静音, 500ms 全是载波啸叫。实测
          已经停稳(无边沿)后再等 200ms 足够, 不会误判。 */
    PositionLoop_Init(&foc->position_loop, 1.0f,
                      300.0f, 400.0f,
                      config->arrive_tol_deg, 200U,
                      500.0f, config->pole_pairs);

    /* SVPWM 输出(顺便把死区补偿量算出来) */
    PWM_Output_Init(&foc->pwm, config->motor_id, config->pwm_freq,
                    config->deadtime_ns);

    /* 测量值清零 */
    foc->current.u = 0.0f;
    foc->current.v = 0.0f;
    foc->current.w = 0.0f;
    foc->current.vbus = 0.0f;

    /* 开环力矩探针默认关闭 */
    foc->probe_iq_A = 0.0f;
    foc->probe_total = 0;
    foc->probe_remain = 0;

    /* 开环速度测试默认关闭 */
    foc->ol_active = 0;
    foc->ol_pwm_only = 0;
    foc->ol_manual = 0;
    foc->ol_man_v = 0.0f;
    foc->ol_man_hz = 0.0f;
    foc->ol_last_warn = 0;
    foc->ol_phase = 0;
    foc->ol_dir = 1;
    foc->ol_tick = 0;
    foc->ol_phase_tick = 0;
    foc->ol_total = 0;
    foc->ol_settle = 1;
    foc->ol_dc_ramp = 1;
    foc->ol_dc_hold = 1;
    foc->ol_ramp = 1;
    foc->ol_theta = 0.0f;
    foc->ol_omega = 0.0f;
    foc->ol_omega_tgt = 0.0f;
    foc->ol_v_amp = 0.0f;
    foc->ol_i_ref = 0.0f;
    foc->ol_i_meas = 0.0f;
    foc->ol_i_peak = 0.0f;
    foc->ol_vb_min = 0.0f;
    foc->ol_vb_max = 0.0f;
    foc->ol_dc_sum_u = 0.0f;
    foc->ol_dc_sum_v = 0.0f;
    foc->ol_dc_sum_w = 0.0f;
    foc->ol_dc_cnt = 0;
    foc->ol_dc_amp = 0.0f;
    foc->ol_dc_vv = 0.0f;
    foc->ol_dc_r = 0.0f;
    foc->ol_hall_edges = 0;
    foc->ol_hall_prev = 0;
    foc->ol_saved_torque = 1;
}

/* ---- 20kHz 主入口: 过流保护 + 状态机分发 ----
   每个 PWM 周期调一次(由 App_OnCurrentSample 调), dt_s = 1/pwm_freq。
   ⚠ 本函数不含测量, 电流/角度必须已被调用方算好。 */
void FOC_Control_Run(FOC_Control_t *foc, float dt_s)
{
    uint8_t mi = foc->config.motor_id;
    /* 过流检查: 只在三相输出真正使能驱动时才判断; IDLE/制动/故障或刚切到
       ALIGN 而 PWM 尚未使能的那一拍, 测到的电流是三相浮空的无效值, 跳过.
       再加开通消隐(100ms)与连续 4 次去抖, 避免开关尖峰误触发保护.
       手动开环(ol_manual)时**完全不跳闸**: 实测"三相同占空比(v=0,端子短接)"
       都会读到 12A 假电流, 一跳闸就关 PWM → 用户万用表只能量到 0V, 根本没法
       诊断. 手动模式只靠幅值软限流(超 3A 自动降压), 由用户自己看着办. */
    if (foc->state != FOC_STATE_IDLE &&
        foc->state != FOC_STATE_BRAKE &&
        foc->state != FOC_STATE_FAULT &&
        !foc->ol_manual &&
        s_pwm_on &&
        (foc->tick - s_pwm_on_tick) > OC_BLANK_TICKS) {
        if (fabsf(foc->current.u) > foc->config.overcurrent_amp ||
            fabsf(foc->current.v) > foc->config.overcurrent_amp) {
            s_oc_cnt++;
            if (s_oc_cnt >= OC_DEBOUNCE) {
                FOC_Control_SetFault(foc, 0x0001);
                return;
            }
        } else {
            s_oc_cnt = 0;
        }
    } else {
        s_oc_cnt = 0;
    }

    foc->tick++;

    switch (foc->state) {
        case FOC_STATE_IDLE:
            FOC_DoIdle(foc);
            break;
        case FOC_STATE_ALIGN:
            FOC_DoAlign(foc, dt_s);
            break;
        case FOC_STATE_STARTUP:
            FOC_DoStartup(foc, dt_s);
            break;
        case FOC_STATE_CURRENT_LOOP:
            FOC_DoCurrentLoop(foc, dt_s);
            break;
        case FOC_STATE_SPEED_LOOP:
            FOC_DoSpeedLoop(foc, dt_s);
            break;
        case FOC_STATE_POSITION_LOOP:
            FOC_DoPositionLoop(foc, dt_s);
            break;
        case FOC_STATE_BRAKE:
            FOC_DoBrake(foc, dt_s);
            break;
        case FOC_STATE_OPENLOOP:
            FOC_DoOpenLoop(foc, dt_s);
            break;
        case FOC_STATE_FAULT:
            FOC_DoFault(foc);
            break;
        default:
            FOC_DoIdle(foc);
            break;
    }
}

/* ---- 各状态的具体实现 ---- */

static void FOC_DoIdle(FOC_Control_t *foc)
{
    uint8_t mi = foc->config.motor_id;
    (void)foc;
    foc->flags.enabled = 0;
    PWM_Output_Disable(foc->config.motor_id);
    s_pwm_on = 0;
}

static void FOC_DoAlign(FOC_Control_t *foc, float dt_s)
{
    /* 对齐: 强制 theta=0, 注入 Id 把转子拉到已知位置 */
    const float align_current = foc->config.align_current;
    const uint32_t align_ms = 1500;
    uint32_t elapsed = foc->tick - foc->align_tick;
    float theta_align;

    (void)dt_s;

    if (foc->align_tick == 0) {
        foc->align_tick = foc->tick;
        LOGD("[ALIGN] Starting alignment, Id=%dmA\n", (int)(align_current * 1000.0f));
        foc->current_loop.id_ref = align_current;
        foc->current_loop.iq_ref = 0.0f;
    }

    elapsed = foc->tick - foc->align_tick;
    /* 对齐分两步: 前 600 拍(30ms)矢量先停在 90° 电角度, 之后才转到 0°。
       两步比一步更容易把转子从齿槽谷里拨出来, 对齐成功率明显更高。 */
    if (elapsed < 600) {
        theta_align = 1.57079633f;  // 90� ???
    } else {
        theta_align = 0.0f;          // 0� ??
    }

    foc->angle.theta = theta_align;

    /* 出到功率级(电流环 → SVPWM → TIM1) */
    FOC_UpdateCurrent(foc);

    if (elapsed > align_ms * FOC_TICKS_PER_MS) {
        foc->align_done = 1;
        foc->flags.aligned = 1;
        /* 对齐结束: 此刻 theta 被强制为 0°, 转子 d 轴就停在该电角度上, 而霍尔
           状态此刻是可读的 → 用它自动校正霍尔扇区表零点.
           实测不校正时: 对齐时 hall=2, 而表里 h2 镜像后是 203.85° → 电流矢量
           与真实轴差 ~204°, 只剩 sin(204°)≈-0.40 的转矩且符号相反, 表现为
           "走得动但一冲一停、静摩擦大处彻底卡死、空载也不转"; 之前的
           torque_dir=-1 只是在补符号, 补不了这个相位差. */
        /* 2026-09-30 保护: 只有霍尔状态有效(1~6)时才用它校正零点。
           hall=0/7 是非法状态(常见原因: 霍尔没供电 / 接插件松 → MCU 内部上拉
           把三相都读成高)。用它校正会把 offset 写成垃圾(实测 hall=0 时 offset
           被校成 0.0°), 而 offset 错了之后转矩矢量方向全错 —— 现象就是
           "给了 1.2A 电流, 电机一动不动、Pos 冻结、fb=0"。
           此时保留上一次的 offset 并报警。 */
        if (foc->hall.state >= 1U && foc->hall.state <= 6U) {
            g_sensor.CalibrateAtZero(foc, foc->hall.state);
            LOGD("[ALIGN] Align done, hall=%d -> offset=%dmdeg\r\n",
                 (int)foc->hall.state,
                 (int)(foc->angle.offset * 57295.77951f));
        } else {
            /* 2026-10-01 ★★★ 必须直接停机, 不能继续往下跑!
               没有正确的 offset, theta 就是错的 ⇒ 电流矢量方向错 ⇒ 位置环
               变成正反馈, 电机会被满力矩抽飞。实测(日志): ALIGN 读不到霍尔
               (hall=0) → 未标定 → 进位置环后 Pos 一路跑到 -39616° (110 圈)、
               vsp 撞死 ±3000 限幅、相电流到 5.4A。
               根因: hall.state 只在 EXTI 里更新, 停机无边沿 ⇒ 一直是初值 0。
               已在 main.c 的 ADC 中断里每拍轮询霍尔引脚, 现在能读到真值;
               这里再加一道保险: 读不到就直接 FAULT。 */
            LOGW("[ALIGN] hall=%d INVALID(0/7) -> FAULT! check hall power/wiring (MCU pull-up reads all-high when unpowered)\r\n",
                 (int)foc->hall.state);
            FOC_Control_SetFault(foc, 0x0003);
            foc->flags.enabled = 0;
            return;
        }
        /* ★ 2026-12-06 (P1): 进入动作集中到 FOC_Control_SetState 里
           (STARTUP 的进入动作 = 起 startup_tick + 设定启动电流) */
        FOC_Control_SetState(foc, FOC_STATE_STARTUP);
    }
}

static void FOC_DoStartup(FOC_Control_t *foc, float dt_s)
{
    /* I-F 开环强拖: 角度自己走, q 轴电流恒定, 等霍尔同步 */
    const float target_hz = foc->config.startup_hz;
    const uint32_t startup_ms = 2500;
    const uint32_t max_ms = 6000;
    uint32_t elapsed = foc->tick - foc->startup_tick;
    float omega_target;
    float erpm;

    if (foc->startup_tick == 0) {
        foc->startup_tick = foc->tick;
        LOGD("[STARTUP] I-F startup, target=%dmHz\n", (int)(target_hz * 1000.0f));
    }

    elapsed = foc->tick - foc->startup_tick;

    /* 转速斜坡: startup_ms 内从 0 线性升到 target_hz, 之后保持匀速 */
    if (elapsed < startup_ms * FOC_TICKS_PER_MS) {
        omega_target = 2.0f * 3.14159265f * target_hz / foc->config.pwm_freq *
                       (float)elapsed / (float)(startup_ms * FOC_TICKS_PER_MS);
    } else {
        omega_target = 2.0f * 3.14159265f * target_hz / foc->config.pwm_freq;
    }

    foc->startup_omega = omega_target;
    foc->angle.theta += omega_target;
    while (foc->angle.theta >= 6.28318531f) foc->angle.theta -= 6.28318531f;
    while (foc->angle.theta < 0.0f) foc->angle.theta += 6.28318531f;

    /* I-F 拖转电流: 用独立的 startup_current(不再用 align_current*0.5=1.0A).
       实测 1.0A 时转子只被拖到 ~13eRPM 就滑脱、6s 超时进 FAULT(42BLH90 齿槽
       转矩较大, 1A 在临界上). */
    foc->current_loop.iq_ref = foc->config.startup_current;
    FOC_UpdateCurrent(foc);

    /* 同步判据: 已同步 + 霍尔扇区合法 + 已拖过 0.3s + 转速>8eRPM ⇒ 交接给闭环 */
    erpm = AngleObserver_GetOmegaFiltErpm(&foc->angle, foc->config.pwm_freq);
    /* 同步到就尽早交接(>0.3s 且已有转速), 并把开环拖转累积的巨大机械行程清零,
       否则目标0/45/90 要追几千度 → 永远顶/振/跑飞, 无法调闭环.
       判据放宽到 8eRPM: 霍尔表零点已在 ALIGN 阶段自动校正, 交接后闭环不依赖
       "转多快", 只要霍尔有效即可(原来卡 >20, 实测拖转只有 ~13 就判失败). */
    if (foc->angle.synced &&
        foc->hall.state >= 1U && foc->hall.state <= 6U &&
        elapsed > (300U * FOC_TICKS_PER_MS) && fabsf(erpm) > 8.0f) {
        foc->startup_done = 1;
        foc->flags.hall_synced = 1;
        /* ★ 2026-12-06 (P1): 交接的全部清零/零点动作集中在
           FOC_State_OnEnter(POSITION_LOOP) —— 原来这一大段内联在状态赋值处,
           换状态的人根本不会想到还要做这些。 */
        FOC_Control_SetState(foc, FOC_STATE_POSITION_LOOP);
        LOGD("[STARTUP] Synced erpm=%d hold@%dmdeg\n",
             (int)erpm,
             (int)(AngleObserver_GetMechDeg(&foc->angle, foc->config.pole_pairs)
                   * 1000.0f));
        return;
    }

    if (elapsed > max_ms * FOC_TICKS_PER_MS) {
        LOGW("[STARTUP] Timeout, hall not synced\n");
        FOC_Control_SetFault(foc, 0x0002);
    }
}

static void FOC_DoCurrentLoop(FOC_Control_t *foc, float dt_s)
{
    FOC_UpdateAngle(foc, NULL);
    FOC_UpdateCurrent(foc);
}

static void FOC_DoSpeedLoop(FOC_Control_t *foc, float dt_s)
{
    uint8_t mi = foc->config.motor_id;
    float erpm_now;
    float iq_target;

    FOC_UpdateAngle(foc, &erpm_now);

    /* 速度反馈低通(τ≈100ms): 霍尔瞬时值每拍可跳几百 eRPM, 不滤会把速度环推成 bang-bang */
    s_erpm_filt += 0.0005f * (erpm_now - s_erpm_filt);
    iq_target = SpeedLoop_Update(&foc->speed_loop,
                                 s_erpm_filt,
                                 foc->speed_ref_erpm_cmd,
                                 dt_s,
                                 foc->tick);

    /* 把速度环的输出交给电流环(d 轴恒为 0 ⇒ 全部电流用来出力矩) */
    foc->current_loop.id_ref = 0.0f;
    foc->current_loop.iq_ref = iq_target;

    /* 出到功率级(电流环 → SVPWM → TIM1) */
    FOC_UpdateCurrent(foc);
}

/* 位置环增益 (2026-10-01 v3)
   kp = A/deg, ki = A/(deg·s) 积分, kd = A/eRPM 速度阻尼
   2026-10-01 改为"强阻尼+低增益+速度门控积分": 该机构静摩擦大(起动~1.15A)、
   一动又很轻快, 实测出现 **±1个霍尔扇区(±15°机械)、~3Hz 的极限环**
   (日志: Tgt=45 时 Pos 在 29.20/59.51 之间来回, err 永远 ±15°, arr 永远 0,
    Iqref 在 ±1.8A 饱和来回; Tgt=0 时同样 ±16°)。
   能量来源三个: ① kp 太大 ⇒ 相当于继电器, 一冲就过; ② 阻尼用的速度滤波
   0.1s 太慢(在 3Hz 上有 ~100° 相位滞后, 不但不阻尼反而助推); ③ 积分的
   90° 相位滞后推着 stick-slip 循环。
   v3: kp 0.060→0.040; kd 0.0030→0.0060(并在 12ms 快滤波上算);
   积分只在"转子不动"(|v|<40eRPM)时才增长, 一运动就冻住/缓慢泄放。 */
#define POS_KP_A_PER_DEG     0.040f
/* 位置积分 KI(A/(deg·s)): 只当"破静摩擦的小助手", 绝不能主导驱动。
   ⚠ 2026-10-11 实测教训: 原值 0.25 配上 90° 误差 = **22.5 A/s**, 而门控
   (|v|<40eRPM) 在起步时天然成立 ⇒ 60ms 就把积分顶到上限 1.4A ⇒ 起步等于
   "速度环 + 1.4A"≈ 2.5A 满力矩 ⇒ 100ms 内把转子加速到 ~1300°/s(日志:
   `Pos` 从 -0.01 一跳到 **134.47**, `vsp=590`), 远超规划曲线(当时只允许
   172eRPM) ⇒ 2.5A 也刹不住 ⇒ 冲过目标 44° → 反向再来 → **±37° 极限环**
   (Tgt=90 在 59.5°~134.5° 之间永不停)。同时把门控收紧成"真堵转"
   (POS_INTEG_STALL_TICKS 内没有霍尔边沿) ⇒ 运动中永不积分、不会绕积。 */
#define POS_KI_A_PER_DEG_S   0.25f
/* (历史) 阻尼增益 kd 与"近区加大阻尼/速度死区"三个版本(2026-10-09c/e/g)
   已全部被下面的三段式速度规划(2026-10-09i)取代 —— kd 形式最终败在:
   ① 冲过目标是因为"误差还是正的 ⇒ P 仍在往前推", 而阻尼上限就那么大,
      两者相消(实测卡住/过冲时 Iqref 只有 ±0.6~1.5A);
   ② 停转时观测器残留的"假速度"经 kd 把 P 项抵掉, 还得再加死区去补。
   现在只用 POS_DAMP_MAX_A 作刹车项限幅。 */
/* ---- 三段式速度规划限速 (2026-10-09i, 取代旧的"近区阻尼+死区") ----
   用户要的"启动加速 / 匀速 / 接近目标减速"在这里实现成**只限速、不跟踪**:
     阶段1 启动: 由 P+积分驱动, 力矩上限 2.5A —— 起步力矩不被削弱(齿槽需
                ~1.5A 才能拉出, 不能掐)。
     阶段2 匀速: |v| 被限在 POS_VCRUISE_ERPM(300eRPM ≈ 75 机械rpm ≈ 450°/s)。
     阶段3 减速: 进目标 POS_DECEL_ZONE_DEG(45°) 内, 允许速度按 γv=K×√d 收缩
                (15° 处 100eRPM/150°/s, 4° 处 52eRPM, 1° 处 26eRPM) —— 这
                就是 v²=2·a·d 的运动学减速曲线, 到目标正好降到 0。
   超过允许速度才刹车, 没超速时阻尼完全为 0 ⇒ 对速度反馈的噪声/边界抖动
   免疫(真做成速度环会把 ±50~100eRPM 噪声放大成电流抖动, 就是 2026-09-30
   那次嗡振的成因); 而停转时的"假速度"也不再抵消 P 项。 */
/* ★★ 2026-10-11b 关键修正: 速度曲线改成**单一 √ 曲线 + 巡航上限**, 去掉
   "45° 处换段"。10-11a 实测 Tgt=180 又摆不停(90↔207 来回 7 次破黏), 数据算得:
   在 45° 换段瞬间 v_lim 从 300 一步跳到 174eRPM, 而 v_cmd 只能按 DEC 斜坡下坡
   (~105ms), 这 105ms 里转子仍以 ~450°/s 飞 ⇒ 误差只剩 30° 时实测速度还有 ~300eRPM
   (允许值的 2 倍) ⇒ 2.5A 刹车从 528°/s 需要 28° 才停, 而只剩 15° ⇒ **必然冲进
   下一个齿槽 195.47°**; 而那儿环路只有 -1.3A(P+I 全上也只有这么多)拉不出来
   (起动要 >1.15A, 齿槽更深) ⇒ 只能靠 200ms/2.5A 破黏脉冲, 而那个脉冲太狠
   (200ms 把转子甩回 90°, 105° 行程) ⇒ 冲 195 → 踢回 90 → 再冲 = 死循环。
   所以: ①曲线连续 —— √ 从 d=(V/K)²=100° 起接管, 换段处 200eRPM 两侧相等、无跳变;
   ②巡航 300→200eRPM(450→300°/s), 动能降到 1/2; ③KV 0.010→0.015,
   同样 100eRPM 误差给 1.5A ⇒ 跟得住曲线; ④破黏脉冲 200ms→60ms 且"一见霍尔
   边沿立刻收手" ⇒ 它只负责"破"黏, 不再负责"推"。 */
#define POS_VCRUISE_ERPM    100.0f  /* ★10-11m 200→100: 实测本机"齿槽能擒住的极限速度"
                                       就在 ~130eRPM(200°/s)附近 —— 超过它就会冲过
                                       一整个齿槽(15.5°), 于是正反推变成继电器极限环。 */
#define POS_ACC_ERPM_S       1200.0f /* 加速段加速度上限(eRPM/s) */
#define POS_DEC_ERPM_S       2000.0f /* 减速段减速度上限(eRPM/s) */
#define POS_JERK_ERPM_S2    12000.0f /* 加加速度上限(eRPM/s²): 加速度用 100ms 升满 */
#define POS_DECEL_ZONE_DEG  100.0f   /* =(V_CRUISE/K)²: 超过它才被巡航限住 */
#define POS_DECEL_K_ERPM     14.0f   /* v_lim=K×√d: 100°→140(封顶到 VCRUISE=100) */
#define POS_KV_A_PER_ERPM    0.008f  /* ★★10-11n 0.025→0.008: 速度环增益(A/eRPM)。
                                        被控对象是“1A → ~10000°/s²”这种极高增益 +
                                        测速固有 ~30ms 滞后 ⇒ 回路带宽必须 ≲8Hz 才稳。
                                        0.025 对应 ~16Hz(相位滞后 >100°) ⇒ 必摆；
                                        0.008 ≈ 8Hz, 而且它把“驱动=滑动摩擦 1.18A”
                                        对应的稳态速度差放在 ~148eRPM ⇒ 实际爬行
                                        速度只有 50~100eRPM(75~150°/s) —— 正好落在
                                        “齿槽能擒住(≤130eRPM)”的区间里。 */
/* 驱动电流限幅(2026-10-11g): 与"刹车"分开。
   ⚠ 本机构非常轻 + 阻滞大: 要动必须 >1.15A(过静摩擦), 而 1.15A 在它身上
   就是 ~10000°/s² —— 实测 1.86A 下 34ms 就飞到 674°/s。若驱动不单独限幅,
   起步就是 2.5A 满推 ⇒ 两三个扇区就冲过目标 15~80°。
   这里把**驱动**(电流方向与运动同向)限在 1.6A(刚好过静摩擦); **刹车**
   (电流与运动反向)仍放开到 POS_DAMP_MAX_A(2.5A), 保证刹得住。
   卡在齿槽里需要更大扭矩时, 由"堵转才增长的位置积分"(最多 0.8A)补上,
   总上限仍是 POS_IQ_CAP_A(2.5A) —— 也就是"平时温柔、卡住时凶"。 */
#define POS_IQ_RUN_A         1.5f    /* 驱动(加速)方向电流上限 ★10-11m 1.6→1.5 */
#define POS_ARRIVE_V_ERPM    40.0f   /* 到位还需 |v|<它: 还在飞就继续用环刹车 */
/* ★ 2026-10-11j "温柔脱困区": |err| 小于它时, 一旦"基本没动"就不再给
   速度环驱动电流, 只让堵转积分慢慢长到破黏阈值(≈1.2~1.6A)。
   理由(本机物理): 1.15A 是静摩擦阈值, 而 1.86A 就能把转子推到 674°/s —— 
   脱困扭矩离阈值越近, 加速度越小(≈1000~2000°/s² 而不是 8000+), 走完一个
   齿槽(15.5°)就慢得多, 环路才有机会在"下一个齿槽"把它刹住。远目标(|err|
   大)时照旧全速驱动——那里走得快才重要。 */
/* ★ 2026-10-11s 20°→13°: 一个齿槽的静差必须能修。
   实测(10-11r 日志, 三个目标全部中招):
     Tgt=0  → Pos=15.47 err=-15.47 **卡 5 秒不动**, Ipos=-0.80A/Iq=-1.3A 恒顶(发热), arr=0
     Tgt=90 → 卡在 err=12~18° 九秒不收敛, arr=0
     Tgt=45 → 在 29.21/44.48 之间 ~1Hz 一跳一跳
   机理: |err|=15.5° 落在 20° 的温柔区内 ⇒ 前馈被撤掉, 只剩 ≤0.8A 积分
   (< 破黏 1.15A) ⇒ 推不动; 而破黏脉冲门槛抬到 20° 后又打不到它 ⇒ 永远差一个齿槽。
   ⚠ 2026-10-11t 把这一条**收回 20°**了: 10-11s 把温柔区缩到 13° 后, |err|∈[13,20]
   时前馈(1.25A)不再受"转子已停"的约束 ⇒ 在振荡中也被上, 电流直接冲到 ±2.5A.
   现在"一个齿槽的静差"改由**独立、有条件**的"掰一格"负责(见 POS_HOP_MIN_ERR_DEG)。 */
#define POS_GENTLE_ZONE_DEG  20.0f
/* ★★ 2026-10-11n 滑动摩擦前馈: 本机滑动摩擦≈1.18A, 用它把“起步/爬行”的
   基本力补上(详见 FOC_DoPositionLoop 里的长注释)。误差 ≥ POS_FF_RAMP_DEG
   时给满前馈, 小于它线性衰减到 0(免得目标附近来回翻号)。 */
#define POS_FF_FRIC_A        1.25f
/* ★ 2026-10-11r 5°→15°: 前馈的斜坡就是近目标的**等效位置增益**(1.25A/斜坡)。
   5° 时是 0.25A/° —— 而位置读数在扇区边界会以 ±7.7°(半个扇区)成台阶跳,
   一个台阶就是 ±1.9A 的继电器式换向(>破黏 1.15A) ⇒ 必然把转子推过边界,
   然后再推回来 = 自持极限环(实测按 1 后 ±12° 摆 4 秒不停)。
   15° ⇒ 0.083A/°, 一个 7.7° 台阶只有 0.64A < 1.15A ⇒ 转子在齿槽里待得住,
   读数不再跳, 死区 100ms 一满就锁住 ⇒ 静止。真差一个齿槽(15.5°)时
   前馈 1.25A 仍 > 破黏 ⇒ 该修的时候还是修得动。 */
#define POS_FF_RAMP_DEG     15.0f
/* ★★ 2026-10-11p 到位死区(施密特触发器) —— 专治"到位后高频小幅振动":
   实测(10-11o 日志, Tgt=0): 到位后 `Pos` 在 ±5° 以 ~1.2Hz 来回, 而
   `ob/vp/vsp` 却在 ±100~500eRPM 之间刷(尖刺), 环路于是持续给 ±1~2A
   ⇒ 转子被反复掘动 = 用户说的"微小但频率很高的振动"。
   物理原因: 半个霍尔扇区(7.7°)以内的位置本来就测量不准, 而速度只能由
   这个不准的位置微分成 —— 全是尖刺。拿尖刺×Kv 出电流 → 自激。
   对策: 位置误差自己做一个带回差的死区(施密特):
     · `|err| < 4°` 且基本停住 → 进入死区: **完全撤力**(靠齿槽自己保持),
       之后**不再理会任何速度估计**(它们不可信);
     · 直到 `|err| > 12°`(差不多一个齿槽) 才重新介入。
   代价: 目标周围 12° 内不再修 —— 但目标就是齿槽, 读数的分辨率也只有
   半个扇区(7.7°), 在那以内"修"本来就修不准, 只会振。 */
/* ★★ 2026-10-11ah 6.0→7.5: 实测(10-11af 日志, Tgt=360)读数在 360.00↔365.90
   之间跳, err 稳定在 **-5.77 ~ -6.06**, 而进死区要 |err|<6.0 连续 100ms ⇒
   每次都差 0.06° 进不去, 环路于是拿 1.30A 一直顶着(2 秒), 一抖动就把转子
   掘出去。7.5 仍在"半格读数虚偏(5.9)"之上、真实一格静差(11.9)之下。 */
#define POS_HOLD_IN_DEG      7.5f    /* 进入死区: |err| 在这个以内 */
/* ★★ 2026-10-11aa 15.5°→9° —— 这里是本轮找到的**致命死锁**:
   观测器在无边沿时按"最后速度×τ"继续外推, 而外推最多只能走完**一个扇区**
   (15.47°机械)。实测(10-11z 日志) `Pos=195.47 Tgt=180.00 err=-15.47
   Iqref=-0.00 adv=+30.95 dte=2000→7600` —— 读数正好停在扇区末端,
   而 15.47 **小于** 15.5 ⇒ 这个死区永远退不出去 ⇒ 环路永久撤力,
   一个齿槽的静差再也修不回来(日志里 arr=0、一条 CREEP 都没有)。
   退出阈值必须**低于一个扇区**: 取 9°(且 > POS_ACCEPT_BAND_DEG 8°,
   不会在半个扇区内来回抖)。同时观测器的外推时间常数已从 35ms 缩到
   10ms(见 angle_observer.c), 从源头把虚位移压到 0.7°机械以内。 */
/* ★★ 2026-10-11ah 9→13: 死区一旦进入(hl=1)就**不该**被半个扇区的读数
   抖动叫醒 —— 恰恰是它把 Tgt=0 那一份日志救成了完全安静的(hl=1/Iqref=0.00/
   dte 一直涨)。13 < 一格齿槽(15.47) ⇒ 真的丢了一格仍然会醒过来修。 */
/* ★★ 2026-12-28c 退出死区的门限要按"本台电机的扇区宽"算:
      hold_out = min(POS_HOLD_OUT_DEG, POS_HOLD_OUT_FRAC × 扇区)
    上面的 13° 本来就是"0.84 × M1 的 15.47° 扇区"。换成 pp=20 的 M2 后:
      · 进入死区已跟着 arrive_tol 缩到 2°(|err|<2°)  ← 之前就有的夹取
      · 退出却还是写死的 13°(= 4 个扇区!)
      ⇒ 2~13° 成了"既不出力也不判到位"的夹缝: 实测(28b 日志) M2 落点
        err=-2.84° 时 hl=1 / ps=3(SETTLE 撤力) / arr=0, PWM 静音后
        **永远不修**, 只剩 `[POS] BLOCKED? err=2841mdeg` 报警刷屏。
    现在: M1 min(13, 0.84×15.47=13.0)=13.0 ⇒ 与原来逐位相同(不动手感);
          M2 min(13, 0.84×3.09=2.60)=2.60 ⇒ 残差 >2.6° 就退出死区重新出力。 */
#define POS_HOLD_OUT_FRAC    0.84f
#define POS_HOLD_OUT_DEG     13.0f/* 进入死区前 "|err| 连续在容差内" 的时长. 用**时间**而不是瞬时速度判断
   "停下来了没有" —— 因为本机速度反馈在目标附近全是尖刺, 用不了。
   飞掠(300~600°/s)穿过 ±6° 只停 ~40ms, 而真停住会持续几百ms ✓ 区分得开。 */
#define POS_HOLD_SETTLE_TICKS (100U * FOC_TICKS_PER_MS)

/* ★★★ cal25 位置律分频（省 CPU）
 * --------------------------------------------------------------------------
 * 实测(cal23 [PROF]): 20kHz 每拍 24.7us(保持) / 35us(运动), 其中:
 *     st=0(只跑外壳+DoIdle)  = 4.15us
 *     st=5(角度+位置律+电流环) = 24.66us
 * ⇒ **位置律那一大坨(几十个 if/else、观测器、爬行、冻结判定)占 20us**,
 *   而它的物理带宽只有 3Hz —— 根本没道理跑 20kHz。
 *
 * 现在把它降为 **控制拍频 / POS_LAW_DIV**。基线(20kHz + DIV=2)的位置律
 * 实际跑在 10kHz、dt=100us；改到 10kHz 拍频后 DIV 必须同步改成 1，才能
 * 保持"位置律 10kHz / dt 100us"这个已实测通过的行为不变。
 * （想再省一半 CPU 可以把 DIV 改成 2 ⇒ 位置律 5kHz，物理带宽 3Hz 仍够，
 *   但那是另一个变量，需要重新实测。）
 * **下面这些仍然保持控制拍频**（它们依赖拍频的时间分辨率，不能降）:
 *   · FOC_UpdateAngle()      → 电流环的 Park 角度，必须每拍更新
 *   · 霍尔边沿计数 s_pos_win10_edges / s_pos_dir_run
 *   · 10ms 位置差分测速窗
 *   · s_pos_erpm_filt 低通（τ=12ms，降频会变成 24ms）
 *   · 100ms 扇区计数窗 / 跑飞保护 / 堆转看门狗
 * 跳过的拍只跑 FOC_UpdateCurrent()，iq_ref 沿用上一拍（电流环仍每拍）。
 *
 * 所有 tick 计时器（POS_*_TICKS）不受影响 —— foc->tick 还是在
 * FOC_Control_Run 里每拍 +1。需要一键回到原行为: 改成 1U。
 * -------------------------------------------------------------------------- */
#ifndef POS_LAW_DIV
#define POS_LAW_DIV 1U      /* 10kHz 拍频下 = 位置律也 10kHz(dt 100us, 与 20k/DIV2 等效) */
#endif

/* ★ cal26: 判定"已经滑走一个齿槽"的门限(机械°)。
   到点撤力后转子可能溜回上一个齿槽(实测 16.7°), 这时必须立刻重新介入,
   不能死等 settle(松手静默)和积分开闸超时 —— 那要 0.77s 才爬得回来。
   取 13°(= POS_HOLD_OUT_DEG) ⇒ 覆盖一个齿距(15.47°)的 84%, 正常在目标
   附近的小幅摆动不会触发。 */
#define POS_REENGAGE_DEG     13.0f
/* ★★ 2026-10-11ah 近目标"松手静默"(settle) ------------------------------------
   实测(10-11af 日志, Tgt=180)转子在 **161.0 ↔ 187.3** 之间以 ~5Hz、±13° 永续
   摆动, `Iqref` 在 ±1.30A 之间翻, 12 秒不停; 同一份日志里 Tgt=0 却完全安静
   (`hl=1 arr=1 Iqref=0.00`, dte 一路涨)。差别**只在**有没有进到到位死区。
   机理(三段互相喂能量):
     ① 1.30A 的前馈在 15.5° 内就能把转子加速到 **400~700°/s**(实测 137→187°
        只用 102ms), 而齿槽能擒住的上限只有 ~195°/s ⇒ 必然冲过目标一格;
     ② 冲过之后误差翻号, 环路想刹车 —— 但**滤波速度(τ=12ms)在换向瞬间还带着
        旧方向的数值**(实测 `vsp=+205eRPM` 而 `vp=-462eRPM`, 转子明明在倒着
        走), 于是"刹车"变成"顺着运动方向推", 把转子又撅回来 ⇒ 误差再翻号;
     ③ 这个区间读数分辨率只有 15.47°, 误差本身就在 0↔16.66 之间跳, 环路
        **没有**可靠判据说"已经到位了"。
   对策(本机唯一稳的路子): 近目标**跨过一次霍尔边界就整体松手一段时间**,
   让齿槽自己把转子接住 —— 不推、也不刹(这 250ms 里的速度估计没有意义)。
   触发条件刻意选成"上一条边沿间隔 >100ms": 那说明这是一次**从静止起步的
   离散小步**, 而不是 30ms 一条边沿的高速飞掠 ⇒ 高速进近时照旧由刹车接管。 */
#define POS_SETTLE_TICKS      (150U * FOC_TICKS_PER_MS)   /* 松手静默时长
                                             ★ cal26: 250→150ms。到点回弹后这 250ms
                                             里一直是撤力状态, 是 0.77s 恢复时间的一半。 */
#define POS_SETTLE_SLOW_DT    (100U * FOC_TICKS_PER_MS)   /* 上一条边沿间隔 > 它 ⇒ 视为"离散小步" */
#define POS_SETTLE_ARM_DEG    10.0f          /* 只在 |err|< 它 时触发(近目标) */
/* ★★ 2026-10-11ai 近目标“只允许不足以起步的电流”
   本机实测破黏 1.15~1.6A、滑动摩擦 ≈1.18A。把近目标(|err|<35°)的电流卡在
   **0.85A** 以下 ⇒ 环路**自己不可能把转子从齿槽里拽出来**, 也就不可能
   因为“读数跳变 + 速度符号错”而把机构摇起来; 真要从静止起步只能靠爬行脉冲
   (POS_SOFT_IQ_A=1.30 起步, 限时 80ms, 跨边沿即撤)。 */
#define POS_SOFT_HOLD_A       0.85f
/* ★★ 2026-10-11aj 近目标“真在飞”的**快**判据 + 最后一段刹车
   实测(10-11ai 日志, 按 `8`=360°): 进近时真实速度已到 **600~750°/s**(规划的
   巡航只有 150°/s), 而速度估计在中等速度下低估 3~4 倍 ⇒ 环路还在“驱动”
   ⇒ 以 ~600°/s 冲过 360° 齿槽(它只能捣住 ≤195°/s)⇒ 跑到下一个齿槽
   (375.47) 再被推回来 ⇒ 用户看到“抖动几次然后停止”。
   而“快到慢”的判据不能用速度估计(它是坏的), 也不能只用 dt(边界抖动时
   dt 也很小)。用**连续同向边沿数**:
     · 边界抖动: hall.dir 每一条边沿就翻一次 ⇒ 连续同向数永远是 1;
     · 真在运动: 每条边沿都往同一方向走 ⇒ 600°/s 时 3 条边沿只要 75ms。
   满足“连续同向 ≥3 且距最后边沿 <100ms”就允许刹车(幅值按速度估计、方向用
   hall.dir —— 离散量, 不会被 ±1600eRPM 的假速度带错), 而且只在最后
   POS_SOFT_BRAKE_DEG(~12°) 内生效: 这里刚好是“冲过一格”与“停早了”的分界。 */
#define POS_DIR_RUN_MIN       3U              /* 连续同向边沿数阈值(≈3 个扇区=47°) */
#define POS_DIR_RUN_TICKS     (100U * FOC_TICKS_PER_MS)    /* 且最后边沿在 100ms 内(⇒ >≈155°/s) */
#define POS_SOFT_BRAKE_DEG    12.0f           /* 只有最后 ~12° 内允许满力刹车 */
/* ★★ 2026-10-11ai 位置读数跳变 ⇒ 立即撤力
   `s_pos_jump_cnt` 是已有的“物理上不可能的位移”计数器(10ms 窗口里位移超过
   窗口内边沿数所允许的最大值)。它一跳就说明**位置通道此刻不可信** ——
   此时拿它算出来的误差/速度去给电流, 只会把机构掘起来(实测 20~40Hz 抖动,
   `jp` 2.4s 涨到 137)。所以: 检测到跳变就彻底撤力一段时间, 让机构自己停下
   来(停下后霍尔就不再抖、读数自然恢复), 再重新评估。
   `..._MAX_TICKS` 是安全帽: 连续跳变最多只让环路安静这么久, 之后必须
   重新介入(防止两个齿槽边界永久互刷导致环路永久罢工)。 */
#define POS_FREEZE_TICKS      (150U * FOC_TICKS_PER_MS)
#define POS_FREEZE_MAX_TICKS  (400U * FOC_TICKS_PER_MS)
/* ★★ 2026-10-11q 测速"物理可信度限速": 本机最大加速度实测 ~25000°/s²
   (= 167eRPM/10ms = 0.83eRPM/tick), 所以**每一拍**测速不可能变超过几个 eRPM。
   但位置读数偶尔会整扇区误跳(扇区序号判错/边界抖动), 位置差分就会在 10ms
   窗口里报出 ±1000eRPM 的假尖刺(实测: 转子往后走, `vp` 却报 +1018)。
   这种尖刺一进控制律, 环路就从"刹车"瞬间翻成"满推" ⇒ 转子被推到另一边
   ⇒ 再过目标又翻回来 ⇒ **±20° 持续摆动**(用户按 `1` 后看到的就是它)。
   限速取 3eRPM/tick(允许到 ~90000°/s², 真动力学限幅 0.83 的 3.6 倍),
   真加速完全不受影响, 只挡住物理上不可能的跳变。 */
/* ★★ 2026-10-11r "速度可信度"总修正(替代 10-11q 的每拍限速)
   ------------------------------------------------------------
   10-11q 的"每拍限速 3eRPM"实测**无效**: 10ms 位置差窗口有 200 拍,
   200×3 = 600eRPM ⇒ 一个 ±1000eRPM 的假尖刺照样能爬进滤波器; 更糟的是它
   把**观察器那一路**(边沿测速, 它在 ±150~280eRPM 之间合法地刷)也一起钳住了,
   于是 `vsp` 只剩被污染的差分值, 恒在 -40~-100eRPM(实测 10-11p 日志)。
   而 `vsp`≈-50 乘 Kv=0.008 就是 **0.4A 持续真电流**, 还会让"|v|<40"的
   温柔脱困区/到位撤力两个判据**永远不成立** ⇒ 环路在目标附近永远推来推去
   ⇒ 转子被推过扇区边界 ⇒ 读数跳半个扇区 ⇒ 误差翻号 ⇒ 反向推 = 用户看到的
   "按 1 到目标后来回摆"。
   现在改成"闸门 + 可信度"两条:
     · 位置差闸门: 窗口内跨了几条霍尔边沿, 就限定位置读数最多能变几个扇区;
       超出就是"读数跳变"(扇区序号判错/整圈滑), 这一路直接丢掉不融合。
     · 动/静判定: 50ms 位置差窗口连续 3 个(150ms)都真的挪过 POS_MOVE_DEG,
       才算"真的在动"(s_pos_move); 否则环路把速度当 0 用。
       转子停在扇区边界时读数会以 ±半个扇区来回跳, 单窗口挡不住,
       连续 3 个窗口挡得住 —— 真运动必然满足, 抖动不满足。 */
/* ★ 2026-12-27: 扇区宽度改为由极对数推导(CFG_SECTOR_DEG_MECH = 60/pp), 不再写死 15.467。
   POS_SECTOR_MEAS_MULT = 实测平均扇区 / 理论扇区 = 15.467 / 15.0 = 1.0312 ——
   实测值比理论(4 对极 ⇒ 15.0°)宽 3%, 保留它以免改动现有标定。
   换电机时: 没有实测数据就设 1.0, 让 POS_SECTOR_DEG 直接等于理论扇区宽。 */
#define POS_SECTOR_MEAS_MULT 1.0312f
#define POS_SECTOR_DEG       (CFG_SECTOR_DEG_MECH * POS_SECTOR_MEAS_MULT)  /* 基准电机的扇区宽 */
/* ★ 2026-12-27p: 运行期按本台电机极对数取(两台可不同型号, 见 motor_config.h) */
#define POS_SECTOR_DEG_M(pp) (CFG_SECTOR_DEG_MECH_PP(pp) * POS_SECTOR_MEAS_MULT)
#define POS_WIN_N0_MAX_DEG   8.0f     /* 10ms 窗口内 0 条边沿时的最大可信位移 */
/* ★★ 2026-10-11t 动/静判定改用"扇区序号净变化"(替代 10-11r 的 50ms 位置差+连续3窗)
   --------------------------------------------------------------------
   10-11r 用"50ms 位置差 + 连续 3 个窗口都动过"才能算"在动", 10-11s 实测它在
   **减速/换向**时必然出现"净位移≈0"的窗口 ⇒ 判成"停了" ⇒ 环路在**高速飞行中撤力**:
     t=57723 Pos=89.66 err=0.34 vsp=-2 mv=0 Iqref=0.00
     t=57758 Pos=68.34 err=21.66 vsp=-164 v50=-208   ← 35ms 后已经在 -400eRPM
   即: 转子刚从齿槽里脱出、正以 300~400eRPM 向目标滑去时, 环路以为它停了、
   直接松手(不刹车) ⇒ 冲过一个多齿槽 ⇒ 再满推 ⇒ **2Hz、±23° 的持续摆动**。
   改用"100ms 内 net 跨了几个扇区"作动/静判据: 它是**整数、单调**, 单点噪声
   改变不了它; 而 100ms 内净跨 <1 个扇区 ⇔ 平均速度 <103eRPM(<155°/s)
   ⇔ 靠摩擦只要 0.45° 就滑完 ⇒ 当"停了"处理绝对安全。
   ⭐ 关键认识: 转子真在动时, 偏大的速度估计只会"多刹一点"(安全方向);
     只有"停着却报大速度"才危险 —— 用净扇区数可以干净地把这两件事分开。 */
#define POS_SECT_WIN_TICKS   (200U * FOC_TICKS_PER_MS)   /* 200ms 扇区观察窗 */
/* ★★ 2026-10-11w 两个档的扇区数阀值(见 POS_SOFT_ZONE_DEG 注释):
   200ms 净跨 1 个扇区 ⇔ 平均 ≥77°/s=52eRPM(在动); 2 个 ⇔ ≥155°/s=103eRPM(真的在飞)。 */
#define POS_MOVE_SECT_MIN    1
#define POS_FLY_SECT_MIN     2
/* ★★ 2026-10-11w 近目标"温柔档" —— 物理依据是**齿槽能擒住的速度上限**
   ------------------------------------------------------------------
   实测(10-11v 日志, Tq=180): 预置电流生效后(实测 Iq 真到了 -2.0~-3.3A),
   转子在目标附近变成 **±15°~25°、5~10Hz 的持续摆动**:
     t=27731 Pos=195.47 err=-15.47 Iqref=-2.50 vsp=556 ob=702   ← 满刹 2.5A
     t=28135 Pos=195.47 err=-15.47 Iqref=-2.50 vsp=486
     t=28337 Pos=188.35 err=-8.35  Iqref=-2.50 vsp=284
   而这两行的真相是: **读数从 186.87 跳到 195.47(一个齿槽), 模型 adv 从 -3.62 走到 +30.95
   (完全无真实位移)**, 但由此算出的假速度 vsp=486eRPM 让环路以为"转子在飞"
   ⇒ 刹掉 2.5A ⇒ 真的把转子扇出去 ⇒ 误差翻号 ⇒ 反向再砸 2.5A = 自持大摆。
   物理约束: **2.5A = 25000°/s² ⇒ 35ms 就能把转子撺过一个齿槽(15.5°)** ——
   而位置分辨率只有 15.5° ⇒ 近目标的环路增益比可用值高 ~50 倍。
   而实测"齿槽能自己擒住的速度"就是 **~130eRPM(195°/s)**, 对应刚好过破黏的
   1.30A(净力矩 1.30-1.18=0.12A ⇒ ~1200°/s² ⇒ 走一个齿槽 ~160ms、末速 195°/s)。
   ⇒ 所以: **|err| < 35° 且"没在飞"时, 电流一律限到 1.30A 且不用速度项。**
     35° 的依据: 规划器曲线 v=14√d 在 d=35° 只允许 83eRPM(124°/s) < 155°/s
     ⇒ "进 35° 时本来就不是在飞" ⇒ 温柔档接手很自然。
     (再大就交给正常律: 那里误差/速度都可信, 且确实需要 2.5A 才能刹住。) */
#define POS_SOFT_ZONE_DEG    35.0f
#define POS_SOFT_IQ_A        1.30f   /* 爬行起始电流 */
/* ★★ 2026-10-11x 近目标爬行(带**回差**)—— 取代 10-11s 的"掰一格"
   ----------------------------------------------------------
   实测(10-11w 日志, Tgt=180 卡在 163.35° **整 7.4 秒**):
     读数 158.4↔168.2 以 **5Hz±5°** 来回振(h 在 2↔6 之间跳、adv 从 +27 到 -33),
     而 `Iqref` 也在 0.00/1.30 之间**切成 50% 占空比的脉冲**(因为驱动门限 20° 被读数振过了)
     ⇒ 平均力矩 0.65A **< 破黏 1.15A** ⇒ 转子永远脱不开; 而那串 1.3A 脉冲
     正是用户听到的"高频振动"。
   根因: 用**瞬时** |err| 开/关近目标驱动 = 把 1.3A 切成 50% 方波。
   对策:
     (a) **回差(施密特)**: |err| 超过 POS_SOFT_ON_DEG 才开(10-11aa 改 12°,
         因为齿槽间距实测 13.81~16.66° 不均匀, 门槛 15° 会漏掉 13.8° 的
         真实一格静差), 要掉到 POS_SOFT_OFF_DEG(8°) 以下才关 ⇒ 读数在
         边界 ±5° 振不影响;
     (b) **方向锁定**: 进入时记下方向, 之后不再逐拍看 err 符号(避免读数翻号导致方向抖);
     (c) **电流自适应上爬**: 从 1.30A 起, 每 200ms "没进展"就 +0.10A, 上限 1.80A ——
         实测本机各齿槽的破黏门槛在 **1.15~1.6A 之间变化**(固定 1.3A 有的齿槽推不动,
         固定 1.6A 又会撅过下一个齿槽)。转子一动就退出/复位。
   退出: |err|<8°(到位) / 读数符号反向(撅过一个齿槽) / 真的在飞(交给满力刹车)。
   连爬 POS_HOP_MAX 次仍进不了 ±6° ⇒ 认输: 撤力、报 GIVE UP、保持静差(按数字键重试)。 */
/* ★★ 2026-10-11ad 12°→9.5°: 实测(10-11ac 两份日志)按 '1'(45°) 后转子停在
   `Pos=33.10 err=11.90 Iqref=0.00` **9 秒不动** —— 而爬行的门槛正好是 12.0°,
   差 0.1° 不触发 ⇒ 白白留下 12° 静差(BLOCKED? 报警也是这个)。
   为什么会有 11.9° 的静差: 修好外推后读数是**偏保守**的(停在"刚跨过的那个
   边界"附近), 所以转子其实停在了**扇区出口那一侧的齿槽**(=目标本身)时,
   读数就会少掉约一个扇区 ⇒ err ≈ -12~-15°。这种"差一格"必须能修,
   而且方向是对的(往前推几度就跨过边界, 读数立刻回到目标附近)。
   门槛取 9.5°: 高于"无声接受带"(POS_ACCEPT_BAND_DEG=8°), 低于实测最小
   的一格静差(11.9°)。 */
#define POS_SOFT_ON_DEG       9.5f
#define POS_SOFT_OFF_DEG      6.0f
#define POS_SOFT_IQ_MAX_A     1.60f
#define POS_SOFT_STEP_A       0.10f
#define POS_SOFT_RAMP_TICKS   (200U * FOC_TICKS_PER_MS)  /* 每 200ms 没进展 +0.10A(按时间上爬, 保留兼容) */
/* ★★ 2026-10-11y 爬行的退出改成"**按位移**"
   ----------------------------------------------------------
   实测(10-11x 日志): 靠 `|err|<8` / `flying` / 变号 退出太慢 ——
     转子离开齿槽后读数要等它走完 15.5° 才从 195.47 变成 180,
     而 `flying` 判据(200ms 净跨≥2 扇区)也要 200ms 才成立
     ⇒ **多推了一整格**(实测 195.47 → 163.79 = 2 个齿槽)。
   改为: **从开始推的那一刻算, 读数在推动方向上相位移动超过 8° 就松手**
     —— 一个齿槽是 15.5°、而模型噪声只有 ±5°(实测), 8° 卡在中间很安全。
   这样松开时转子离目标还有 7.5°, 靠惯性+摩擦再走 0.8~4.2°(取决于电流大小)
     ⇒ 落在目标齿槽里, 由齿槽自己擒住。
   好处: 位移与电流大小**解耦** ⇒ 电流可以放心自适应上爬(1.3→1.8A),
     不管多大都只走一格。 */
#define POS_SOFT_TRAVEL_DEG   8.0f
/* ★★ 2026-10-11ah 600ms→80ms, 并且**与电流成反比**(见爬行块里的 pulse_max):
   实测 1.30A 下 15.5° 只要 ~100ms, 所以"限时 600ms"实际上等于没有限制 ——
   真正在起作用的只有"位移 8°"那一条, 而位移是按**读数**算的(边界附近虚偏
   ±5°)。电流上爬到 2.0A 时, 80ms 的行程会从 4° 涨到 30°(≈两格) ⇒ 就是
   用户看到的"推一下、冲两格、再推"。改成"等冲量"(电流越大脉宽越短)。 */
#define POS_SOFT_PUSH_TICKS   (80U * FOC_TICKS_PER_MS)    /* 单次推动最长 80ms(等冲量: 电流越大越短) */
/* ★★ 2026-10-11y 防抖: 进入爬行前必须有最短间隔, 两次"计一次尝试"也必须隔得够久
   实测(10-11x 日志): 快速摆动中读数反复跨过 15° 门槛又变号
     ⇒ **400ms 里就计了 4 次尝试** ⇒ 误判 GIVE UP ⇒ 之后 5 秒环路完全罢工,
     永久留下 15.5° 静差(`Tgt=180` 停在 195.47 / `Tgt=90` 停在 105.47 /
     `Tgt=45` 停在 29.21 全是这个原因)。
   现在: ① 上一次推动结束后至少等 300ms 才允许再推;
         ② 两次**计数**至少隔 600ms ⇒ 最快也要 2.4s 才认输(真正做到 4 次尝试)。 */
#define POS_SOFT_RETRY_TICKS   (200U * FOC_TICKS_PER_MS)
#define POS_HOP_TRY_MIN_TICKS  (600U * FOC_TICKS_PER_MS)
/* ★★ 2026-10-11aa 认输后"再试一轮"的间隔(见爬行块里的注释)。
   认输**不再是永久的** —— 实测认输后环路永久静默 3.1 秒以上, 只在日志里
   留下一个 15.47° 的静差, 而用户看到的却是"到位置后不再动"。 */
#define POS_SOFT_GIVE_RETRY_TICKS (1500U * FOC_TICKS_PER_MS)
/* ★★ 2026-10-11ab "停稳"才允许推: 距上一条霍尔边沿超过它(≈KICK 的堵转阀值)。
   实测(10-11aa 日志)转子在目标附近以 10~50ms 一条边沿的节律抖动时, 爬行
   每 300~900ms 还是推一次 ⇒ 每一次破黏都把转子抡出 20~40°, 再被推回来 ——
   ”推一下、冲出去、再推“ = 用户听到的"抖动"。只有真停住(无边沿)才推。 */
/* ★★ 2026-10-11ah 400→200ms: 上面那条"停稳才推"的保护现在由**松手静默**
   (POS_SETTLE_TICKS)接了一部分班(每次跨边界后强行撤力 250ms), 所以这里的
   等待可以缩短, 否则一次 16.66° 的爬行要等 3~4 轮 ×400ms 才走完。 */
#define POS_SOFT_QUIET_TICKS   (200U * FOC_TICKS_PER_MS)
/* ★★ 2026-10-11ad "转子确实在动"的判据 —— 距上一条霍尔边沿 < 它。
   为什么必须再加这一条(实测 10-11ac 两份日志): 位置环的 `v` 原来只有
   `s_pos_flying`(需连续 2 个 200ms 窗口净跨≥2 扇区) 和 `s_pos_move` 两条路,
   而 `SetPosTarget` 会把 `s_pos_sect_tick` 归零从新起算 ⇒ **每次换目标后的
   前 200~400ms 里两条都不成立** ⇒ `v=0` ⇒
     ① 速度环失去反馈 ⇒ `iq = 1.25 + 0.008×(v_cmd−0)` 被算成一个"大驱动"
        ⇒ 又因分档限幅判不出方向 ⇒ 给了 2.5A 猛推 ⇒ 实测 167° 的移动里
        转子冲到 **1748°/s(1165eRPM)**, 而规划只有 100eRPM(150°/s) —— 快 11 倍;
     ② 到目标前误差穿过 ±6° 时 `|v|<40` 成立 ⇒ 直接进"到位撤力" ⇒
        转子带着 ~1000eRPM 撞进齿槽 ⇒ 齿槽擒不住 ⇒ 甩过去再弹回来
        = 用户看到的"大角度到位后短暂抖动"(小角度距离短、速度低所以不明显)。
   ⇒ 用"最近有边沿"作第三条判据: 最直接(边沿=转子真的动过)、无滞后。 */
#define POS_EDGE_MOVE_TICKS   (80U * FOC_TICKS_PER_MS)
/* ★★ 2026-10-11ae 定时轨迹(命令 `t<角度> d<秒>` + 回车)
   --------------------------------------------------
   需求: 给定目标角度与"到达目标需要的时间"(秒), 把**时间**分成 9 份:
     第 1 份 = 起步加速, 第 9 份 = 减速, 中间 7 份 = 匀速。
   实现: 梯形速度曲线, 但斜坡内部用**升余弦(S 形)**而不是直线 ——
     加速段 v(t) = v_c·(1−cos(πu))/2, u=t/ta ⇒ 首尾斜率都为 0 = 抖动受限。
     直线斜坡在两端有 ±v_c/ta 的**加速度阶跃**, 而本机 1A≈10000°/s² ⇒
     那个阶跃就等于在齿槽里敲一下(正是前面几轮反复出现的"到位抖动/嗡嗡")。
   由"距离 D、总时间 T"反解巡航速度: 三段行程 = v_c·(ta/2 + tc + td/2)
     = v_c·8T/9 ⇒ **v_c = 9D/(8T)**。
   两个物理上限(超了就自动延长, 并把实际用时打出来):
     ① 巡航 ≤ POS_TM_VMAX_MECH_DEG_S(150°/s = 100eRPM, 齿槽能擒住的上限);
     ② 峰值加速度 = (π/2)·v_c/ta = 15.9·D/T² ≤ POS_TM_ACC_MAX_DEG_S2
        (2000°/s² ≈ 净 0.2A ⇒ 总电流 ≈1.38A, 仍在 POS_IQ_RUN_A(1.5A) 以内)。
   ⇒ 最短用时 T_min = max( sqrt(15.9·D/A_max), 9D/(8·V_max) )。
   位置闭环: 轨迹给出"位置参考 pos_ref", 用 KP×(pos_ref−读数) 修正速度指令
     (前馈 + 比例修正 = 经典轨迹跟踪)。注意读数分辨率只有半个扇区(7.7°),
     所以落点仍有 ±7° 的不确定度, 剩下的由普通近目标逻辑(死区/爬行)收尾。 */
#define POS_TM_PART             9.0f     /* 时间分 9 份 */
/* ★★ 2026-10-11ak 上限提高到 500°/s / 8000°/s²:
   用户要求“默认目标(≤360°)都在 1s 内完成” ⇒ D=360°、T=1s 时需要的
   巡航 = 9D/(8T) = 405°/s、峰值加速度 = 15.9D/T² = 5724°/s²。
   原来的 150°/s / 2000°/s² 会把这个请求自动延长成 2.7s。
   注意 500°/s 仍然**远低于本机能力**(空载 1A≈10000°/s²), 而齿槽只能擒住
   ≤195°/s —— 齿槽这一条不是靠巡航限制保证的, 而是靠**轨迹末速归零**
   (梯形曲线的收尾速度是 0), 所以提高巡航不影响到位安静度。 */
#define POS_TM_VMAX_MECH_DEG_S  800.0f   /* 巡航速度上限(机械°/s) */
#define POS_TM_ACC_MAX_DEG_S2   8000.0f  /* 峰值加速度上限(机械°/s²) */
/* ★★ 2026-10-11an 4 段时间分配 + 慢速逼近段(用户要求: “起步慢慢加速、
   到目标附近减速慢慢接近”)
   ------------------------------------------------------------------
   原来只有 3 段(1/9 加速 + 7/9 匀速 + 1/9 减速), 且减速末端速度=0:
   D=360°/1s 时峰值加速度要到 5724°/s²、减速率 3645°/s², 而且是**到点才
   停** ⇒ 实测(10-11am 日志)轨迹跑完时读数还差 16~22°(齿槽附近读数本身
   就有一个扇区的粒度) ⇒ 手头的力立刻掉到 0, 由“松手静默 + 爬行脉冲”接手
   ⇒ 用户看到的“突然刹车、然后正反转微调”。
   现在改成 4 段, 且**减速只降到 vapp=40°/s**, 再匀速逼近最后一段:
        加速 2/9  →  匀速 3/9  →  减速 2/9(→vapp)  →  逼近 2/9(vapp)
   好处:
     ① 峰值加速度降到 ~1/3(同样的 T、D), 起步平缓;
     ② 最后 2/9 的时间都在 ~40°/s 慢走 ⇒ **到目标前就已经“慢慢接近”**,
        而不是到点才停; 40°/s 远低于齿槽捣住极限 195°/s ⇒ 到位很柔;
     ③ 若期间读数已经跨到目标扇区(err≈0), 心跳会提前结束轨迹交给死区,
        两边都不会抢。
   距离关系: D = vc·(ta/2 + tc + td/2) + vapp·(td/2 + tapp)
     ⇒ 反解 vc(见 SetTimedTarget)。 */
#define POS_TM_TA_FRAC          (2.0f / 9.0f)   /* 加速占比(时间) */
#define POS_TM_TC_FRAC          (3.0f / 9.0f)   /* 匀速占比 */
#define POS_TM_TD_FRAC          (2.0f / 9.0f)   /* 减速占比 */
/* ★★★ cal30: 逼近段速度 40.0 → **28.0** °/s
   依据(cal29 日志, 第 3 次 `8`): 到位前 113ms 里读数从 331.44 跳到 360.66
   ⇒ **~257°/s**, 而齿槽能擒住的上限只有 **~195°/s** ⇒ 冲过齿槽被“弹簧”拉回
   一整个齿格(360.66 → **343.34**, -17.3°), 然后环路拿 1.96A 顶了 ~500ms
   才推回来 —— 就是用户感到的“到位后振动一下”。
   28°/s 只在最后 2/9 时间里起作用(末段少走 2°), 巡航 vc 几乎不变
   (D=360/T=0.81: vc 从 776 → 783), 所以对运动负载率/耗时无影响。 */
/* ★ 2026-12-27u: 下面 5 个量(POS_TM_VAPP_DEG_S / FRIC_STATIC_A / FRIC_SLIDE_A /
   A_PER_DEG_S2(=1/K) / FF_LAG_DEG / K_DEG_S2_PER_A)改成**每台电机一份的运行期值**:
   由 App_ConfigDefaults() 按 mot 装进 FOC_Config_t(见 motor_config.h 第 2 节),
   这里只是别名 —— 基准机(42BLH90)的数值与原值逐位相同。
   原因: M2 换成 20 对极的小电机后, 破黏电流从 1.45A 变 ~0.75A、1A 的机械加速度
   也小得多, 用旧电机的值会出现"停-走"蠕动(实测 ff 爬到 0.73A 才动、一动就撤力)。 */
#define POS_TM_VAPP_DEG_S       (foc->config.tm_vapp_deg_s)     /* 逼近段速度(机械°/s) */
/* ★★★ 2026-11-22 【新】加减速段时长上限(秒)
   ------------------------------------------------------------------
   问题(实测): 大角度时 T 很长 —— D=7201° ⇒ T=16.2s ⇒ ta=td=3.6s。
   转子要在低速区(齿槽“一顿一顿”的 384~681°/s 以下)慢慢爬 3.6 秒，
   表现为“起步力矩是慢慢爬上去的、全程卡顿”。

   做法: ta/td 一旦超过本值就夹住。
   ★★ 修订(用户要求): 被砍掉的加减速时间**不再补回匀速段** ⇒
      **总时长缩短、到点更早**，匀速段保持原来的 3/9·T 不变。
   例: D=7201° / 名义 T=16.2s, 本值=0.5s
        原算法: ta=3.60 tc=5.40 td=3.60 tapp=3.60  ⇒ T=16.2s, vc=789 °/s
        现在  : ta=0.50 tc=5.40 td=0.50 tapp=3.60  ⇒ T=10.0s, vc≈1210 °/s
   低速区停留时间从 3.6s 降到 0.5s。
   ★ A/B 结论(2026-11-22, 实机手感):
     0.5s = `A2g-T2` ⇒ 验收通过, **定为基线**;
     0.8s = `A2g-T3` ⇒ 用户实测「效果没有 500ms 好」, 已回退。
     ⇒ 起步段越短越好: 低速区(齿槽一顿一顿)的停留时间就是卡顿的直接来源,
       不要再往 0.8~1.0s 方向调。

   ⚠ 代价(必须知道): 行程 D 不变而时间变短 ⇒ **巡航速度 vc 会升高**，
     可能超过速度档(800°/s)。日志里会打 `v_cruise OVER speed band`。
     若实机受不了，只能靠 `t<deg> d<秒>` 把 d 给长一点。
   ⚠ 0.0f = 关闭，完全回到原来的 2/9 : 3/9 : 2/9 : 2/9 固定比例。
   本值只影响**定时轨迹**(数字键 / z / t<deg>)，不影响普通位置律。
   ------------------------------------------------------------------ */
/* ★ 2026-12-27w: 试过 0.5 → 0.8(想让加减速更柔和, 压低 M1 的 max|Iqref|)。
   ★ 2026-12-27x **实测回退**: 0.8 下 M1 `t3600` 的 max|tv|=35.6°/max|Iqref|=1.66A
     (0.5 时 34.8~35.7°/1.63~1.64A) —— 峰值没降; 峰值是"掉队 35° → trim 0.03A/°
     顶到 1.05A"造成的, 跟 ta 长度无关。加上 2026-11-22 的 A/B 本来就判 0.8 手感
     不如 0.5 ⇒ 回到 0.5(基线)。 */
#define POS_TM_ACC_TIME_MAX_S   0.5f
/* ★ 2026-12-27v: 逼近段(creep)时长上限(秒)。
   原来 tapp = 2/9·T 无上限 ⇒ `t36000`(T=81s) 的逼近段 **18 s / 250°**: 参考以
   28→0°/s 慢爬 250°, 而 Stribeck 前馈在 28°/s 只有 0.41A(M2)/0.71A(M1) < 破黏
   (0.7~0.8A / 1.15~1.45A) ⇒ 转子"停-走"蠕动, 实测 M2 走 234° 花了 14.5 s、
   M1 最后 25° 花 2.8 s(2026-12-27u 日志)。砍到 2 s 后逼近段只剩 ~28°(=vapp×2/2),
   蠕动只在最后几格。⚠ 与 ACC_TIME_MAX 不同: 这里被砍的时间**补回匀速段**
   (否则总行程对不上)。短行程不受影响: t360 → tapp=0.18s, t3600 → 1.8s 都 < 2s。 */
#define POS_TM_APP_TIME_MAX_S   2.0f
/* ★★ 2026-10-11am 轨迹改为“**物理模型前馈 + 小权限位置微调**”，完全不用测速
   ----------------------------------------------------------------------
   实测(10-11al 日志): 把轨迹的速度环增益提到 0.03 之后, **过程大幅抖动** ——
   `D=45°/1s` 的移动里读数 0→15.5→29.2→15.5→37.7→10.5→6.7→32.5→38.4→46.3,
   ±20° 来回, `Iqref` 在 ±2.5A 之间翻(继电器)。
   根因: **本机在 50~400°/s 这个区间的测速全是毛刺** —— 霍尔边沿间隔
   30~150ms, 位置差分又只有 15.47° 的粒度, 实测 `vsp` 在 ±250eRPM 之间来回翻,
   而真实速度只有 34eRPM。任何“速度误差×增益”都只会变成**继电器输出**:
   0.03×250eRPM = 7.5A → 限幅 2.5A ⇒ 电流在 ±2.5A 方波 ⇒ 转子被摇起来。
   对策: 轨迹期间**不用测速**, 电流由**实测物理模型**直接给出:
       iq = 摩擦前馈(按轨迹速度方向, 1.25A)
          + a_轨迹 × 0.0001A/(°/s²)     (实测 1A ≈ 10000°/s²)
          + 位置微调(增益 0.05A/°, 限幅 ±0.8A < 破黏 1.15A)
   因为轨迹曲线是解析的、模型是实测的 ⇒ **电流天生平滑**, 没有反馈噪声;
   而“位置微调”权限故意卡在破黏以下 —— 一个扇区(15.5°)的读数毛刺产生的
   0.8A **根本推不动转子**, 就不可能再自激。
   机理: 这是“前馈伺服”—— 摩擦项抵消摩擦、加速度项出业绩加速度, 剩下的
   位置误差只需要一个**常量偏置**(verr ≈ ±(1.25−fric)/0.05 ≈ ±7°)就能平衡,
   而常量偏置意味着**速度与规划完全一致**(零速度误差), 恰好是我们要的。 */
/* ★★ 2026-10-11ao: 摩擦前馈改成"速度相关(Stribeck)" —— 这是"起步/减速
   不平滑、有振动"的直接根因。
   实测(10-11an 日志解码):
     · `t180 d2`(D=180/T=2s, 规划巡航 138°/s): 起步后 100ms **读数已经
       超前规划 21°**, 300ms 时超前 50°, 峰值实测 860°/s(规划的 6 倍)
       ⇒ 转子一路跑在规划前面; 而位置微调只被允许 ∓0.8A, 最小命令
       = 1.25−0.8 = **+0.45A(仍在往前推)** ⇒ **环路永远饱和** ⇒ 电流在
       0.45~2.05A 之间打摆 = 电流方波 = 用户听到的振动。
     · `8`(D=270/T=1s) 中段 verr 在 −21°…+51° 之间摆(全程饱和), 读数增量
       在 110°/s 与 444°/s 之间跳。
     · `z`(D=134/T=1s) 反而干净 —— 因为它需要的力矩小(命令 ~0.70A)。
   ⇒ 两个结论:
     ① **1.25A 是"静摩擦(破黏)"而不是"滑动摩擦"**。滑动时只需 ~0.70A
        (实测 z 段: 命令 0.70A 就能稳住 ~230°/s)。拿静摩擦的值去维持
        匀速 ⇒ 多出 ~0.5A = 5000°/s² ⇒ 必然一路加速、环路饱和;
     ② 减速段更糟: 前馈仍是 ±1.25A, 位置微调最多拉到 ∓0.8A ⇒ 命令最低
        **+0.45A(还在往前推)** ⇒ "到目标附近减速"根本做不到, 只能等时间
        到点后硬切 ⇒ 就是用户说的"突然刹车"。
   对策: 摩擦前馈按速度成型(Stribeck) —— 静止时给到破黏电流(保证能起步),
   速度一上来就降到滑动摩擦值(保证匀速时不再自加速):
        命令 = 摩擦(v_轨迹) + a_轨迹/10000 + 位置微调 + 速度阻尼
   · 起步: v=0 ⇒ 1.45A(刚好顶住静摩擦), 而 a_轨迹 从 0 平滑长起来
     (S 曲线 a(0)=0) ⇒ **净力矩从 0 平滑增加 ⇒ 起步是真的"慢慢加速"**;
   · 匀速: v 高 ⇒ 摩擦项降到 0.70~0.9A ⇒ 不再自加速, 环路不饱和;
   · 减速: v 降到 vapp(40°/s) ⇒ 摩擦项 ~1.0A, a_轨迹为负 ⇒ 命令自然降到
     0.6~0.7A ⇒ **真的在减速**, 不再需要"硬切"; 到目标前 v→0 时前馈
     按比例缩到 0 ⇒ 末速自然归零。 */
#define POS_TM_FRIC_STATIC_A    (foc->config.tm_fric_static_a)   /* 等效静摩擦(破黏)电流(A) */
/* ★★ 2026-10-25 `A2g`：滑动摩擦前馈 **0.20 → 0.35 A**（单变量实验，见下）
   ----------------------------------------------------------------------
   背景（`A2f` 实测, t3600 @speed800）：巡航 788°/s 完全平滑，但一进减速段就
   出现「转子被齿槽擒住 → 参考继续跑 → 误差攒到 50° → 破黏暴冲 1200°/s」：
     t=113827 Pos=3284.48 tv=+52.1 tr=+1.93 Iqref=2.07   ← 卡住
     t=113929 Pos=3407.10 tv=-19.6 tr=-1.57              ← 冲 122°/102ms
   那一刻 Iqref 的构成是 **ff=0.20 + trim=1.93** —— 也就是说 91% 的力都靠
   trim 现攒，trim 每 0.030A/° ⇒ 必须落后 64° 才够。把 ff 的地板抬高，
   同样的力所需的误差就变小 ⇒ 滞后幅度直接按比例缩小。
   0.35 的由来：ff 高 0.15A ⇒ 同样 2.13A 的输出只需 trim 1.78A ⇒ 滞后从
   64° 降到约 59°，实测 `max|tv|` 预期从 ~50° 降到 ~45°（**约 10%，不是根治**）。

   ⚠ 与 cal17 的关系（重要，别再走回头路）：
     cal17 把 **0.70 → 0.20**，理由是 0.70 太大会把 trim 的刹车侧权限吃光。
     0.35 是折中：巡航时 trim 只需 −0.15A 就能配平（cal17 时是 −0.45A），
     刹车侧仍有 ~2.2A（band 3.00）可用，不会再出现"iq 从不为负"那种病。
     **如果日志里巡航的 `tr` 长期贴在 −0.5A 以上（说明又在吃刹车权限），
     或者 `max|tv|` 反而变大 ⇒ 直接改回 0.20f。**

   回退：把下面这个数改回 0.20f，别的不用动。 */
#define POS_TM_FRIC_SLIDE_A     (foc->config.tm_fric_slide_a)    /* 等效滑动摩擦电流(A)
                                             ★★★ 2026-10-18 (cal17) **0.70→0.20**, 由日志定标:
                                             13:43 版日志里 `Iqref` 的最小值是 **0.09~0.25A**
                                             (依次 0.09/0.11/0.16/0.17/0.19/0.20/0.24/0.25),
                                             **从来没有负过** ⇒ 说明 0.70A 的前馈被 trim 的
                                             −0.45A 抵消掉了, 环路**根本没有刹车能力**:
                                             净力矩最低只能到 ≈0 ⇒ 转子只能靠摩擦自己减速。
                                             后果链(实测 `8`=0.4→360/1.5s):
                                               起步破黏滞后 → trim +0.66A ⇒ iq=1.37A
                                               → 冲到 **704°/s**(规划 407, 1.7 倍)
                                               → tv 变负, trim 拉到 −0.47 ⇒ iq=0.19A
                                               → **净力≈0 ⇒ 只能滑行**
                                               → 滑到齿槽 314.48° 时被擒住 **卡 145ms**
                                               → 参考追上来再推 1.06A ⇒ 又跳一下
                                               = 用户说的"停顿感"(周期 ~250ms)。
                                             给 0.20A(实测维持 407°/s 的真实值)之后:
                                             巡航 `trim≈0`, trim 的 ±2.0A **两侧都可用**
                                             ⇒ iq 最小可到 **−0.9A** ⇒ 净 −1.1A
                                             = 11000°/s², 从 704 拉回 407 只要 26ms。
                                             ⚠ 不要再用 0.70: 那是"名义值", 实际全被
                                              trim 吃掉, 等于把刹车权限锁死。 */
#define POS_TM_FRIC_V0_DEG_S    25.0f    /* Stribeck 过渡速度尺度(机械°/s) */
#define POS_TM_FF_VMIN          1.0f     /* |轨迹速度| 低于它 ⇒ 前馈按比例缩到 0 */
#define POS_TM_FF_SIGN_DEG_S    3.0f     /* 前馈符号的软过渡尺度(机械°/s) */
/* 1A ≈ 多少 机械°/s² 的倒数(加速度前馈增益); 与 POS_TM_K_DEG_S2_PER_A 同源 */
#define POS_TM_A_PER_DEG_S2     (1.0f / (foc->config.tm_k_deg_s2_per_a))
/* ★★ 2026-10-11ao: 位置微调增益 0.05→0.03, **限幅 0.8→2.0A**。
   限幅原来卡在 0.8A(< 破黏 1.15A)是为了"读数毛刺推不动转子", 但它同时
   也把**刹车权限**一起卡死了(见上注 ② )。注意风险其实由**增益**决定而不是
   限幅: 一个扇区(15.47°)的读数毛刺仍然只产生 0.03×15.47 = 0.46A 的变化;
   要打到 2.0A 需要 66° 的真实误差 —— 那本来就是该刹车的时候。 */
#define POS_TM_P_TRIM_A_PER_DEG 0.030f    /* 位置微调增益(A/机械°) */
#define POS_TM_P_TRIM_MAX_A     2.00f     /* 位置微调限幅(A) —— 必须大于摩擦前馈才能刹车 */
/* ★★ 2026-10-11ao 阻尼(位置环原来"零阻尼"):
   位置误差环是 `a = 10000·Kp·verr` ⇒ ω_n = √(10000×0.03) = 17rad/s
   = **2.8Hz 的无阻尼振荡器** —— 任何扰动(齿槽、摩擦突变、读数台阶)都会
   激起永不衰减的振荡, 这就是"一直在抖"的另一半原因。位置环必须加阻尼,
   但实测本机 50~400°/s 区间的**测速全是毛刺**(±1000eRPM), 直接拿它做
   阻尼只会变成继电器。所以用一个**模型速度观测器**:
     被控对象基本就是"1A → 10000°/s²"的积分器, 所以"净指令电流积分"
     本身就是平滑、无毛刺的速度估计(带宽由我们定), 再用**慢速位置校正**
     消掉摩擦估计误差的长期漂移。
   阻尼增益取 0.002 A/(°/s) ⇒ 环路增益 20rad/s(3.2Hz), 配 30rad/s 的观测器
   带宽 ⇒ 相位滞后约 33°, 阻尼有效而不会自激。 */
#define POS_TM_DAMP_A_PER_DEG_S 0.0020f   /* 阻尼增益(A/(°/s)) */
/* ★ 2026-12-06 逼近段的两个收紧量(见 FOC_DoPositionLoop 里"别把转子推过齿槽") */
#define POS_TM_FF_LAG_DEG       (foc->config.tm_ff_lag_deg)   /* 落后参考超过它才算"需要推"; 追平后前馈线性归零 */
/* ★ 2026-12-28 逼近段(creep)静摩擦前馈值 —— per-motor(见 motor_config.h 的 CFG_Mx_TM_APP_FF_A):
     M1 1.05A(破黏 1.15~1.45, 逼近段限流 1.30); M2 0.85A(= FRIC_STATIC)。
     只作用在 hw==0 的 creep 段: fric = min(Stribeck(vmag_fric), 本值)。 */
#define POS_TM_APP_FF_A         (foc->config.tm_app_ff_a)
/* ★★ 2026-12-27y 方案 B 开关 —— 逼近段(creep)的摩擦前馈直接给**静摩擦**:
     1 = 逼近段(t > ta+tc+td)时把 Stribeck 的 vmag_fric 置 0 ⇒ fric = FRIC_STATIC
     0 = 原行为(按 Stribeck(v_plan) 衰减)
   动的理由(实测 2026-12-27t 日志): creep 段规划速度 v_app=28°/s 时
       fric = SLIDE + (STATIC-SLIDE)·exp(-28/25) = 0.71A(M1) / 0.41A(M2)
     都低于各自的破黏电流(1.15~1.45A / 0.7~0.8A) ⇒ 前馈自己推不动, 只能等
     trim(0.03A/°)把 verr 攒到 ~10° 才凑够 → 走一格(3°/15.47°)又停 = "停-走"蠕动
     (M2 234° 花 14.5s, M1 最后 25° 花 2.8s)。
   现在前馈一上来就是破黏电流 ⇒ 期望: 逼近段连续微动, 不再停-走, 读数残差也跟着收小。
   ⚠ 副作用/回退: 这一条对两台电机都生效(M1 的到位手感会变, 需要两台都复测)。
     手感变差就把本宏改回 0 重编(或 git revert), 其它改动不受影响。
   ⚠ 驱动侧仍受 ⑥ 逼近段限流(s_appr_iq_max, 默认 1.30A)和 ⑦ 过目标刹车约束。 */
#define POS_TM_APPROACH_STATIC_FF   1
/* 逼近段阻尼放大倍数(给刹车权限)。
   ★★ 2026-12-06: 2.5 → 3.0(见下面"为什么不是 4.0")。
   实测(fw 2026-12-06g): 进逼近段时转子还有 53~145eRPM(35~97°/s), 而 2.5× 只给
   damp ≈ 0.002×2.5×(0−97) = −0.42A ⇒ 滑过目标 0.22~0.34° 才被拉回来, 末了还要
   出 +0.49~0.55A 把它拉回去 —— 用户听到的"到位时抖一下"就是这一下。
   3.0× ⇒ −0.58A(+38%), 过冲和回拉都按比例变小, 仍在阻尼限幅 0.96A 以内。
   ⚠ 为什么不做 4.0(按回路相位裕度估算, 对象 1A→10000°/s², 观测器 wo=30rad/s 双极点):
       倍数   K[A/(°/s)]  穿越频率        相位裕度
       1.0×   0.0020      15.7rad/s 2.5Hz   35°
       2.5×   0.0050      27.3rad/s 4.3Hz    5°
       3.0×   0.0060      30.0rad/s 4.8Hz   ~0°
       4.0×   0.0080      34.5rad/s 5.5Hz   -8°
     ⇒ 4.0 已经把穿越频率推到观测器带宽上, 阻尼项会从"比例阻尼"退化成
       4~6Hz 的振荡(那正是"抖动"本身), 得不偿失。
     想要更大的刹车权限, 正确的下一步是抬 POS_TM_OBS_WO_RAD_S(30 → 45),
     用观测器相位裕度去换, 而不是单纯乘增益。
    ★ 2026-12-06i: 改成**运行时可用按键调**(' < ' / ' > '), 见 FOC_App_SetApproachDampMult。 */
#define POS_TM_DAMP_TAIL_DEF_MULT   3.0f
#define POS_TM_K_DEG_S2_PER_A   (foc->config.tm_k_deg_s2_per_a)   /* 实测 1A ≈ 多少 机械°/s² */
#define POS_TM_OBS_WO_RAD_S     30.0f     /* 速度观测器带宽(rad/s) ⇒ 滞后 ~33ms */
#define POS_TM_OBS_VMAX_DEG_S   2000.0f   /* 观测速度限幅 */
/* ★★★ cal28: 观测器模型输入的限幅(A)
   ------------------------------------------------------------------
   α-β 观测器的稳态偏置是可以精确算出来的:  vobs = v_true + (2K/wo)·u
   代入 K=10000, wo=30 ⇒ **每 1A 模型输入就把观测速度抬高 667°/s**。
   u = iq − iq_f = a_ff + trim + damp，而 **trim 在齿槽处能顶到 1.9A**
   ⇒ 偏置可达 1267°/s！

   实测(cal27 t=10869, `8` 加速段中段):
     真速 304°/s、规划 784°/s，但 vob=1019 ⇒ 偏置 ~715°/s
     ⇒ damp = 0.002×(784-1019) = **-0.47A 在刹车**
     而此刻正确的动作是 **+0.96A 往前推**（转子已经掉速了）
     ⇒ 阻尼在帮着齿槽拖住转子 ⇒ verr 涨到 63.5° ⇒ trim 顶到 1.9A
     ⇒ 一旦破黏就以 1190°/s 冲出去(**规划的 1.5 倍**)。

   限幅到 ±0.35A 后:
     · 齿槽处偏置最多 667×0.35 = **233°/s** ⇒ vobs≈537, damp=**+0.49A**(变成往前推) ✔
     · 正常巡航 iq_net ≈ trim+damp ≈ 0.2~0.5A，限幅基本不吃
       ⇒ 保留原来的"用指令电流积分平滑测速"的好处，不会引入霍尔台阶纹波。 */
#define POS_TM_OBS_IQNET_MAX_A  0.35f
/* ★★ 2026-10-11ap 两个限幅 —— 修实测(`8`=360°/1s, 10-11ao 日志)"运行中间一段
   比较大的振动":
   ① **轨迹期间一律跳过"实测速度驱动"的旁路**(超速保险/脱困刹车/破黏脉冲/
      分档限流, 见 FOC_DoPositionLoop 里 2026-10-11ap 的整块跳过):
      实测中段 `Iqref` 在 **±2.50A 之间打摆**、读数在 299↔314↔320 之间来回
      —— 就是"超速保险"(`s_pos_flying && |vsp|>250eRPM ⇒ 满刹车`) 在按
      **假速度**砸电流(当时转子其实还在规划后面 tv=+36°)。轨迹律自己有
      完整限幅, 不需要它们。
   ② **驱动侧限流 1.9A**: 起步时转子被静摩擦搵住不动, 而参考点一直在前进
      ⇒ 位置微调+阻尼不断累积 ⇒ 电流顶到 2.5A 才搵开静摩擦 ⇒ 净力矩
      (2.5−1.45)=1.05A = 10500°/s² ⇒ 实测起步 30ms 就飞到 **~2000°/s**。
      限到 1.9A(比实测最深的破黏 1.6A 还高 0.3A) ⇒ 搵开瞬间净力矩
      ≤0.45A ⇒ 起步平缓得多。刹车侧不受此限(仍到 2.5A)。 */
#define POS_TM_IQ_DRIVE_MAX_A   1.70f     /* 轨迹期间驱动方向电流上限(A)
                                             ★ cal19: 1.90→1.70。实测破黏时电流
                                             顶到 1.90A, 净力矩 (1.90-1.45)=0.45A
                                             一个扇区就能积到 ~373°/s, 实测直接冲到
                                             565~939°/s。1.70A 把"踢出扇区"的净
                                             力矩压到 0.25A ⇒ 起步冲量小三成。 */
#define POS_TM_DAMP_MAX_A       0.80f     /* 阻尼项限幅(A)
                                             ★ cal18: 0.50→0.80。0.50A 只相当于
                                             250°/s 的速度误差; 实测跟踪误差常年
                                             300~660°/s ⇒ 阻尼**一直在饱和**, 等于
                                             没有阻尼。0.80A ≈ 400°/s 的误差余量,
                                             仍然远小于 trim 的 2.0A, 不会盖掉刹车。 */
/* 轨迹状态量(2026-10-11am 模型前馈 / 2026-10-11ao 速度观测器):
   s_tm_iq=本拍电流; s_tm_vprev=上一拍轨迹速度(算加速度项);
   s_tm_vobs/s_tm_posobs=速度观测器状态(只用于阻尼) */








/* ★ 2026-10-24: 单次轨迹的客观指标(峰值跟踪误差 / 峰值指令电流)。
   用途: 比较“力矩档”是否真的改善了深齿槽滞后 —— 不需要翻长日志,
   每跑完一段轨迹就打一行 [TM] done。 */



/* 轨迹结束事件 —— ★ 不能直接在 ISR 里打日志: 实测会让那一拍的 LAW 从
   12.9us 涨到 16.8us(vsnprintf + RTT)。所以只置标志, 由主循环打印。 */





/* ★★ 2026-10-11al 60→150: 收尾段靠轨迹修正项把最后几度拉进来(见 POS_TM_DONE_DEG),
   60°/s 对 20° 的滞后要 0.35s 而且已经偏慢; 150°/s 仍低于齿槽擒住极限 195°/s。 */
#define POS_TM_TRIM_MAX_DEG_S   150.0f   /* 跟踪修正项限幅(机械°/s) */
/* ★★ 2026-10-11al 轨迹期间专用的参数(实测 10-11ak 日志按 `8` 仍有拉扯):
   现象: 270°/1s 的轨迹跑完时转子还在 338°(=目标前 21°)且仍以 ~400°/s 在走,
   时间一到轨迹被硬切 + “松手静默”撤力 ⇒ 转子滑到下一齿槽再被拉回来。
   原因两件:
     ① **跟踪增益太小**: 普通档 Kv=0.008A/eRPM。而摩擦前馈 1.25A 已超过滑动
        摩擦(实测起动 1.18A ⇒ 滑动区更小), 多出来的力矩靠 Kv 去平衡 ⇒
        稳态速度误差 =(1.25−fric)/Kv ≈ 30~90eRPM(45~135°/s)! 轨迹于是在
        起步时“伸一下”(实测 45° 的 1s 轨迹在 106ms 内走了 28.9°),
        又在巡航段跟不上, 累计滞后 21°。
     ② **电流权限不够**: 普通档驱动上限 POS_IQ_RUN_A=1.5A < 这个轨迹需要的
        ~1.75A ⇒ 加速段被饱和吃掉。
   对策: 轨迹活跃期间 Kv 提到 0.030(稳态误差降到 1/4)、限幅放到 DAMP_MAX(2.5A);
   并且把轨迹**延伸出“收尾段”**: t≥Tm 后不立即交回, 而是保持参考点在目标上
   (轨迹速度项=0), 只用位置修正项(≤150°/s)把残差慢慢收进去, 直到
   |err|<POS_TM_DONE_DEG 或超过 POS_TM_TAIL_TICKS 安全帽。
   这样“末速归零”才真正实现, 齿槽能直接捣住。 */
#define POS_TM_KV_A_PER_ERPM    0.030f   /* 轨迹期间速度环增益(A/eRPM) */

/* ★★★ 2026-10-25 对比测试 B1: 位置微调(trim)的**斜率限制** ----------------
 * 背景(实测): 过齿槽谷底时转子顶住不动 ⇒ verr 涨到 ~39° ⇒
 *   trim = 0.037A/° × 39° ≈ 1.44A 在 ~200ms 内"攒"出来;
 *   一旦脱困, 这 1.44A 不会立即消失 ⇒ 102ms 冲出 108°(规划只有 751°/s) ⇒ 超速41%。
 * 处理: **只限增、不限减**。掉队时电流慢慢爬(不攒弹簧), 一旦追上/超速,
 *       trim 可以立刻回落(刹车不被拖慢)。
 * ⚠⚠ 2026-10-25 **实测对比结论: B1 比 A **差得多**, 已置 0 关闭。**
 *   ---- 失效机理(由 `t7200 -> 70` 的日志定量) ----
 *   那个 slew 限的是 `trim > s_tm_trim_out + dmax`, 也就是**只限方向、
 *   不管符号**。但 trim 从"驱动"翻到"刹车"恰恰是**负→正的大幅上升**:
 *     实测 t=65899 转子卡在 179.83°不动, verr=-32.7° ⇒ trim=-0.98A(往负推);
 *     一脱困就冲到 1240°/s, verr 翻到 +213° ⇒ trim 需要立刻到 +2.0A 刹车;
 *     但 4A/s 的限速下要走 2.98A ⇒ **需要 725ms**;
 *     这 725ms 里几乎没有刹车力矩 ⇒ 转子从 179.83° 一路冲到 **-228.73°**
 *     (过冲 300°), 然后再被拉回来。用户看到的"停顿 + 回转"就是它。
 *   教训: "只限增"不等于"不限刹车" —— 必须按**净力矩的绝对值**或
 *         **符号翻转时无条件免限**。如果以后要重做, 两件事必做:
 *         ① 符号翻转(trim·s_tm_trim_out < 0)时直接接位、免限速;
 *         ② 或直接限 `iq_f + trim + damp` 的净输出, 而不是单限 trim。
 * -------------------------------------------------------------------------- */
#define POS_TRIM_SLEW_EN        0
#define POS_TRIM_SLEW_UP_A_S    4.0f
#if POS_TRIM_SLEW_EN

#endif

/* ★★★ 2026-10-25 跑飞保护的门槛改成**自适应** -----------------------------
 * 原来是硬编码 `|err| > 720°`(2 圈) ⇒ 实测 `t7200`(dist=6480°) **一发出就立刻
 * FAULT 0x0010**, 大角度根本走不了; 而 `t720` 正好压在门槛上, 有时能走有时不能。
 * 现在: 换目标那一拍把"当时的指令距离"记为基线, 允许超基线 POS_RUNAWAY_MARGIN_DEG
 *       (另外给 POS_RUNAWAY_MIN_DEG 的下限, 保证小角度移动仍然有足够余量)。
 * 真跑飞(历史上 Pos 跑到过 -39616°)仍然能被抓住; 另有独立的
 * `|vsp|>1500eRPM 持续 200ms` 飞车保护作为第一道防线(未动)。
 * -------------------------------------------------------------------------- */
#define POS_RUNAWAY_MARGIN_DEG  3600.0f  /* 10 圈余量(2026-10-25: 2160→3600) */
#define POS_RUNAWAY_MIN_DEG     720.0f   /* 绝对下限(2 圈) */
/* ★ 2026-12-27: "飞车"那道门原来是写死的 1500eRPM —— 那是**电转速**, 换算成机械
   速度是 1500×6/pp: pp=4 → 2250°/s(远高于 800°/s 速度带, 只有真飞车才中);
   pp=20 → 只有 450°/s, 比定时轨迹的 v_cruise(788~1115°/s)还低 ⇒ 正常动作就
   被误判: 实测 fw 2026-12-27s 的 t360 走一半 `[POS] RUNAWAY: |vsp|=3074eRPM
   -> FAULT 0x0011`(那时机械速度只有 922°/s)。
   现在按机械上限折算: pp=4 → 仍是 1500eRPM(逐位不变), pp=20 → 7500eRPM。 */
#define POS_RUNAWAY_V_MECH_DEG_S  2250.0f
#define POS_RUNAWAY_V_ERPM(pp)    (POS_RUNAWAY_V_MECH_DEG_S * (float)(pp) / 6.0f)

/* 每台电机的内部状态恢复默认值(只由 FOC_Control_Init 调一次)。
   共享的力矩档/速度档不在这里, 见 FOC_App_Init。 */
static void FOC_Priv_Reset(uint8_t mi)
{
    if (mi >= CFG_MOTOR_NUM) { return; }
    memset(&s_priv[mi], 0, sizeof(s_priv[mi]));
    s_priv[mi].pwm_idle_en   = 1U;                  /* 到位静音默认开启(按 'A' 关) */
    s_priv[mi].pos_err_allow = POS_RUNAWAY_MIN_DEG; /* 跑飞保护的最小允许误差 */
    s_priv[mi].pos_tgt_seen  = 1.0e9f;
    s_priv[mi].tm_sgn        = 1;
}





#define POS_TM_DONE_DEG         0.5f     /* |err| 小于它 ⇒ 轨迹交由普通逻辑收尾
                                          ★ 2026-12-06: 3.0 → 0.5(用户要求"最终位置更准")。
                                          注意它的实际作用只是"何时停掉定时轨迹", 与
                                          最终精度不是一一对应: 到位残差主要来自
                                          **霍尔估计器在静止时的分辨力**(一个扇区
                                          15.47°, 无边沿时位置估计冻住, 低于它的
                                          误差环看不见也关不掉) + 齿槽摩擦死区。
                                          实测 20kHz 基线: 45° 目标的残差是 0.52°,
                                          180°/0° 是 0.00°, 360° 是 1.94° —— 也就是说
                                          收到 0.5° 后, 原先落在 0.5~3° 的那几次会
                                          一直等到 Tm+0.6s 超时才结束(多耗 0.6s),
                                          读数不会更准。若嫌慢改回 3.0f 即可。 */
#define POS_TM_TAIL_TICKS       (1500U * FOC_TICKS_PER_MS)  /* 收尾段最长再扰 1.5s */
/* ★ cal19 新增两个量 */
#define POS_TM_START_DEG        12.0f    /* 起步破黏窗口: 离起点不足它就给静摩擦 */
/* ★★★ 2026-10-25 收尾段"强制静摩擦前馈"的误差门限 ---------------------------
 * 背景(实测 `t70`, band 2.50):
 *   t=64830 Pos=73.34 tv=-3.3 Iqref=-1.78 ff=-1.45   ← 卡在齿槽不动, 恒推 1.84A
 *   t=65133 Pos=55.65 tv=+14.3 Iqref=+1.84          ← 一下滑掉整一个扇区(17.7°)
 *   t=65234 Pos=59.53 …
 *   在 73.34↔55.65 之间来回 = 用户听到的"到 T70 振动很厉害"。
 * 原因: cal22 的 `hw==2 收尾掉队` 对 |verr| 只要 >1° 就**强制**塞 1.45A 静摩擦。
 *   而 3.3° 根本不到一个齿槽(15.47°), 1.45A 远超该齿槽的保持力矩 ⇒ 一推就滑
 *   一整个扇区, 再被推回来 ⇒ 粘滞-滑移极限环。
 * 现在: 只有 |verr| > 8°(真掉队, 才需要全力敲齿槽) 才给静摩擦前馈; 小于它
 *   就让 trim(0.030A/°) 自己去处理 —— 3.3° 时只有 0.1A, 敲不动齿槽,
 *   转子就安静地停在原地, 随后 |v| 降下来由"到位扇力"接手。
 * -------------------------------------------------------------------------- */
#define POS_TM_TAIL_FF_DEG      8.0f
/* ★★★ 2026-12-06 收尾踢的**幅值上限**(A) —— 只限"往前推", 不限"刹车" -------------
 * 实测(fw 2026-12-06g, 目标 135°):
 *     t=29514  Pos=149.16 err=-14.16 Iqref=+0.35 tm=8   ← 落后 14.2°
 *     t=29648  Pos=149.53 err=-14.53 vsp=-0  tm=8       ← 卡在齿谷里不动
 *              [TM] done: max|tv|=42.8 drive=3.00A
 *              idle-off @Pos=131860                      ← 一步跳过 17.67°
 *     t=30148  Pos=131.86 err=+3.14                     ← 冲过目标 3.14°
 * 原因: hw==2 时 iq_f = 1.45A, 而 trim(0.030A/°×14.5° = −0.44A) 同号叠加,
 *   总电流到 **1.89A**(驱动侧限流还被掉队量放开到 band 3.00A) ⇒ 远超该齿槽
 *   保持力矩 ⇒ 一推就滑过整个齿距(15.47°), 再往前多跑 2.2°。
 *   (同一现象在 POS_TM_TAIL_FF_DEG 上面的历史注释里已有记录, 那次是靠抬门限
 *    避开; 门限治不了"真掉队超过一个齿"的情况 —— 本例 14.5° > 任何合理门限。)
 * 做法: 收尾踢把**驱动方向的总电流**单独限到 1.30A:
 *   · 1.30A > 实测破静摩擦 1.15A ⇒ 仍然踢得动(这是它唯一的职责);
 *   · 又只比门槛高 13% ⇒ 冲量刚好够"掰开一格", 不会带着速度多跑 2° 。
 * ⚠ 不要降到 1.15A 以下 —— 那就永远踢不动, 残差会一直挂在一个齿距的量级上,
 *   最后靠 POS_SOFT_* 爬行(1.30~2.00A)去补, 反而更慢更响。
 * 刹车方向(电流与运动反向)完全不受这条限制, 仍可到 POS_DAMP_MAX_A。
 * ★ 2026-12-06i: 改成**运行时可用按键调**(' ; ' / ' : '), 见 FOC_App_SetTailIqMax。
 * -------------------------------------------------------------------------- */
#define POS_TM_TAIL_IQ_MAX_DEF_A    1.30f
/* ★★★ 2026-12-06i 逼近段"只破一格"限流 -----------------------------------------
 * 背景(fw 2026-12-06h, 目标 90°):
 *     t=32185  Pos=73.46 err=+16.54 Iqref=0.52 ff=0.35 tr=0.17 tm=5
 *     t=32297  Pos=73.33 err=+16.67 Iqref=1.60 ff=0.91 tr=0.73 tm=9   ← vsp=-138
 *              [TM] done: max|Iqref|=1.88A drive=2.25A
 *              idle-off @Pos=97.28                     ← 一步滑过 23.95°(1.55 个齿)
 * 关键证据: 那一刻 Iqref = 1.60A **高于** POS_TM_TAIL_IQ_MAX_DEF_A(1.30A)
 *   ⇒ 收尾踢根本没参与(hw≠2), 是**逼近段**的 ff+trim+damp 自己给的力。
 *   驱动侧限流因为"掉队 16.7° > POS_TM_DRIVE_BOOST_DEG(10°)"被放开到 2.25A。
 * 做法: 逼近段(减速结束之后)只要误差还在 ~1.5 个齿距(23°)以内, 就把**驱动
 *   方向**的合成电流压到"刚好破黏"的 1.30A:
 *     · 1.30A > 实测破静摩擦 1.15A ⇒ 仍然推得动;
 *     · 多余的力不给 ⇒ 破黏那一下的冲量只够"掰开一格", 不会带着速度滑 1.5 格;
 *     · 刹车方向(与 s_tm_sgn 反向)完全不受限, 阻尼照样能到 POS_TM_DAMP_MAX_A。
 * ⚠ 只限"往前推", 一旦转子越过参考、需要往回拉, 这一条立刻失效 —— 这是
 *   故意的不对称: 齿槽吃驱动不吃刹车(见 cal18 的注释)。
 * ★ 2026-12-06i: 运行时可用按键调(' < ' / ' > '), 见 FOC_App_SetApproachIqMax。
 * -------------------------------------------------------------------------- */
#define POS_TM_APPROACH_IQ_MAX_DEF_A  1.30f
/* ★ 2026-12-06j: 23° -> 35°(≈2.3 个齿距)。
   实测(fw 2026-12-06i, 180->360): 破黏那一刻 verr=+30°, 已经**在 23° 门限外**,
   ⑥ 根本没参与 ⇒ 带着 595°/s 的速度冲进容差带, 过冲 3.96° 再被拉回。
   抬到 35° 之后同样的工况会被夹在 1.30A。代价: 长行程的爬行段全程 1.30A,
   到位会慢 0.1~0.3s(但 1.30A 仍远高于破黏 1.15A, 不会走不动)。 */
#define POS_TM_APPROACH_GUARD_DEF_DEG  35.0f   /* ≈2.3 个齿距(15.47°) */
/* ★★★ 2026-12-06i 收尾踢"见霍尔边沿即收手 + 反打一脚刹车" ----------------------
 * 背景(fw 2026-12-06h, 目标 135°):
 *     t=40559  Pos=149.21 err=-14.21 vsp=-70 tm=8
 *     t=40693  Pos=149.53 err=-14.53 vsp=-0  tm=8   ← 卡在齿里, 开始踢
 *              [TM] done: max|tv|=42.9 drive=3.00A
 *              idle-off @Pos=132438                  ← 267ms 内走了 17.1°, 冲过 2.56°
 * 为什么压幅值(1.89 → 1.30A)只把 17.67° 改善到 17.10°:
 *   **过冲距离由"冲量"决定, 不只由力决定**。1.30A(13000°/s²)在破黏之后仍会
 *   一直加速, 直到霍尔给出边沿、hw 退回 0 才松手; 松手时转子已经有 400~500°/s
 *   的速度, 而观测速度 vobs 滞后 ~33ms ⇒ 阻尼来不及刹 ⇒ 靠惯性再滑 8~9°。
 * 做法(两步):
 *   ① 收手: 踢出去之后记住当时的边沿 tick; 一旦出现**新的边沿**就立刻结束踢
 *      (原本就是靠 POS_TM_TAIL_STALL_TICKS 的 100ms 门间接做到, 这里显式化);
 *   ② 反打一脚刹车: 收手后的 POS_TM_TAIL_BRAKE_TICKS 内强制反向给
 *      POS_TM_TAIL_BRAKE_A, 把惯性吃掉。
 * ⚠ POS_TM_TAIL_BRAKE_A 必须**小于破静摩擦(1.15A)**: 这样它只能"把在动的
 *   转子刹住", 一旦停住就再也推不动 ⇒ 不会反方向又弹回去一个齿槽。
 * -------------------------------------------------------------------------- */
#define POS_TM_TAIL_BRAKE_A        0.70f  /* 刹车电流(A) —— **必须保持固定, 不要按速度加码** */
/* ★★★ 2026-12-06m 为什么刹车电流必须固定在 0.70A, 绝不能按速度放大 -------------
 * 2026-12-06l 曾把它改成 `0.70 + 0.004A/(deg/s)`, 封顶 2.20A, 想解决"快行程刹不住"
 * (实测 0->360 越过目标后仍滑 5.2°)。结果**引入正反馈失控**:
 *   t=14564 Pos=344.74 err=+15.26 vob=+192  [TM] brake 1069mA err=-16mdeg
 *   t=14665 Pos=310.73 err=+49.27 Iqref=-2.03 vsp=-569   ← 被推向反方向, 退回 34°
 *   t=14813 Pos=389.21 err=-29.21 Iqref=-1.10 vsp=+97    ← 再冲过去 78°
 *   [TM] done: max|tv|=81.1deg max|Iqref|=3.00A           ← 用户听到的"来回摆动"
 * 链条: 越过后刹车把转子刹停 → 转子开始反向 → **|vobs| 变大而方向信息已丢失** ⇒
 *   刹车电流被放大成 2.04A, 而刹车方向恒为 −sgn ⇒ 这 2.04A 变成**把转子往反方向
 *   加速的驱动力** ⇒ 60ms 内冲到 −854deg/s ⇒ 冲出 34° ⇒ 再来一次。
 * 也就是说 2.20A 破坏了本机制唯一的安全前提:
 *   **刹车电流必须 < 破静摩擦(1.15A)**, 这样它只能"把在动的转子刹住",
 *   停住之后就再也推不动 ⇒ **永远不可能反向驱动转子**。
 * 所以:
 *   · 电流固定 0.70A(< 1.15A), 不随速度/误差放大;
 *   · 另外再加一道 `sgn*vobs > 0` 的守卫(见 FOC_PosTrajLaw ⑦): 一旦转子停下或
 *     反向就立刻撤刹车 —— 双保险, 防止以后有人再调大这个值。
 * 代价: 快行程(>700deg/s)越过目标后仍会多滑 3~5°, 那属于齿槽势能, 用"到位即静默
 * 接受"处理, 不能用更大电流硬顶。
 * -------------------------------------------------------------------------- */
#define POS_TM_TAIL_BRAKE_TICKS    (60U * FOC_TICKS_PER_MS)
/* ★★★ 2026-12-06k 刹车触发条件: "**越过目标**且仍在往前冲" ----------------------
 * 历史(为什么不是别的东西):
 *   · 2026-12-06h: 只在"收尾踢踢出去后出现霍尔边沿"时刹车。实测 ->360 那次
 *     滞后 16.67°、滑 24.08°(1.56 齿)、过冲 7.41°, 而电流从 1.60A 压到 1.30A
 *     完全没改善 ⇒ **滑行距离不由电流幅值决定**(滞后 1.08 个齿时转子已越过
 *     下一个齿槽的峰值, 齿槽势能自己在往前拽), 必须在越过目标那一刻刹车。
 *   · 2026-12-06j: 改成"逼近段 verr 变号"就刹 —— **这是个 bug**:
 *     verr = ref − pos 是相对**时间参考**的误差; 爬行段参考还没到目标时转子
 *     追上参考就会让 verr 变号(这是正常跟踪)。结果在离目标还有 16° 的地方
 *     倒着刹车, 实测 135->270 被刹到反向再一口气滑到 293.63(超 23.63°)。
 *   · 2026-12-06k(现在): 用 **err = 目标 − 实际**(不是 verr), 无状态判据:
 *       sgn·err < 0            ⇒ 已越过目标
 *       sgn·vobs > MIN_V       ⇒ 还在沿驱动方向往前冲
 *     两条同时成立就每 60ms 续一次刹车, 直到停下来; 停下后 vobs 掉下来自动
 *     松手, 若齿槽把它拉回目标内(err 变正)也不会再刹。
 * ⚠ 刹车幅值必须**小于破静摩擦(1.15A)**: 这样它只能把在动的转子刹住,
 *   停住之后就再也推不动 ⇒ 不会反方向又弹回一个齿槽。
 * -------------------------------------------------------------------------- */
#define POS_TM_TAIL_BRAKE_MIN_V    60.0f   /* 观测速度低于此值就不打刹车(°/s) */
/* ★ 2026-12-06: 上一版曾试过 8.0 → 6.0(想修"卡在 6.74°"), 实测**不该降**:
   1.45A 静摩擦脉冲在 6~8° 处同样会把转子甩过一整个齿槽(15.47°), 反而更差。
   6~8° 这种"半个齿距"以内的残差, 正确做法是**静默接受**(见 POS_ACCEPT_BAND_DEG
   与 arrive_tol=8°), 而不是拿 1.45A 去推。
   实测(t=44565/45074): err=-14.24° 时收尾前馈本该动作; 那次没动作是
   iq_f*lag 的 bug(已修), 与门限无关。 */
/* ── 2026-10-25 回退记录：A2e 曾把下面的条件从 `t > Tm` 放宽成
   `(|verr| > 8°) && (|v_eff| < POS_TM_STICK_V_DEG_S=60)`，想让 creep 段用
   静摩擦 1.45A 去顶齿槽。**实测失败，已永久放弃**，原因：
   `v_eff` 穿越 60°/s（起步加速的头 0.3s、减速段末尾）和 `verr` 穿越 ±8°
   时，前馈会 **0.20↔1.45A 硬跳变，而且方向改由 verr 的符号决定**
   —— 转子轻微超调就使前馈反号 ⇒ **±1.45A bang-bang**。用户实测：
     “起步和停止都抖得厉害”
   日志（tag A2e, t7200 收尾）：
     t=44621 Pos=44.48  ff=+1.45    ← 正推
     t=45219 Pos=29.16  ff=+1.45
     t=45601 Pos=15.07  ff=+1.45
     t=45815 Pos=34.91  ff=-1.45    ← 反推，位置反而退到 34.9°(比 15.5 还大)
     t=45917 Pos=13.29  ff=+1.45
     t=46425 Pos=15.47  ff=-0.89
   ⇒ 44→29→15→**35**→13→15→0，比 A2d 的单调 59→29→15→14→14→0 **更差**。
   这正是 cal18/cal19 里记录过的“前馈方波 ⇒ 一冲一顿”老病，不能再犯。
   教训：**任何按“阈值”切换前馈强弱的写法都会退化成 bang-bang**，
   要么保持连续函数，要么别动。 */
/* ★★★ 2026-12-06 收尾前馈的"堵转门" —— 专治 ±1.45A bang-bang
 * --------------------------------------------------------------------------
 * 上面 A2e 的教训是"不能放宽条件"。反过来的病还有另一种:
 *   `t > Tm && |verr| > 8°` 在**转子只是抖了一个霍尔扇区**时也会翻转
 *   (verr 的符号跟着估计位置跳 ±15.47°) ⇒ 1.45A 正推 → 冲过一个齿槽 →
 *   verr 反号 → 1.45A 反推 → 冲回来 … 这就是"到位振动"。
 * 修法: 只在**转子真的不动**(距上次霍尔边沿 > 100ms)时才允许打这颗静摩擦
 *   脉冲。一旦打出去、转子动了, 必然产生霍尔边沿 ⇒ 门自动关上 100ms ⇒
 *   方向不可能在 100ms 内翻两次 ⇒ 不再有 ±1.45A 方波。
 *   注意这是**收紧**条件(只会让前馈变少/变断续), 与 A2e 的放宽方向相反,
 *   不会重现 A2e 的失控; |verr| > 8° 的内层门限也保持不变。
 * -------------------------------------------------------------------------- */
#define POS_TM_TAIL_STALL_TICKS (100U * FOC_TICKS_PER_MS)
/* ★ 2026-12-06 轨迹"认输"门: 规划时间已过 + 转子停稳超过它 + 残差在一个齿距内
   ⇒ 结束轨迹(见 FOC_DoPositionLoop 里的 giveup)。250ms = 收尾前馈打完一颗
   脉冲的观察窗口: 推动了会有边沿(计时重来), 推不动就该收工。 */
#define POS_TM_GIVEUP_TICKS     (250U * FOC_TICKS_PER_MS)
#define POS_TM_END_QUIET_TICKS  (120U * FOC_TICKS_PER_MS) /* ★ cal30: 60→120ms 无霍尔边沿才结束
                                             等效“已慢于 **~129°/s**”—— 这是关键:
                                             60ms 只等效 <258°/s, 而实测到位余速
                                             257°/s 恰好卡在它旁边(cal29 t=25863),
                                             于是“quiet”恒为真、根本没起到“确认停住”
                                             的作用 ⇒ 带 257°/s 冲进齿槽 ⇒ 回退 17.3°。
                                             120ms 的边沿间隔 ⇔ 15.47/0.12 = 129°/s,
                                             稳稳低于齿槽擒住极限 195°/s。 */
/* ★ 2026-10-11ab 齿槽能“擒住”的速度上限(实测 ~130eRPM): 位置环拿它当
   "需不需要刹"的门槛 —— 低于它转子会被齿槽自己接住, 高于它一定冲过目标。 */
#define POS_CAPTURE_ERPM      150.0f
/* 位置积分(现在只是静态误差微调, 摩擦已由前馈承担) */
#define POS_INTEG_MAX_A      0.8f
/* 总限幅与阻尼限幅必须同时抬到 2.5A(2026-10-09f): 实测冲过目标的机理是
   —— 转子被 1.5A 拉出齿槽后开始移动, 而此时 **误差还是正的**(还没过目标),
   所以 P 项在不断“向前推”(如 0.04×29.5=1.18A), 而阻尼只能反向拉到
   修改前的 1.4A ⇒ 两者几乎相消(日志: 1.53A → 冲出去 52°), 转子几乎靠惯性
   滑过目标; 只有过了目标 P 才翻号、刹车才真正生效 ⇒ 必然冲一个大扇区。
   把两者都抬到 2.5A 后, 高速时阻尼 = kd(0.012)×v 可达 2.5A > P, 净输出
   变成刹车, 过目标前就能减速。
   安全: 2.5A 与破黏脉冲/align(2A) 同量级, 远低于过流 6A; 电流环 vlim=0.45
   占空比 ⇒ 10.8V/0.52Ω 能出 20A, 完全推得动(实测破黏时的 2.5A 已证实)。 */
#define POS_IQ_CAP_A         2.5f    /* 总电流上限(ALIGN 用 2A 都没事) */
#define POS_DAMP_TAU_S       0.012f  /* 阻尼用速度低通时间常数(原 0.1s 太慢) */
#define POS_DAMP_MAX_A       2.5f    /* 阻尼项限幅(曾 0.7/1.4, 见上面注释) */
#define POS_INTEG_GATE_ERPM  40.0f   /* |v| 超过它就算"在动", 积分冻结 */
#define POS_INTEG_STALL_TICKS (150U * FOC_TICKS_PER_MS)   /* 另有此条: 150ms 无霍尔边沿才算堵转 */
/* ⚠ 2026-10-11b 再加一条: "想动"持续 POS_INTEG_ARM_TICKS 之后积分才被允许增长。
   光靠"150ms 无边沿"不够 —— 换目标的一瞬间转子本来就静止(停在旧目标上),
   天然满足"150ms 无边沿" ⇒ 积分会从第 150ms 就开始按 0.10×90°=9A/s 往上顶
   ⇒ 又变成"靠积分冲出去"(10-11a 的病)。加了这条之后: 起步阶段规划器虽然
   立刻要求运动(v_tgt≠0), 但积分要等 300ms 才"开闸", 那之前转子早该动起来
   (有霍尔边沿 ⇒ 堵转条件不成立 ⇒ 积分冻结); 只有真的卡在齿槽里不动,
   "想动 300ms + 150ms 无边沿" 才同时成立 ⇒ 积分只做"破齿槽助手"。 */
#define POS_INTEG_ARM_TICKS   (300U * FOC_TICKS_PER_MS)   /* "想动"多久才允许积分增长 */

/* ---- 堵转破黏脉冲 (2026-10-09) ----
   实测日志: Tgt=90 时转子冲过头到 105.47° 后卡死, 800ms 没有霍尔边沿, 而
   Iqref 只有 -1.32A(= P 0.040x(-15.5)=-0.62A + 积分 -0.70A) —— 该转子位置的
   静摩擦阈值落在 1.3~1.6A 之间, 环路自己给不出更大的力(1.8A 的 cap 根本没用上),
   于是"永远差 15°"; 而再按 0(-1.60A)就动了。
   这里只加一个"确实不动 + 误差仍大"才触发的短脉冲: 把电流上限临时抬到
   2.5A 打 200ms 破黏, 打完立刻回到正常律。**不抬高环路增益**(2026-09-30 那次
   增益太高导致 ±5Hz 硬限位来回撞), 所以正常运动/到位时行为完全不变。
   触发: |err|>容差 且 距上次霍尔边沿 > 400ms(真不动) 且 距上次脉冲 > 800ms。
   安全: 2.5A 与 align(2A) 同量级, 远低于过流 6A / 手动硬保护 6A。 */
#define POS_KICK_A              2.0f
/* ★★ 2026-10-11l 100ms→250ms: 实测(10-11k 日志)100ms×2.8A 的脉冲**完全无效** ——
   泵不出一丝霍尔边沿, 而 10-11j 里 1.6A **持续项** 400ms 却把转子撥开了。
   说明本机构的齿槽"井"很深, 需要的是**冲量(A·s)**而不是峰值:
     1.9A×0.2s ≈ 0.38A·s 能出来, 2.8A×0.1s = 0.28A·s 出不来。
   250ms×2.5A = 0.63A·s ⇒ 有安全余量; 速度一过 POS_KICK_EXIT_ERPM 或
   一见到霍尔边沿就提前松手(下面逻辑里都有), 所以不会失控。 */
#define POS_KICK_TICKS          (250U * FOC_TICKS_PER_MS)
/* ★ 2026-10-11l 认输阀值: 连续多少次脉冲"打完仍无霍尔边沿"就判定机构推不动。
   实测(10-11k 日志) #6...#14 连续 9 次脉冲、每次都实际给出 2.5~2.8A、
   转子一点不动 ⇒ 不是控制问题(要么机构卡死/负载过大, 要么力矩根本
   没加到转子上)。此时再打只会发热+刷屏, 所以停下来并明确报出。 */
#define POS_KICK_MAX_FAIL       4U
/* ★★ 2026-10-11k: 为什么脉冲变强变长 + 为什么要"预置电流环积分"
   实测(10-11j 日志): 2.2A/60ms 的脉冲几乎没出力 —— 电流环很慢
   (kp=0.010/ki=0.300 duty/(A·s), 1A 误差下积分只涨 0.3duty/s, 而 1.6A 静稳只要
   0.045duty) ⇒ 要 ~250ms 才把电流建立起来, 60ms 里实际电流只到 0.2A 量级, 
   而位置积分却要 400ms 才顶到 1.6A ⇒ 两头都不是"干脆的一下"。
   现在: ① 脉冲启动时**预置 q 轴积分**(= I×R/vbus, 见 POS_FF_DUTY_PER_A) ⇒ 电流
   1ms 内到位(电流环时间常数 L/R≈0.6ms), 脉冲才真的有力;
   ② 时长 100ms, 速度一超 POS_KICK_EXIT_ERPM 立刻收手;
   ③ 脉冲一开始就把位置积分清零; 脉冲结束后进入休息(受 POS_KICK_COOLDOWN_TICKS
   封住) —— **休息期间不再有任何持续推力**。这一点是用户反馈"到位后小幅振动"
   的关键: 原来靠"位置积分顶到 1.6A 一直顶着", 转子被顶在齿槽壁上,
   电流纹波+角度误差就变成持续可感的振动, 顶久了还会蹦出去(9.5A 过流跳闸)。 */
#define POS_FF_DUTY_PER_A       0.028f  /* 堵转时每 1A 需要的占空比(实测 1.6A→vq≈0.045) */
/* ★★ 2026-10-11v "让电流真的跟上指令" —— 本轮的关键修复
   ------------------------------------------------------------
   实测(10-11u 日志, Tgt=180): 转子在 195.47° 被 1.45A 顶了一个多秒后脉开,
   环路马上按 err 反打到 +2.50A 刹车, **但电流在实际的几十毫秒里根本没建立起来**:
     t=63293 Pos=141.07 err=38.93 Iqref=+2.50 而实测 Iq=-0.09
     t=63328 Pos=134.48 err=45.52 Iqref=+2.50 而实测 Iq=-0.32
     t=63468 Pos=193.01 err=-13.01 Iqref=-2.50 而实测 Iq=+0.15  ← 连符号都反了
   ⇒ 刹车形同虚设 ⇒ 转子从 195 一路冲到 **134(-61°)**, 环路又满推把它推回 195
   ⇒ **几个来回的大摆**(用户: "到达目标值后, 又有一几个来回摆动的动作")。
   根因不是控制律, 而是**电流环的阶跃响应太慢**: 代码里自己写着
   `kp=0.010/ki=0.300 ⇒ 1A 误差下积分只涨 0.3duty/s ⇒ 要 ~250ms 才把电流建立起来`。
   位置环的暂态只有 30~60ms —— 250ms 等于"根本无力"。
   对策(**不改电流环本身的稳定性**): 指令电流发生大阶跃时, 直接把 q 轴积分
   预置到**稳态占空比**(= iq × POS_FF_DUTY_PER_A), 电流环下几个周期(L/R≈0.6ms)
   内就到位。这与 10-11k 给破黏脉冲做的预置是同一手法, 现在推广到每一次阶跃。 */
#define POS_IQ_STEP_PRELOAD_A   0.4f    /* 指令电流跳变超过它 ⇒ 预置积分 */
/* ★ 2026-10-11k 误差符号抖动抑制:
   位置读数在扇区内的分辨率极限就是**半个霍尔扇区**(15.47°/2≈7.7°机械) —— 
   目标附近 err 会在 ±8° 里反复翻号(模型进角/边沿重置的噪声), 环路于是
   "推一下→读数翻号→反推一下" = 用户看到的小幅振动。所以近目标且符号
   刚翻过时, 一律不给任何电流, 等符号稳定下来再说。 */
#define POS_HOLD_BAND_DEG       10.0f
#define POS_ERR_HYST_TICKS      (150U * FOC_TICKS_PER_MS)
/* ★ 2026-10-11r 破黏脉冲的最小误差 10°→20°(整一个齿槽以上)。
   实测(10-11p 日志) 误差 -14.5° 时打的 2.0A×250ms 脉冲, 把转子一口气甩出去
   120°(54.21→-60.79, 正好一个整圈的电角度), 之后环路在 105° 的偏差上
   满推 → 冲过目标 → 再满刹 = ±20° 大摆十几秒停不下来。
   误差只有一个齿槽(15.5°)时不该用脉冲: 前馈(1.25A)+积分(0.8A) 已经
   2.0A > 破黏 1.15A, 慢慢走过去完全走得动, 而且不会飞。 */
#define POS_KICK_MIN_ERR_DEG   28.0f
/* ★★ 2026-10-11s "有意掰一格": 停稳 400ms 以上而误差还 ≥ 13°(一个齿槽)时,
   给一个**刚好过破黏**的固定电流(1.45A, 破黏 1.15A 之上留 26% 余量),
   把转子从这里挤出去。不用脉冲: ① 1.45A 的净力矩只高出滑动摩擦 0.27A,
   越出一个齿槽约 100ms、末速 ~190eRPM, 速度环(Kv×v)一看到速度就把它刹住,
   总行程 ~21° ⇒ 刚好落在下一个齿槽上; ② 脉冲量级的那一下(2.0A×250ms)
   在 10-11p 实测把转子一甩 120°, 再不敢用。
   ③ 必须"确实停了 400ms"才允许: 否则读数在扇区边界上以 ±半个扇区乱跳时
   会跟着推 = 一个齿槽一跳的追逐(比静差更糟)。
   ④ 掰 POS_HOP_MAX 次仍不见好(读数又跳回去) ⇒ 认输、撤力、报一次,
   接受这个静差(比一直顶着发热/一直跳好); 按数字键重新允许。 */
#define POS_HOP_A             1.30f
#define POS_HOP_MAX           6U
/* ★★ 2026-10-11z 配额改成按"**这一推到底有没有让转子挪动**"计
   ----------------------------------------------------------
   实测(10-11y 日志) `t=42867..45847 Pos=195.47 err=-15.47 Iqref=-0.00` ——
   转子差一个齿槽而环路**已认输、罢工 3.1 秒**(jp=6)。原因: 我原来按"进入次数"计量,
   而进入/退出会被读数抖动带着走 ⇒ 几次摆动就把配额烧光 ⇒ 永久静差。
   现在: 用**扇区序号**(整数, 骗不了人) 作为推动结果的仲裁:
     · 推完一瞧 `sect_run` 变了 ⇒ **真挪动了一格** ⇒ 配额清零(下次从最小电流重新开始);
     · `sect_run` 没变 ⇒ 怀疑齿槽太深 ⇒ 失败次数+1, 电流上爬 0.10A;
       连 POS_HOP_MAX(6) 次"一推完全不动" ⇒ 才真认输(并报 GIVE UP)。
   这样"一次成功"会自己重置, "上一次抬过头/读数抖"不会被当成失败。 */
/* ★★ 2026-10-11t 专门给"掰一格"的误差门槛(与温柔区解耦):
   13° 介于半个扇区(7.7°, 读数噪声)与一个扇区(15.5°, 真差一个齿槽)之间。
   10-11s 直接用了 POS_GENTLE_ZONE_DEG 作门槛, 结果一改温柔区就把"掰一格"
   一起改了 —— 现在两者独立。 */
#define POS_HOP_MIN_ERR_DEG   13.0f
/* ★ 2026-10-11u 加上限: "掰一格"只管"差一个齿槽", 绝不能用于换目标的大误差。
   实测(10-11t 日志)按 0(目标 90→0)的一瞬间打了 `NUDGE #1 (err=-90.0deg)` ——
   因为转子在 90° 已静止 2530ms 而我把条件只写成"|err| >= 13°"。后果:
    ① 它会占用"掰不动就认输"的 4 次配额 ⇒ 连着换 4 次目标就可能误报"机构推不动"
      (s_pos_blocked_hard) 而整体停止出力;
    ② `NUDGE` 日志失去含义(本来是用来判"是不是真差一个齿槽"的)。
   上限取 25°(约一个半齿槽): 再大就是正常的规划器工作了。 */
#define POS_HOP_MAX_ERR_DEG   25.0f
/* ★ 2026-10-11k "半个扇区内卡住就静默接受":
   半个霍尔扇区 = 15.47°/2 = 7.7°机械 —— 这是本方案**位置分辨率的极限**, 
   转子到底在这半个扇区的哪一点是物理上无法知道的。所以:
     · 读数在 8° 以内且确实卡住不动 ⇒ 不再推(推也推不准, 只会顶在齿槽壁上
       持续振动/嗡嗡); 就让它停在齿槽里, 由齿槽自己保持;
     · 读数超过 10° 才算"真差一个齿槽", 才允许发破黏脉冲。 */
#define POS_ACCEPT_BAND_DEG      8.0f
/* ★ 2026-12-06l 普通律/CREEP 的"越过目标即刹车"门限 -------------------------
 * 三个条件同时成立才刹(与轨迹律 ⑦ 的区别: 这里没有 s_tm_sgn, 判据必须更保守,
 * 否则会把"卡在齿里往后抖一下"误判成"越过目标"):
 *   · |err| > 1.5deg   : 1.5° 以内是齿槽平衡点的正常残差, 不该动;
 *   · |err| < 15deg    : 只刹"刚冲过目标的那一格"; 误差比一个齿距还大说明是
 *                        别的工况(卡住/换目标), 不该由这条接管;
 *   · |v|   > 100eRPM  : ≈150deg/s。CREEP 的正常接近速度只有 ~130eRPM,
 *                        真正滑过齿时的速度是 200~400eRPM ⇒ 门限取在两者之间,
 *                        正常爬行永不触发, 只有"破黏滑出去"才触发。
 *                        (门限太低会让 0.70A+ 变成常态摩擦, 最后一格再也爬不动。) */
#define POS_OVERSHOOT_BRAKE_MIN_DEG    1.5f
#define POS_OVERSHOOT_BRAKE_MAX_DEG   15.0f
#define POS_OVERSHOOT_BRAKE_MIN_ERPM 100.0f
/* 脱困刹车只在该刹的时候给(时长由 POS_ESCAPE_BRAKE_TICKS 定) */
#define POS_ESC_BRAKE_V_ERPM    60.0f
#define POS_ESC_BRAKE_MIN_TICKS (25U * FOC_TICKS_PER_MS)
/* ★10-11m 超速保险门限(eRPM): 超过它一律满刹车 */
#define POS_OVERSPEED_ERPM     250.0f
/* ★ 2026-10-11h: 破黏脉冲**一见转动就收手**(|v| 超过它就不再强搭)。
   实测(10-11g): 60ms×2.2A 脉冲把转子推到 ~1300°/s, 而 2.5A 刹车需要 34°
   才能停 ⇒ 从 105.47 一口气飞过目标到 44.48(反而差 +45°), 再被推回来 ⇒ 极限环。
   现在只要速度一上来(60eRPM=90°/s)就立即交回速度环, 由它把速度压在规划曲线上。 */
#define POS_KICK_EXIT_ERPM     60.0f
/* ★ 2026-10-11j "脱困刹车": 本机的硬约束是"速度只能按扇区知道" ——
   堵转之后的第一条边沿，只能告诉你"刚刚跨了 15.5°"，而在那之前
   无论如何都拿不到速度(窗口估计里混着堵转那段)。所以第一个 15.5° 是
   无法控制的。既然齿槽间距就是 15.5°，最巧的策略就是:
     **从齿槽脱困→让它走一个齿槽→立刻全刹车** ⇒ 刚好停在下一个齿槽。
   而"卡在目标旁一个齿槽"正是最常见的工况 ⇒ 一次就到位。 */
#define POS_ESCAPE_BRAKE_TICKS (60U * FOC_TICKS_PER_MS)
#define POS_KICK_STALL_TICKS   (400U * FOC_TICKS_PER_MS)    /* 判"堵转"的静止时长 */
#define POS_KICK_COOLDOWN_TICKS (800U * FOC_TICKS_PER_MS)   /* 两次脉冲最小间隔 */

/* 位置环积分项(A) 与 阻尼用滤波速度(eRPM) */


/* 位置差分测速用(2026-10-11g): 10ms 窗口, 无滞后 */


/* 2026-10-11o: 位置差分那一路的原始值(诊断只看, 不参与控制) */

/* ---- 2026-10-11r 位置差闸门 + 动/静判定 ---- */


/* ★ 2026-10-11t 动/静判定: 100ms 内净跨了几个扇区 */







/* ---- 2026-10-11s "有意掰一格"状态 ---- */


/* 2026-10-11x 近目标"稳定爬行"状态(见 POS_SOFT_ON_DEG 注释) */







/* ---- 2026-10-11ae 定时轨迹状态(命令 t<deg> d<sec>, 见 POS_TM_PART 注释) ---- */








/* ★★ 2026-11-22: 四段时长在**武装时算一次**并固化。
   不能再在位置律里用 `s_tm_Ttick` 反推 —— 夹位后 Ttick 是 T_eff(< 名义 T)，
   拿它去乘 2/9、3/9 会把 tc/tapp 算小，和算 vc 时用的分段对不上 ⇒
   轨迹走完也到不了 D。 */




/* ✖✖ 2026-10-25 `A2h`（参考调速器）**实测失败，已全部回退**。
   用户评价：「效果不平滑，感觉走半圈慢一点，然后又加速，重复循环」。
   实测：`max|tv|=43.7°`（`A2g` 是 40.8°，没改善），总耗时 **12.8s / 标称 8.10s**。
   两个硬伤：
   ① `s_tm_vtick` 在**位置律心跳**里 +1，而 `t = vtick / FOC_CTRL_HZ(20k)`；
      但 `POS_LAW_DIV=2` ⇒ 心跳只跑 10kHz ⇒ **轨迹时钟只有真实时间的一半速度**。
   ② 机理上就不成立：参考被限幅冻住后，转子一追上甚至超调，`verr` 就变**负**
      （日志 `tv` 在 +20° ↔ -42° 之间摆）⇒ trim 反过来刹车 ⇒ 转子停 → 参考才
      能继续 ⇒ **“走一下停一下”是限幅+冻结的必然结果**，不是调参能解决的。
   教训：本机的被控对象速度是 **15.47° 阶梯**的，任何“让参考等转子”的做法
   都会把参考也变成阶梯。想平滑只能从“旋转矢量/前馈”入手，不能动参考。 */
/* 2026-10-11v: 上一次指令电流(用于检测大阶跃 ⇒ 预置电流环积分) */

/* 脱困刹车状态(2026-10-11j) */


/* 误差符号抖动抑制(2026-10-11k): 上次误差符号 + 最后一次翻号时刻 */


/* 到位死区状态(2026-10-11p): 1 = 已进入死区、完全撤力 */


/* 2026-10-11ah 近目标"松手静默"状态(见 POS_SETTLE_TICKS 注释) */



/* 2026-10-11ai 读数跳变 ⇒ 撤力(见 POS_FREEZE_TICKS 注释) */




/* 2026-10-11aj “真在飞”快判据: 连续同向边沿计数(见 POS_DIR_RUN_MIN)
   ⚠ `Hall_State_t.dir` 是 **uint8_t**(存 -1 时实际是 0xFF) ⇒ 比较前必须
   显式转 int8_t, 否则“同向”永远判不成立(0xFF != -1)。 */



/* 速度规划器状态(2026-10-09j): 当前命令速度(eRPM) 与命令加速度(eRPM/s) */



/* 破黏脉冲状态 */




/* 2026-10-11l: 连续"打完没动"的脉冲数 / 已判定推不动 */


/* 位置积分"开闸"计时: 规划器持续要求运动 POS_INTEG_ARM_TICKS 之后才非 0 */


/* 位置环堵转报警标志: 一旦报警就保持, 直到误差回到容差内才复位 */

/* "本轮超差"起点: 换目标/刚起步时 err 必然大, 但"刚起步"不等于"堵转"。
   原来只看"距上次霍尔边沿", 而停在到位点时本来就没有边沿 ⇒ 一按目标键立刻
   误报(实测: `Set tar[POS] BLOCKED? err=45.5deg, no hall edge for 11897ms`,
   同时把破黏脉冲也误触发了一次)。改为计时"err 连续超差"的时长。 */

/* ★★ 2026-10-11ag "机构推不动"不再永久生效 ----------------------------------
   实测(10-11ae 日志) `bh=1` + `err=44.06` 时环路 **25 秒一点力也不出**:
   ① `blocked_hard` 挡住驱动; ② 温和爬行的门槛是 |err| < POS_SOFT_ZONE_DEG(35)
   ⇒ err=44 那个区间**两条路都进不去** ⇒ 永久死锁。现在静默一段时间后自动
   重试(4 次全力脉冲都推不动的状态也可能是暂时的: 机构被异物卡住后又松开/
   手动拨了一下/换相方向错等), 保证环路永远不会永久不出力。 */
#define POS_BLOCK_RETRY_TICKS  (3000U * FOC_TICKS_PER_MS)

/* 位置环"飞车"计时: 滤波速度持续超过门限的拍数 */



/* ---- 2026-10-11an 定时轨迹曲线: **4 段**(见 POS_TM_TA_FRAC 注释) ------
   输入: t=已过去的时间(s); ta/tc/td/tapp=加速/匀速/减速/逼近时长(s);
         vc=巡航(°/s); vapp=逼近速度(°/s)
   输出: 返回值=已走过的机械角度(magnitude); *v_out=当前速度(°/s)
   四段全解析式 ⇒ 不积分、不漂。斜坡内部是升余弦(S 形) ⇒ 加速度连续。 */
/* ==========================================================================
 * exp(-v/V0) 查表（建议③）
 * --------------------------------------------------------------------------
 * 轨迹运行时每拍要算 1 次 `expf(-vmag_fric / POS_TM_FRIC_V0_DEG_S)`。
 * ARM 的 expf 约 100~200 周期；换成 64 点表 + 线性插值约 15 周期。
 * 自变量是本机速度(°/s)，超过 250 时 e^(-250/25)=4.5e-5 ⇒ 乘上
 * (STATIC-SLIDE)=1.25A 后只有 6e-5A，完全可以当 0，所以表只做到 250。
 * ========================================================================== */
#define TM_EXP_N      64
#define TM_EXP_VMAX   250.0f
#define TM_EXP_STEP   (TM_EXP_VMAX / (float)TM_EXP_N)
#define TM_EXP_K      ((float)TM_EXP_N / TM_EXP_VMAX)

static float s_tm_exp[TM_EXP_N + 1];

static void TM_ExpInit(void)
{
    int32_t i;
    for (i = 0; i <= TM_EXP_N; i++) {
        s_tm_exp[i] = expf(-(float)i * TM_EXP_STEP / POS_TM_FRIC_V0_DEG_S);
    }
}

/* 返回 exp(-v/V0)，v 取绝对值并鉗到 [0, VMAX] */
static float TM_ExpNeg(float v)
{
    float x, f;
    int32_t i;

    if (!(v > 0.0f)) { return 1.0f; }   /* 兼顾 NaN */
    if (v >= TM_EXP_VMAX) { return 0.0f; }
    x = v * TM_EXP_K;
    i = (int32_t)x;
    if (i >= TM_EXP_N) { return 0.0f; }
    f = x - (float)i;
    return s_tm_exp[i] + f * (s_tm_exp[i + 1] - s_tm_exp[i]);
}

static float TM_Profile4(float t, float ta, float tc, float td, float tapp,
                         float vc, float vapp, float *v_out)
{
    const float PI = 3.14159265f;
    float p1 = vc * ta * 0.5f;
    float p2 = p1 + vc * tc;
    float p3 = p2 + (vc + vapp) * td * 0.5f;
    float p;
    if (t <= 0.0f) {
        *v_out = 0.0f;
        return 0.0f;
    }
    if (t < ta) {                                    /* 加速(S 形): 0 → vc */
        float u = t / ta;
        float su, cu;                              /* ★ 查表代替 sinf/cosf */
        FOC_SinCos(PI * u, &su, &cu);
        *v_out = vc * 0.5f * (1.0f - cu);
        p = vc * ta * (u * 0.5f - su / (2.0f * PI));
    } else if (t < ta + tc) {                        /* 匀速: vc */
        *v_out = vc;
        p = p1 + vc * (t - ta);
    } else if (t < ta + tc + td) {                   /* 减速(S 形): vc → vapp */
        float u  = (t - ta - tc) / td;
        float dv = vc - vapp;
        float su, cu;
        FOC_SinCos(PI * u, &su, &cu);
        *v_out = vapp + dv * 0.5f * (1.0f + cu);
        p = p2 + td * (vapp * u + dv * (u * 0.5f
                                       + su / (2.0f * PI)));
    } else if (t < ta + tc + td + tapp) {            /* 逼近: vapp **线性减到 0**
                                                       ★ cal19: 原来是"恒 vapp",
                                                       时间一到速度从 vapp 直接
                                                       硬切到 0 ⇒ 转子带着
                                                       400+°/s 掠进齿槽再被弹回。
                                                       改成线性收敛 ⇒ 轨迹自己
                                                       在 t=T 时 v=0, 平滑落地。 */
        float u = (t - ta - tc - td) / tapp;
        *v_out = vapp * (1.0f - u);
        p = p3 + vapp * tapp * (u - 0.5f * u * u);
    } else {                                         /* 结束: 停在目标上 */
        *v_out = 0.0f;
        p = p3 + vapp * tapp * 0.5f;
    }
    return p;
}

/* ---- 4 段时长分配(★ 唯一真源) ----
   SetTimedTarget(武装+算 vc) 与位置律(逐拍算参考) **必须用同一份**，
   否则“t>ta”的判据和轨迹曲线会打架。
   原比例: 2/9 · 3/9 · 2/9 · 2/9。
   ★ 2026-11-22: 加减速段超过 POS_TM_ACC_TIME_MAX_S 时夹住；
     **匀速段 tc 保持 3/9·T 不变（不补回）** ⇒ 实际总时长变短。
   ★ 2026-12-27v: 逼近段超过 POS_TM_APP_TIME_MAX_S 时夹到它, **被砍掉的时间补回
     匀速段**(与上面加减速不同: 这里必须补, 否则总行程会少) ⇒ 总时长不变,
     只有"末段慢爬"变短。短行程(tapp<2s)不受影响。
   返回: 有效总时长 Teff = ta+tc+td+tapp (≤ 入参 T)。
         ★ 调用方必须拿它去算 s_tm_Ttick，否则段号/结束判据会不同步。 */
static float TM_SegTimes(float T, float *ta, float *tc, float *td, float *tapp)
{
    float a = T * POS_TM_TA_FRAC;
    float d = T * POS_TM_TD_FRAC;
    float c = T * POS_TM_TC_FRAC;                                             /* 匀速段不变量 */
    float p = T * (1.0f - POS_TM_TA_FRAC - POS_TM_TC_FRAC - POS_TM_TD_FRAC);

    if (POS_TM_APP_TIME_MAX_S > 0.0f) {
        if (p > POS_TM_APP_TIME_MAX_S) {
            c += (p - POS_TM_APP_TIME_MAX_S);   /* 砍下来的时间补回匀速段 */
            p  = POS_TM_APP_TIME_MAX_S;
        }
    }

    /* ⚠ 这里**不能**用 #if: 预处理表达式里不能出现浮点常量。
       用普通 if 即可 —— 全是编译期常量, -O3 会直接折叠掉。 */
    if (POS_TM_ACC_TIME_MAX_S > 0.0f) {
        if (a > POS_TM_ACC_TIME_MAX_S) a = POS_TM_ACC_TIME_MAX_S;
        if (d > POS_TM_ACC_TIME_MAX_S) d = POS_TM_ACC_TIME_MAX_S;
    }

    *ta = a;
    *tc = c;
    *td = d;
    *tapp = p;
    return a + c + d + p;
}

/* ==========================================================================
 * ★★★ 2026-10-24 运行时可调的「力矩档 / 速度档」(接口见 foc_app.h)
 * --------------------------------------------------------------------------
 * 做法: **保持原宏名不变**, 只把它们的值从编译期常量换成运行期变量
 *       (`#undef` + 重新 `#define`), 下面几千行代码一个字都不用改。
 *
 * 默认 cap = 2.5A(= 原 POS_IQ_CAP_A) ⇒ 比例 r = 1.0 ⇒ **所有数值与改动前完全相同**,
 * 所以这个改动本身是"零行为变化"的。
 *
 * 用户把力矩档调到 X A 时, 下面各项按 r = X/2.5 等比放大, 保持原有标定比例:
 *     POS_IQ_CAP_A / POS_DAMP_MAX_A  (总上限 / 满刹车)
 *     POS_TM_DAMP_MAX_A              (轨迹期阻尼项, 原 0.80 = 0.32·cap)
 *     POS_TM_P_TRIM_MAX_A            (位置微调,     原 2.00 = 0.80·cap)
 *     POS_KICK_A                     (破黏脉冲,     原 2.00 = 0.80·cap)
 * ⚠ 故意**不**缩放(它们是"温柔/防冲过头"的柔性参数, 不是力矩上限):
 *     POS_IQ_RUN_A(1.5) / POS_SOFT_IQ_A(1.30) / POS_SOFT_IQ_MAX_A(1.60) /
 *     POS_INTEG_MAX_A(0.8)
 *
 * ⚠⚠ 2026-10-25 **POS_TM_IQ_DRIVE_MAX_A 已从上面的等比缩放里拿出来** ——
 *   驱动侧上限现在是一个**绝对量**(基准 1.70A, 不随 band 变), 只在
 *   "过了起步窗口 + 确实掉队"时才按掉队量线性放开到 band。
 *   详见 POS_TM_DRIVE_GATE_TA / POS_TM_DRIVE_BOOST_DEG 的注释。
 * ========================================================================== */
/* ★★★ 2026-10-25 第②步: 驱动侧限流与"力矩档"**解耦** -------------------
 * 旧写法: drive = 1.70 × (band/2.50) ⇒ band 放大 ⇒ 起步"踢出扇区"的净力矩同步
 *   变大(净 = drive − 静摩擦 1.45A)。实测:
 *     band 2.70 ⇒ drive 1.84 ⇒ 净 0.39A ⇒ 0→360 的 max|tv| = 25~30°
 *     band 3.50 ⇒ drive 2.38 ⇒ 净 0.93A ⇒ 冲得更狠, tv 反而变差
 *   而 band 缩小时 drive 又不够: band 1.50 ⇒ drive 1.02A ⇒ 深齿槽根本推不动,
 *   实测 0.85s 的行程跑了 **5.2s**，中间 STICTION kick + CREEP 一路升到 1599mA。
 *
 * 新写法: ① 基准恒为 POS_TM_IQ_DRIVE_DEF_A(1.70A 绝对量, 不随 band 变);
 *        ② 过了起步窗口(同摩擦前馈的 ta×1.5)且真的掉队(|verr| 大)时,
 *           按掉队量**线性**放开到 band:
 *              |verr| ≤ 10°   ⇒ 1.70A            (正常跟踪; 起步柔和)
 *              |verr| = 22.5° ⇒ (1.70+band)/2   (band 2.70 ⇒ 2.20A)
 *              |verr| ≥ 35°   ⇒ band            (真卡死 / F=ma 不够)
 *        ③ 后面的限幅只管**驱动方向**(ts·s_tm_iq); 刹车方向仍由
 *           POS_DAMP_MAX_A(= band) 限 ⇒ 放开驱动权限**不会削弱刹车**。
 * 因为放开量是 |verr| 的连续函数(无滞后开关), 不会像"卡住就升/不卡就降"
 * 那样退化成方波(那是 cal18/cal19 反复出错的根因)。
 *
 * ★ 2026-10-25 实测(band 3.30, 门 = ta×1.5 ≈ 285ms):
 *     方向     max\|tv\|   max\|Iqref\|   max drive cap
 *     0→360    25.5°        **1.70A**       2.69A
 *     360→0    54.4/54.6°   **2.29A**       2.96A
 *   ⇒ 两个结论:
 *   ① **0→360 根本不是缺电流**: 环自己只要 1.70A, cap 放到 2.69 也没用上。
 *      它的 25.5° 来自观测器/齿槽, 不是电流权限。
 *   ② **360→0 是真的缺**: 它要 2.29A, band 2.70 时被 drive=1.84 卡住。
 *      但起步窗口把前 285ms 钉在 1.70A ⇒ 误差一路冲到 54°(2.70 档时
 *      固定 1.84A 只有 32~50°)。**这个时间门是负优化, 已置 0。**
 *   verr 是"参考−实际"的**跟踪误差**, 起步时 ≈ 0、随着参考拉开才长大,
 *   所以去掉时间门不会让起步变狠 —— 它天然就只在本环真的掉队后才放开。
 * -------------------------------------------------------------------------- */
#define POS_TM_DRIVE_GATE_TA      0.0f    /* 2026-10-25: 1.5 → 0(时间门取消) */
#define POS_TM_DRIVE_BOOST_DEG   10.0f    /* 超过这个掉队量才开始放开 */
#define POS_TM_DRIVE_BOOST_SPAN  25.0f    /* 再多这么多就放到满(band) */

/* 改动前的原始常量(作为运行期缩放的基准, 不要再改) */
#define POS_IQ_CAP_DEF_A        2.5f
#define POS_TM_IQ_DRIVE_DEF_A   1.70f
#define POS_TM_DAMP_DEF_A       0.80f
#define POS_TM_P_TRIM_DEF_A     2.00f
#define POS_KICK_DEF_A          2.0f
#define POS_VMAX_DEF_DEG_S      800.0f
#define POS_ACC_DEF_DEG_S2      8000.0f

static float s_iq_cap_a      = POS_IQ_CAP_DEF_A;      /* 总电流上限(A) */
static float s_iq_drive_cap  = POS_TM_IQ_DRIVE_DEF_A; /* 轨迹期驱动侧上限(A) */
static float s_tm_damp_cap   = POS_TM_DAMP_DEF_A;     /* 轨迹期阻尼项上限(A) */
static float s_trim_cap      = POS_TM_P_TRIM_DEF_A;   /* 位置微调上限(A) */
static float s_kick_cap      = POS_KICK_DEF_A;        /* 破黏脉冲电流(A) */
static float s_vmax_deg_s    = POS_VMAX_DEF_DEG_S;    /* 巡航速度上限(机械°/s) */
static float s_accmax_deg_s2 = POS_ACC_DEF_DEG_S2;    /* 峰值加速度上限(°/s²) */
/* ★ 2026-12-06i: 下面三个原来都是编译期常量, 现在改成运行时可用按键调,
   免得为一次小改动反复烧录。默认值 = 曾经在日志里验证过的取值。 */
static float s_appr_damp_mult = POS_TM_DAMP_TAIL_DEF_MULT;   /* 逼近段阻尼倍率(×) */
static float s_appr_iq_max    = POS_TM_APPROACH_IQ_MAX_DEF_A;/* 逼近段驱动侧上限(A) */
static float s_appr_guard_deg = POS_TM_APPROACH_GUARD_DEF_DEG;/* 逼近段限流的误差门限(°) */
static float s_tail_iq_max    = POS_TM_TAIL_IQ_MAX_DEF_A;    /* 收尾踢驱动侧上限(A) */

#undef  POS_IQ_CAP_A
#define POS_IQ_CAP_A            (s_iq_cap_a)
#undef  POS_DAMP_MAX_A
#define POS_DAMP_MAX_A          (s_iq_cap_a)
#undef  POS_TM_IQ_DRIVE_MAX_A
#define POS_TM_IQ_DRIVE_MAX_A   (s_iq_drive_cap)
#undef  POS_TM_DAMP_MAX_A
#define POS_TM_DAMP_MAX_A       (s_tm_damp_cap)
#undef  POS_TM_P_TRIM_MAX_A
#define POS_TM_P_TRIM_MAX_A     (s_trim_cap)
#undef  POS_KICK_A
#define POS_KICK_A              (s_kick_cap)
#undef  POS_TM_VMAX_MECH_DEG_S
#define POS_TM_VMAX_MECH_DEG_S  (s_vmax_deg_s)
#undef  POS_TM_ACC_MAX_DEG_S2
#define POS_TM_ACC_MAX_DEG_S2   (s_accmax_deg_s2)

/* 越过目标时的刹车电流(A)。**固定 0.70A, 不随速度放大** —— 必须 < 破静摩擦
   (1.15A), 才能保证"只能刹停、不能反向驱动"。详见 POS_TM_TAIL_BRAKE_A 上面的
   2026-12-06l 失控记录。轨迹律 ⑦ 和普通律 ⑦b 共用。 */
static float FOC_OvershootBrakeA(void)
{
    float br = POS_TM_TAIL_BRAKE_A;

    if (br > s_iq_cap_a) { br = s_iq_cap_a; }
    return br;
}

static void FOC_App_SetIqCap(float cap)
{
    float r;

    if (!(cap > FOC_APP_TORQUE_MIN_A)) { cap = FOC_APP_TORQUE_MIN_A; }
    if (cap > FOC_APP_TORQUE_MAX_A)    { cap = FOC_APP_TORQUE_MAX_A; }

    r = cap / POS_IQ_CAP_DEF_A;
    s_iq_cap_a     = cap;
    /* ★ 2026-10-25: 驱动侧上限**不随 band 缩放**(绝对量 1.70A)。
       它在轨迹里每拍按 |verr| 重新算, 这里只给个初值。 */
    s_iq_drive_cap = POS_TM_IQ_DRIVE_DEF_A;
    s_tm_damp_cap  = POS_TM_DAMP_DEF_A     * r;
    s_trim_cap     = POS_TM_P_TRIM_DEF_A   * r;
    s_kick_cap     = POS_KICK_DEF_A        * r;
}

static void FOC_App_SetSpeedInt(float deg_s)
{
    if (!(deg_s > FOC_APP_SPEED_MIN_DEG_S)) { deg_s = FOC_APP_SPEED_MIN_DEG_S; }
    if (deg_s > FOC_APP_SPEED_MAX_DEG_S)    { deg_s = FOC_APP_SPEED_MAX_DEG_S; }

    s_vmax_deg_s = deg_s;
    /* 加速度上限跟着速度走: 否则低速档时"加速度/巡航速度"比例失衡,
       短行程会退化成"几乎全程在加速"。
       默认 360°/s → 8000°/s²(与改动前完全一致)。 */
    s_accmax_deg_s2 = deg_s * (POS_ACC_DEF_DEG_S2 / FOC_APP_SPEED_DEF_DEG_S);
    if (s_accmax_deg_s2 < 500.0f)   { s_accmax_deg_s2 = 500.0f; }
    if (s_accmax_deg_s2 > 40000.0f) { s_accmax_deg_s2 = 40000.0f; }
}

/* ==========================================================================
 * ★★★ 2026-12-06 (架构评审 P1/P2) 位置环拆成 6 段 + 显式子状态机
 * --------------------------------------------------------------------------
 *  原来 FOC_DoPositionLoop 是一个 1260 行的函数, 把六件互相独立的事揉在一起:
 *    ① 输入/诊断   角度更新、两路测速融合、动-静判定、跑飞保护、堵转看门狗
 *    ② 轨迹心跳    定时轨迹的段号推进 与 "到位且真的停住" 收尾
 *    ③ 子状态检测  脱困刹车 / 误差翻号 / 到位死区 / 松手静默 / 读数冻结
 *    ④ 轨迹律      定时轨迹的摩擦前馈 + 位置微调 + 阻尼 + α-β 观测器
 *    ⑤ 普通律      S 曲线速度规划 + 温柔爬行 + 位置积分 + 五道旁路保护
 *    ⑥ 输出        兜底钳位 + 电流环积分预置 + 下发 + 分段计时
 *
 *  ★ 为什么要拆(见架构评审 P1/M2): 所有"到点后噪声/突然跳一个齿槽"的历史 bug
 *    都出在这一段, 而它是 1260 行、最深 6 层嵌套 —— 改任何一处都得通读全文。
 *    现在 FOC_DoPositionLoop 只负责"谁在什么时候跑", 每段各有独立函数名。
 * ========================================================================== */

/* --------------------------------------------------------------------------
 * ① 输入 + 诊断(每拍必跑, 不能降频)
 * 返回 0 = 本拍已结束(力矩探针在跑 / 已判跑飞进 FAULT)
 * -------------------------------------------------------------------------- */
static uint8_t FOC_PosInput_Update(FOC_Control_t *foc, float dt_s,
                                   float *erpm_out, float *pos_deg_out,
                                   uint32_t *err_run_out)
{
    uint8_t mi = foc->config.motor_id;
    float erpm_now;
    float pos_now_deg;
    int8_t saved_torque;
    uint32_t err_run = 0U;

    s_pre_t0 = BSP_Cycle_Now();  /* ★ 拆分计时: PRE 段的起点 */
    /* ★ 2026-10-11ag "机构推不动"只当 3s, 之后自动重试(见 POS_BLOCK_RETRY_TICKS) */
    if (s_pos_blocked_hard &&
        (foc->tick - s_pos_block_tick) > POS_BLOCK_RETRY_TICKS) {
        s_pos_blocked_hard = 0U;
        s_pos_kick_fail    = 0U;
        LOGD("[POS] BLOCK retry: allowing pushes again\r\n");
    }
    /* ---- PRE 段(每拍): 角度更新 ----
       Park 变换用的电角度必须每拍都新, 否则电流矢量会滞后一个分频周期。 */
    {
        uint32_t at0 = BSP_Cycle_Now();      /* ★ 角度更新单独计时(ANG) */
        FOC_UpdateAngle(foc, &erpm_now);
        FOC_ProfAcc(BSP_Cycle_Now() - at0,
                    &s_ang_cyc_sum, &s_ang_cyc_max, &s_ang_cyc_cnt);
    }

    /* ---- 开环力矩探针 ----
       绕过位置/转速环, 直接施加恒定 iq 脉冲(期间强制 torque_dir=+1,
       使实际施加电流的符号就是 probe_iq_A), 观察机械角往哪边走.
       一次即可测定 "+Iq→+mech 还是 -mech", 从而确定反馈符号. */
    if (foc->probe_remain > 0U) {
        foc->probe_remain--;
        foc->current_loop.id_ref = 0.0f;
        if (foc->probe_remain == 0U || fabsf(erpm_now) > 2500.0f) {
            /* 脉冲结束(或转速过高安全截断) */
            foc->current_loop.iq_ref = 0.0f;
            LOGD("[PROBE] stop erpm=%d mech=%dmdeg\n",
                 (int)erpm_now,
                 (int)(AngleObserver_GetMechDeg(&foc->angle, foc->config.pole_pairs)
                       * 1000.0f));
            FOC_UpdateCurrent(foc);
            return 0U;
        }
        saved_torque = foc->torque_dir;
        foc->torque_dir = 1;                      /* 探针符号==probe_iq_A */
        foc->current_loop.iq_ref = foc->probe_iq_A;
        FOC_UpdateCurrent(foc);
        foc->torque_dir = saved_torque;
        return 0U;
    }

    /* 真实机械角度(多圈累加), 取代原先的 "转速×0.1" 伪位置 */
    pos_now_deg = AngleObserver_GetMechDeg(&foc->angle, foc->config.pole_pairs);

    /* ★★ 2026-10-11r 霍尔边沿计数(给下面的"位置差闸门"用):
       窗口内跨了几条边沿, 就限定了位置读数**物理上**最多能变几个扇区 ——
       这是区分"真位移"和"扇区序号判错"的依据。 */
    if (foc->hall.edge_tick != s_pos_edge_seen) {
        s_pos_edge_seen = foc->hall.edge_tick;
        s_pos_win10_edges++;
        /* ★★ 2026-10-11aj 连续同向边沿计数(见 POS_DIR_RUN_MIN 注释) */
        if ((int8_t)foc->hall.dir == s_pos_dir_last) {
            if (s_pos_dir_run < 250U) s_pos_dir_run++;
        } else {
            s_pos_dir_last = (int8_t)foc->hall.dir;
            s_pos_dir_run  = 1U;
        }
    }

    /* 位置环(只用于诊断/到位判定) */
    /* 只保留它维护 pos_err_deg / arrived(供显示与到位判断); 速度指令不再使用 */
    (void)PositionLoop_Update(&foc->position_loop,
                              pos_now_deg,
                              foc->pos_target_deg_cmd,
                              dt_s,
                              foc->tick);

    /* 阻尼用的速度反馈用 **快滤波**(τ=12ms). 原来与速度环共用 s_erpm_filt
       (τ=0.1s), 在 ~3Hz 的位置振荡上有 ~100° 相位滞后 ⇒ 阻尼项变成"助推"。
       ---- 2026-10-11g 再加一路无滞后测速 ----
       `erpm_now` 只有霍尔边沿测速: 边沿之间是保持值, 窗口估计还跨 3 个扇区
       (~45°机械)取平均 ⇒ 加速/减速时严重滞后。实测(10-11f 日志): 转子已在
       扇区内飞过 23.1°(≈674°/s), 而环路只看到 84eRPM(差 8 倍) ⇒ 环路以为
       "还没到规划速度", 继续正推(1.86A) ⇒ 一直推到冲过目标 15~80° 才看到
       高速去反拉 ⇒ ±2.5A 来回摆几转停不下来。
       位置现在是绝对值算法(连续、无歧义) ⇒ 直接用**位置差分**(10ms 窗口)
       算速度: 无滞后。两路取**幅值较大者**: 宁可高估(多刹一点, 安全),
       绝不低估(低估 = 跑飞/冲过头)。 */
    {
        uint32_t dtk = foc->tick - s_pos_vdiff_tick;
        if (dtk >= (10U * FOC_TICKS_PER_MS)) {               /* 10ms 窗口 */
            float dth   = pos_now_deg - s_pos_vdiff_deg;
            float v_pos = dth / (float)dtk * (float)FOC_CTRL_HZ
                          * CFG_ERPM_PER_MECH_DEG_S_PP(foc->config.pole_pairs);   /* deg/s → eRPM */
            float maxj  = (s_pos_win10_edges == 0U)
                              ? POS_WIN_N0_MAX_DEG
                              : (((float)s_pos_win10_edges + 0.7f)
                                 * POS_SECTOR_DEG_M(foc->config.pole_pairs));
            uint8_t gated = (fabsf(dth) > maxj) ? 1U : 0U;
            s_pos_vdiff_deg   = pos_now_deg;
            s_pos_vdiff_tick  = foc->tick;
            s_pos_win10_edges = 0U;
            /* ★★ 2026-10-11r 闸门: 这个位置差物理上可能吗?
               窗口内只跨了 n 条边沿 ⇒ 位移最多 (n+1) 个扇区; 一条都没跨 ⇒ 位移
               必然小于一个扇区(实测最快 674°/s ⇒ 10ms 最多 6.7°)。超了就是
               读数跳变(扇区序号判错/边界抖动/整圈滑), 这一路**丢弃不融合**,
               只在日志里保留原值(用户看到的 vp 尖刺仍然是它, 但不再进控制)。 */
            if (gated) {
                s_pos_jump_cnt++;
            }
            /* ★★ 2026-10-11n 致命 bug 修正 —— “取幅值较大者”在**方向翻转**时
               会选到错的那一路:
                 边沿/模型估计 `erpm_now` 在无边沿时按 τ=80ms 指数衰减 ⇒ 转子
                 已反转后它仍然带着**旧方向**的大数值(如 -448eRPM)上百 ms；
                 而位置差分 `v_pos` 方向永远是对的, 但刚起步时数值小。
                 两条一“比幅值”, 就选中了方向错的旧值 ⇒ 环路以为“还在往后飞”
                 ⇒ 一直满推 +2.5A ⇒ 真的推到飞起来 ⇒ 位置读数反向 ⇒ 又满刹
                 ⇒ **±38° 的大摆**(vsp 与位置变化反向, 日志里就是它)。
               修正: 两路**符号矛盾时以位置差分为准**(方向一定对)；只有同号
               时才取幅值大的(宁可高估多刹一点)。 */
            if (!gated) {
                if ((v_pos * erpm_now) < 0.0f) {
                    erpm_now = v_pos;
                } else if (fabsf(v_pos) > fabsf(erpm_now)) {
                    erpm_now = v_pos;
                }
            }
            s_pos_vpos_raw = v_pos;   /* 只给日志看(诊断用, 2026-10-11o) */
        }
    }

    s_pos_erpm_filt += (dt_s / POS_DAMP_TAU_S) * (erpm_now - s_pos_erpm_filt);

    /* ★★ 2026-10-11t 动/静判定(见 POS_SECT_WIN_TICKS 注释): 100ms 内净跨了几个扇区。
       这是**唯一**用来回答"转子到底停了没有"的量 —— 它比位置差可靠得多:
         · 单边沿/模型外推速度在边界翻转(±300eRPM 假值);
         · 位置差分被整扇区跳变污染(±1000eRPM 假值);
         · 位置差的"连续多窗都在动"判据在减速/换向时必然出现净位移≈0 的窗口,
           于是判成"停了" ⇒ 环路在高速飞行中撤力(10-11s 实测的摆动发动机)。
       而净扇区数是整数、单调、单点噪声改不了它。 */
    {
        uint32_t dtk = foc->tick - s_pos_sect_tick;
        if (dtk >= POS_SECT_WIN_TICKS) {
            int32_t dsect = foc->angle.sect_run - s_pos_sect_prev;
            s_pos_sect_prev = foc->angle.sect_run;
            s_pos_sect_tick = foc->tick;
            s_pos_move   = (dsect >= POS_MOVE_SECT_MIN ||
                            dsect <= -POS_MOVE_SECT_MIN) ? 1U : 0U;
            /* ★ 2026-10-11y "在飞"加滞后计数: 实测停住时边界的**非对称抖动**
               也能让 200ms 净跨 ≥2 扇区(见 t=24373: Pos=0.00 err=0.00 却 mv=1
               vs=-103 ⇒ 被判"在飞" ⇒ 环路拿假速度砸 -1.87A ⇒ 把转子撺出去)。
               真飞行必然连续跨窗, 抖动不会 ⇒ 连续 2 个窗(400ms)才确认。 */
            if (dsect >= POS_FLY_SECT_MIN || dsect <= -POS_FLY_SECT_MIN) {
                if (s_pos_fly_cnt < 3U) s_pos_fly_cnt++;
            } else if (s_pos_fly_cnt > 0U) {
                s_pos_fly_cnt--;
            }
            s_pos_flying = (s_pos_fly_cnt >= 2U) ? 1U : 0U;
            s_pos_v_sect = (float)dsect * POS_SECTOR_DEG_M(foc->config.pole_pairs)
                           / ((float)dtk / (float)FOC_CTRL_HZ)
                           * CFG_ERPM_PER_MECH_DEG_S_PP(foc->config.pole_pairs);   /* 诊断(eRPM) */
        }
    }

    /* ---- 跑飞保护 (2026-10-01 ★新增, 安全兵) ----
       位置环必须有"跑飞"兜底: 一旦角度/方向出错(实测: ALIGN 未标定 offset),
       闭环会变成正反馈, 电机一路加速 —— 日志里 Pos 到过 -39616°(110 圈)、
       vsp 撞死 ±3000 限幅、相电流 5.4A、机构被抽得飞快。两道门:
       ② 滤波速度持续 200ms(4000 拍) 超过 1500eRPM —— 飞车。
       ① 位置偏离目标超过基线+余量(见下) —— 原为硬编码 720°。
       命中就 FAULT + 关 PWM, 按 'r' 清故障重来。 */
    /* ---- ★ 2026-10-25 自适应跑飞门槛(代替原来的硬编码 720°) ----
       ① 换目标的那一拍: 把"当时的指令距离"记为基线, 允许超基线
          POS_RUNAWAY_MARGIN_DEG。 ⇒ `t7200`(dist=6480°) 不再一发出就 FAULT;
             `t720` 也不再压在原门槛上"有时行有时不行"。
       ② 位置律中间断过(ALIGN / STARTUP / 故障重来, 位置可能被重置) ⇒ 也要
          重新给基线, 否则一换状态就被判跑飞。 */
    {
        float e = fabsf(foc->position_loop.pos_err_deg);
        uint8_t relatch = 0U;

        if (foc->pos_target_deg_cmd != s_pos_tgt_seen) { relatch = 1U; }
        if ((s_pos_allow_tick != 0U) &&
            ((foc->tick - s_pos_allow_tick) > 500U)) { relatch = 1U; }
        if (relatch != 0U) {
            s_pos_tgt_seen  = foc->pos_target_deg_cmd;
            s_pos_err_allow = e + POS_RUNAWAY_MARGIN_DEG;
            if (s_pos_err_allow < POS_RUNAWAY_MIN_DEG) {
                s_pos_err_allow = POS_RUNAWAY_MIN_DEG;
            }
        }
        s_pos_allow_tick = foc->tick;

        if (e > s_pos_err_allow) {
            LOGW("[POS] RUNAWAY: err=%ddeg > allow=%ddeg -> FAULT\r\n",
                 (int)e, (int)s_pos_err_allow);
            FOC_Control_SetFault(foc, 0x0010);
            s_pos_fast_cnt = 0U;
            return 0U;
        }
    }
    if (fabsf(s_pos_erpm_filt) > POS_RUNAWAY_V_ERPM(foc->config.pole_pairs)) {
        s_pos_fast_cnt++;
        if (s_pos_fast_cnt > (200U * FOC_TICKS_PER_MS)) {
            LOGW("[POS] RUNAWAY: |vsp|=%deRPM -> FAULT\r\n", (int)s_pos_erpm_filt);
            FOC_Control_SetFault(foc, 0x0011);
            s_pos_fast_cnt = 0U;
            return 0U;
        }
    } else {
        s_pos_fast_cnt = 0U;
    }

    /* ---- 堵转看门狗(2026-10-01, 2026-10-09 修误报) ----
       位置误差还大、但霍尔超过 0.8s 没跳边沿 = 转子根本没动(机械卡死/到限位/
       角度估计失效). 只报警不停机, 便于区分"算法不动"和"机构动不了". 报一次.
       ⚠ 原来只看"距上次霍尔边沿 > 0.8s", 而**停在到位点时本来就没有边沿** ⇒
       一按目标键就误报(实测: `[POS] BLOCKED? err=45.5deg, no hall edge for
       11897ms` —— 转子在 44.48° 停着 hold, 并不是堵转). 现在改为要求"err 本轮
       连续超差 > 0.8s", 换目标/刚起步时计时从 0 重新起算。 */
    {
        float err_now = foc->position_loop.pos_err_deg;
        uint32_t since_edge = foc->tick - foc->hall.edge_tick;

        if (fabsf(err_now) > foc->position_loop.arrive_tol_deg) {
            if (s_pos_err_run_tick == 0U) s_pos_err_run_tick = foc->tick;
        } else {
            s_pos_err_run_tick = 0U;
        }
        err_run = (s_pos_err_run_tick == 0U) ? 0U
                                             : (foc->tick - s_pos_err_run_tick);

        if (err_run > (800U * FOC_TICKS_PER_MS) &&
            since_edge > (800U * FOC_TICKS_PER_MS)) {
            if (!s_pos_blocked_logged) {
                s_pos_blocked_logged = 1;
                LOGW("[POS] BLOCKED? err=%dmdeg, no hall edge for %lums (Iqref=%dmA)\n",
                     (int)(err_now * 1000.0f), (unsigned long)(since_edge / FOC_TICKS_PER_MS),
                     (int)(foc->current_loop.iq_ref * 1000.0f));
            }
        } else {
            s_pos_blocked_logged = 0U;
        }
    }

    *erpm_out    = erpm_now;
    *pos_deg_out = pos_now_deg;
    *err_run_out = err_run;
    return 1U;
}

/* --------------------------------------------------------------------------
 * ② 定时轨迹心跳: 推进段号 + 判定收尾(与下面走哪条出力分支无关)
 * -------------------------------------------------------------------------- */
static void FOC_PosTrajHeartbeat(FOC_Control_t *foc, float err)
{
    uint8_t mi = foc->config.motor_id;

        /* ★★ 2026-10-11ag 定时轨迹的"心跳"放在这里(与下面走哪一条分支无关) ----
           原来只在"速度规划"那条分支里推进并结束 ⇒ 一旦转子落在到位/死区分支
           (实测 D=0.9° 那种小目标), `s_tm_active` 就永远不会清零,
           `tm=1` 卡了十几秒。现在不管走哪条分支都会推进段号并在超时后结束。
           另外 `s_tm_t0 == 0` 表示"还没真正起步"(命令下完还要 ALIGN/STARTUP),
           第一拍位置环才锚定时间轴 —— 否则轨迹的参考会在 ALIGN 期间自己跑掉。 */
        if (s_tm_active) {
            float t, Tm, ta, tc, td, tapp;
            if (s_tm_t0 == 0U) s_tm_t0 = foc->tick;
            t  = (float)(foc->tick - s_tm_t0) / (float)FOC_CTRL_HZ;
            Tm = (float)s_tm_Ttick / (float)FOC_CTRL_HZ;
            /* ★ 用武装时固化的分段(夹位后 tc/tapp 不一定是 Tm 的 3/9、2/9) */
            ta   = s_tm_ta;
            tc   = s_tm_tc;
            td   = s_tm_td;
            tapp = s_tm_tapp;
            if (t < ta) {
                s_tm_phase = 1U;
            } else if (t < (ta + tc)) {
                float f = (tc > 1.0e-6f) ? ((t - ta) / tc) : 1.0f;
                uint8_t ph = (uint8_t)(2.0f + f * 4.0f);   /* 匀速 2..6 */
                s_tm_phase = (ph > 6U) ? 6U : ph;
            } else if (t < (ta + tc + td)) {
                s_tm_phase = 7U;                            /* 减速 7 */
            } else if (t < (ta + tc + td + tapp)) {
                s_tm_phase = 9U;                            /* 逼近 9 */
            } else {
                s_tm_phase = 8U;                            /* 收尾(已到点) */
            }
            /* ★★★ cal19: 结束前必须"转子真的停住了"。
               原来 `t>=Tm` 就直接结束 ⇒ 下一拍跳进"到位/静默撤力"分支把力矩
               清零, 而转子当时还有 ~400°/s: 实测 t=27432 Pos=360.00 →
               t=27457 Pos=341.01(**-19°, 折算 -760°/s**), 然后停在 340.69 达
               230ms, 再被推回 360 —— 用户看到的就是"到了目标又弹一下"。
               现在要求"距上次霍尔边沿 > 120ms"(= 已经慢于 ~129°/s) 才结束;
               等待期间轨迹参考停在目标上(v_eff=0), 由 trim+damp 把它剥住。
               安全帽: 超过 Tm+0.6s 无论如何结束。 */
            if (t >= Tm || fabsf(err) < POS_TM_DONE_DEG) {
                /* ★ cal22: 必须"**既到位又停住**"才结束。
                   cal19 只要 quiet 就结束 ⇒ 转子在 344°(差 17°) 处被齿槽顶住、
                   60ms 没边沿就被判成"安静" ⇒ 轨迹提前收工 ⇒ 又掉回老爬行律。 */
                uint8_t quiet = ((foc->tick - foc->hall.edge_tick) >
                                 POS_TM_END_QUIET_TICKS) ? 1U : 0U;
                uint8_t done  = (quiet && (fabsf(err) < POS_TM_DONE_DEG)) ? 1U : 0U;
                /* ★ 2026-12-06 让路规则: 规划时间已过 + 转子**真的停住**一段时间
                   + 残差已在一个齿距(15.47°)以内 ⇒ 认输收工, 别再磨。
                   实测(t=42435/47639): 残差 0.52° 却因为 > DONE_DEG(0.5) 判不了
                   done ⇒ 轨迹一直挂到 `Tm+1.2s`; 期间 `s_tm_active=1` 会堵住
                   静音通道 ⇒ 到点后还要嗡 1~3 秒。
                   有了这条, 最坏情况从 1.2s 缩到 250ms 量级; 若收尾前馈真的把
                   转子推动了, 会产生霍尔边沿 ⇒ quiet=0 ⇒ 计时自动重来, 不影响
                   正常的"掉队后拉回来"。 */
                uint8_t giveup = ((t > Tm) && quiet &&
                                  ((foc->tick - foc->hall.edge_tick) >
                                   POS_TM_GIVEUP_TICKS)) ? 1U : 0U;
                if ((done != 0U) || (giveup != 0U) || (t > (Tm + 0.60f))) {
                    s_tm_active = 0U;
                    s_tm_phase  = 0U;
                    /* ★ 2026-10-24: 只置事件, 由主循环打印(见 s_tm_done_evt 注释)。
                       用来看“力矩档”是否真的改善了深齿槽滞后。 */
                    s_tm_done_tv    = (int32_t)(s_tm_max_tverr * 1000.0f);
                    s_tm_done_iq    = (int32_t)(s_tm_max_iq * 1000.0f);
                    s_tm_done_band  = (int32_t)(s_iq_cap_a * 1000.0f);
                    s_tm_done_drive = (int32_t)(s_tm_max_drive * 1000.0f);
                    s_tm_done_evt   = 1U;
                    s_tm_max_tverr = 0.0f;
                    s_tm_max_iq    = 0.0f;
                    s_tm_max_drive = 0.0f;
                    /* 诊断量清零: 不清的话 hold 时一直挂着上次轨迹的 tv/ff/tr */
                    s_tm_dbg_verr = 0.0f;
                    s_tm_dbg_ff   = 0.0f;
                    s_tm_dbg_trim = 0.0f;
                }
            }
        }
}

/* --------------------------------------------------------------------------
 * ③ 子状态检测: 五个检测器只**更新各自的标志/计时器**, 不决定出力。
 *    出力决策在 FOC_PosForceLaw() 里由 s_pos_sub 一次性仲裁。
 * -------------------------------------------------------------------------- */
static void FOC_PosGateUpdate(FOC_Control_t *foc, float err)
{
    uint8_t mi = foc->config.motor_id;

        /* ---- 脱困刹车计时(2026-10-11j) ----
           堵转(边沿间隔 > 400ms)期间置标志; 一出现新边沿且近目标 ⇒ 启动一段
           强制全刹车(见 POS_ESCAPE_BRAKE_TICKS 注释)。 */
        {
            uint32_t se = foc->tick - foc->hall.edge_tick;
            if (se > POS_KICK_STALL_TICKS) {
                s_pos_esc_stalled = 1U;
            } else if (se < 5U && s_pos_esc_stalled) {
                s_pos_esc_stalled = 0U;
                if (fabsf(err) < POS_GENTLE_ZONE_DEG) {
                    s_pos_brake_end = foc->tick + POS_ESCAPE_BRAKE_TICKS;
                }
            }
            /* ★ 10-11m: 去掉了 10-11k 加的"速度小就提前松手" —— 实测那会在
               刚脱困、速度估计还没上来的时候把刹车提前取消掉(日志里
               `t=41848 Pos=41.11 vsp=-185 Iqref=0.00` —— 转子正反向飞着,
               环路却撤了力) ⇒ 直接飞 200°。刹车就固定打满 POS_ESCAPE_BRAKE_TICKS。 */
            if (s_pos_brake_end != 0U && foc->tick >= s_pos_brake_end) {
                s_pos_brake_end = 0U;
                s_pos_integ     = 0.0f;
            }
        }

        /* ★ 10-11k 误差符号翻号检测(抖动抑制, 见 POS_HOLD_BAND_DEG 注释) */
        {
            int8_t sgn = (err > 0.0f) ? 1 : ((err < 0.0f) ? -1 : 0);
            if (sgn != 0 && sgn != s_pos_err_sign) {
                s_pos_err_sign      = sgn;
                s_pos_err_flip_tick = foc->tick;
            }
        }

        /* ★★ 2026-10-11p 到位死区(施密特): 先更新状态, 再决定这一拍给不给力 */
        {
            float hold_in = POS_HOLD_IN_DEG;
            /* ★ 2026-10-25 精度模式(E 键): 到位死区必须**跟着 arrive_tol 一起缩**。
               否则 arrive_tol 改到 1.0° 也没用 —— 3.34° < 7.5° ⇒ 直接进死区
               撑力, 电机一点不动(实测 A2b 日志)。 */
            if (foc->position_loop.arrive_tol_deg < hold_in) {
                hold_in = foc->position_loop.arrive_tol_deg;
            }
            /* ★ 2026-12-28c: 退出门限同样跟着本台电机的扇区宽缩(见 POS_HOLD_OUT_FRAC) */
            float hold_out = POS_SECTOR_DEG_M(foc->config.pole_pairs) * POS_HOLD_OUT_FRAC;
            if (hold_out > POS_HOLD_OUT_DEG) hold_out = POS_HOLD_OUT_DEG;
            if (fabsf(err) < hold_in) {
                if (s_pos_hold_in_tick == 0U) s_pos_hold_in_tick = foc->tick;
                if ((foc->tick - s_pos_hold_in_tick) > POS_HOLD_SETTLE_TICKS) {
                    s_pos_hold = 1U;      /* 确实停下来了 ⇒ 进入死区 */
                }
            } else {
                s_pos_hold_in_tick = 0U;
            }
            if (s_pos_hold && fabsf(err) > hold_out) {
                s_pos_hold = 0U;          /* 真跑掉一个齿槽以上才重新介入 */
            }
        }

        /* ★★ 2026-10-11ah 近目标"松手静默"(见 POS_SETTLE_TICKS 注释) */
        {
            uint32_t se = foc->tick - foc->hall.edge_tick;
            if (se < 3U && foc->hall.edge_tick != s_pos_settle_etick) {
                s_pos_settle_etick = foc->hall.edge_tick;
                if (!s_tm_active &&
                    fabsf(err) < POS_SETTLE_ARM_DEG &&
                    (foc->hall.prev_dt == 0U ||
                     foc->hall.prev_dt > POS_SETTLE_SLOW_DT)) {
                    s_pos_settle_tick = foc->tick;
                    if (s_pos_soft_on) {
                        /* 这次推动被边沿截断 —— 按"有没有真的动"结算配额 */
                        s_pos_soft_on       = 0U;
                        s_pos_soft_end_tick = foc->tick;
                        s_pos_hop_cnt       = 0U;   /* 有边沿 ⇒ 真的挪过一格 */
                    }
                }
            }
            if (s_pos_settle_tick != 0U &&
                (foc->tick - s_pos_settle_tick) < POS_SETTLE_TICKS) {
                s_pos_settling = 1U;
            } else {
                s_pos_settling = 0U;
                s_pos_settle_tick = 0U;
            }
        }

        /* ★★ 2026-10-11ai 读数跳变 ⇒ 本拍/本节拍彻底撤力(见 POS_FREEZE_TICKS)
           ★ 2026-10-11ak: 定时轨迹期间**不冻** —— 轨迹是速度前馈控制, 位置
           读数的毛刺不影响它跟线; 反而冻结 150~400ms 会让轨迹严重滞后
           (实测把一次 1s 的移动切成一跳一跳的阶梯)。 */
        {
            uint32_t age;
            if (s_pos_jump_cnt != s_pos_jump_seen) {
                s_pos_jump_seen = s_pos_jump_cnt;
                if (!s_tm_active) {
                    if (s_pos_freeze_t0 == 0U) s_pos_freeze_t0 = foc->tick;
                    s_pos_freeze_tick = foc->tick;
                }
            }
            age = (s_pos_freeze_t0 != 0U) ? (foc->tick - s_pos_freeze_t0) : 0U;
            if (s_pos_freeze_t0 != 0U && age < POS_FREEZE_MAX_TICKS &&
                (foc->tick - s_pos_freeze_tick) < POS_FREEZE_TICKS) {
                s_pos_frozen = 1U;
            } else {
                s_pos_frozen = 0U;
                s_pos_freeze_t0 = 0U;
                s_pos_freeze_tick = 0U;
            }
        }

        /* ★★★ cal26: 回弹后**立刻**重新介入。
           实测 `8` 到点撤力 → 溜回一个齿槽(16.7°) → 要 0.77s 才爬回来:
           其中 ~250ms 是 s_pos_settling 的“松手静默”, 另外一部分是积分开闸
           的 300ms。现在: 误差一旦超过一个齿槽(POS_REENGAGE_DEG=13°,
           与 POS_HOLD_OUT_DEG 同量级), 说明转子已经真的溜走了 ⇒ 静默/冻结
           这两种“判停”标志立刻作废, 直接走正常律。
           ⚠ 只清 settling/frozen, **不清 hold** —— hold 自己有自己的施密
           特带(7.5°进 / 13°出), 清掉反而会在目标附近蹭。 */
        if (!s_tm_active && (fabsf(err) > POS_REENGAGE_DEG)) {
            s_pos_settling    = 0U;
            s_pos_settle_tick = 0U;
            s_pos_frozen      = 0U;
            s_pos_freeze_t0   = 0U;
            s_pos_freeze_tick = 0U;
        }
}

/* --------------------------------------------------------------------------
 * ④ 定时轨迹律(命令 `t<角度> d<秒>`): 摩擦前馈 + 位置微调 + 阻尼 + 观测器
 *    out_v_tgt: 只用于"积分开闸计时"与日志, 不作为电流指令
 * -------------------------------------------------------------------------- */
static void FOC_PosTrajLaw(FOC_Control_t *foc, float err, float pos_now_deg,
                           float dt_s, float *v_tgt)
{
    uint8_t mi = foc->config.motor_id;

                    float t   = (float)(foc->tick - s_tm_t0) / (float)FOC_CTRL_HZ;
                    float Tm  = (float)s_tm_Ttick / (float)FOC_CTRL_HZ;
                    float ta, tc, td, tapp;
                    float vp  = 0.0f;
                    /* ★ 用武装时固化的分段(与算 vc 时完全一致) */
                    ta   = s_tm_ta;
                    tc   = s_tm_tc;
                    td   = s_tm_td;
                    tapp = s_tm_tapp;
                    float p   = TM_Profile4(t, ta, tc, td, tapp,
                                            s_tm_vc, s_tm_vapp, &vp);
                    float ref = s_tm_deg0 + (float)s_tm_sgn * p;
                    float verr = ref - pos_now_deg;      /* 轨迹位置误差(机械°) */
                    /* ★★ 2026-10-11am 模型前馈 + 2026-10-11ao 速度相关摩擦
                       + 阻尼(见 POS_TM_FRIC_* / POS_TM_DAMP_A_PER_DEG_S 注释):
                       电流 = 摩擦(v_轨迹) + a_轨迹×0.0001 + 位置微调 + 阻尼,
                       不用任何"实测速度"做增益 ⇒ 不会有毛刺×增益的继电器翻转。 */
                    float v_eff = (float)s_tm_sgn * vp;      /* 规划的机械°/s */
                    float a_eff = 0.0f;
                    if (s_tm_vprev_valid != 0U) {
                        a_eff = (v_eff - s_tm_vprev) / dt_s;
                        if (a_eff >  POS_TM_ACC_MAX_DEG_S2) a_eff =  POS_TM_ACC_MAX_DEG_S2;
                        if (a_eff < -POS_TM_ACC_MAX_DEG_S2) a_eff = -POS_TM_ACC_MAX_DEG_S2;
                    }
                    s_tm_vprev       = v_eff;
                    s_tm_vprev_valid = 1U;
                    {
                        float vmag = fabsf(v_eff);
                        float iq_f = 0.0f;
                        float trim, damp;
                        /* ★★★ cal18 (2026-10-18) —— Stribeck 的自变量改成
                           **转子实际速度**, 不再用"规划速度。
                           ---- 旧写法的致命点(由日志定量) ----
                           `POS_TM_FRIC_V0_DEG_S` 只有 25°/s, 而规划速度在
                           S 曲线加速段 **100ms 就涨到 84°/s** ⇒ 前馈从
                           1.45A 落到 0.24A; 但此刻转子还**一动没动**
                           (实测 `8`: 前 264ms 只走了 15°, 滞后 25°) ⇒
                           **破黏那 1.2A 全落在 trim 身上** ⇒ trim 堆到
                           +0.44~+1.48A ⇒ 一破黏就以 **730°/s** 冲出去(规划 407)
                           ⇒ 之后全靠 trim 反过来刹车 ⇒ 刹车增益与驱动增益
                           不对称(齿槽吃驱动、不吃刹车) ⇒ **1~3Hz 极限环**
                           = 用户看到的"振动"。
                           ---- 现在的做法 ----
                           vmag_fric = min(|规划速度|, |实测速度|):
                             · 转子不动(vsp≈0) ⇒ 一直给 1.45A 破黏;
                             · 转子起来了 ⇒ 实测上来 ⇒ 前馈自然降到 0.20A;
                             · **取 min 是关键**: v_eff 是上限 ⇒ 测速尖刺只能让
                               前馈**变大**(= 多给一点力), 永远不会因为尖刺
                               把前馈打到 0 —— 保留了原设计"不拿测速
                               做增益"的安全性。
                           副作用: 卡在齿槽里时 vsp≈0 ⇒ 前馈恒为 1.45A,
                           恰好是抬起根据地的力 ⇒ 顺便治了"停顿感"。 */
                        /* ★★★ cal19 (2026-10-18) —— **回退 cal18 的"跟随实测速度"写法**。
                           cal18 用 `min(|v_eff|, 1.5路|vsp|)`, 本意是"转子不动就
                           一直给 1.45A 破黏"。问题: `vsp`/`ob` 会在运动中间**整段
                           塌到 0**(实测 t=27015 ob=0 / 27045 vsp=7 / 27281 ob=0,
                           每次持续 30~100ms) ⇒ 摩擦前馈退化成 **0.20 ↔ 1.45A 的
                           方波** ⇒ 慢→ff=1.45→猛冲(实测 565 / 686 / 939 °/s)
                           →快→ff=0.20→掠速→慢 … 这就是"不平滑"的直接原因。
                           现在改成**一次性的起步破黏**: 只在
                             ① 还在加速段前 1.5·ta 之内, 且
                             ② 还没离开起点一个扇区(|pos-deg0| < 12°)
                           时把摩擦前馈钉在静摩擦 1.45A; 一转起来立刻回到
                           f(规划速度)。于是"踹一脚"只发生在起步, 运动中间
                           前馈是规划速度的平滑函数, 不会再有方波。 */
                        /* ★★★ cal22 (2026-10-18) —— 前馈的"速度来源"分三种场合:
                           ① 正常巡航/加减速: 直接用规划速度 v_eff;
                           ② 起步破黏 (t < 1.5·ta 且还没离开起点一个扇区);
                           ③ **收尾掉队** (t > Tm, 参考已停在目标上, v_eff=0, 但还差 >1°)。
                             旧代码在 ③ 时: v_eff=0 ⇒ 整个前馈块被 `if (vmag>0.01)` 门控
                             跳过 ⇒ iq_f=0 ⇒ 只剩 trim 的 0.030A/° ⇒ 差 17° 才 0.51A
                             **推不动齿槽** ⇒ 卡在原地几百 ms。实测:
                               t=179996 Pos=344.12 err=15.88 tm=9
                               t=180114 Pos=342.57 err=17.43 tm=0 ←轨迹提前结束
                               t=180851 Pos=360.00           ←0.7s 后才靠老爬行律挪进来
                             这一段就是用户感知的"到点前一顿"。
                             现在 ②③ 都强制用静摩擦 1.45A, ③ 用位置误差的方向。 */
                        float   v_ff = v_eff;
                        uint8_t hw   = 0U;
                        float   damp_gain = POS_TM_DAMP_A_PER_DEG_S;
                        if ((t < (ta * 1.5f)) &&
                            (fabsf(pos_now_deg - s_tm_deg0) < POS_TM_START_DEG)) {
                            hw = 1U;                              /* ② 起步破黏 */
                        } else if ((t > Tm) &&
                                   (fabsf(verr) > POS_TM_TAIL_FF_DEG) &&
                                   ((foc->tick - foc->hall.edge_tick) >
                                    POS_TM_TAIL_STALL_TICKS)) {
                            /* ③ 收尾掉队（2026-10-25 A2e 的“低速段放宽”已回退，
                               原因见 POS_TM_TAIL_FF_DEG 上面的回退记录）。
                               恢复原条件：整段 creep 跑完(t > Tm)才给静摩擦
                               1.45A；`|verr| > 8°` 保留，T70 依旧安静。
                               ★ 2026-12-06: 再加"转子确实停住"(无霍尔边沿
                               >100ms)才打脉冲, 见 POS_TM_TAIL_STALL_TICKS ——
                               避免扇区抖动让 ±1.45A 来回翻。 */
                            hw   = 2U;
                            v_ff = (verr >= 0.0f) ? 50.0f : -50.0f;
                        }
                        vmag = fabsf(v_ff);
                        /* hw ≠ 0 ⇒ expf(0)=1 ⇒ fric = POS_TM_FRIC_STATIC_A (1.45A)
                           ★ 2026-12-27y 方案B: 逼近段也一样(见 POS_TM_APPROACH_STATIC_FF)
                           ★ 2026-12-28: 逼近段的前馈再夹到本台电机的 POS_TM_APP_FF_A
                             (M1 1.05A / M2 0.85A) —— 直接用 STATIC(M1 1.45A) 会一直
                             顶在逼近段限流 1.30A 上, 破黏时多带 0.42A ⇒ +3.53° 过冲。 */
                        uint8_t app_static = ((POS_TM_APPROACH_STATIC_FF != 0) &&
                                              (hw == 0U) &&
                                              (t > (ta + tc + td))) ? 1U : 0U;
                        float vmag_fric = ((hw != 0U) || (app_static != 0U)) ? 0.0f : vmag;
                        /* ① 摩擦前馈: 速度相关(Stribeck) + 符号软过渡 */
                        if (vmag > 0.01f) {
                            float fric = POS_TM_FRIC_SLIDE_A
                                       + (POS_TM_FRIC_STATIC_A - POS_TM_FRIC_SLIDE_A)
                                         * TM_ExpNeg(vmag_fric);
                            if ((app_static != 0U) && (fric > POS_TM_APP_FF_A)) {
                                fric = POS_TM_APP_FF_A;
                            }
                            float s = v_ff / POS_TM_FF_SIGN_DEG_S;
                            if (s >  1.0f) s =  1.0f;
                            if (s < -1.0f) s = -1.0f;
                            if (vmag < POS_TM_FF_VMIN) s *= (vmag / POS_TM_FF_VMIN);
                            iq_f = s * fric;
                        }
                        /* ★★★ 2026-12-06 逼近段"别把转子推过齿槽" ----------------
                           实测(10kHz 日志, 两次到点都一样):
                             t=12650 Pos=360.26 err=-0.26 Iqref=+0.47
                                     vsp=143eRPM(≈214°/s) 规划只有 28°/s  ff=0.74
                             t=12796 Pos=375.48 err=-15.48          ← 冲过一整个齿槽
                             t=19768 Pos=270.78 err=-0.78 Iqref=+0.48 ff=0.77
                             t=19879 Pos=285.48 err=-15.48          ← 同上
                           成因①: 摩擦前馈只按**规划速度**给力, 转子已经追平/超过参考了
                             它还在用 0.74A 往前推;
                           成因②: 阻尼只有 0.002A/(°/s), 面对 +186°/s 的超速只能出
                             -0.17A ⇒ 抵不过前馈, 净 +0.47A 继续推。
                           修法(两处都是**连续函数**, 不做阈值切换 —— 遵循本文件
                           A2e/cal18 的教训):
                             ① 逼近段(减速结束之后)的前馈按"落后参考多少"线性缩放:
                                追平(verr→0)时连续降到 0, 不再推着它冲过齿槽;
                             ② 逼近段阻尼放大 POS_TM_DAMP_TAIL_DEF_MULT 倍, 给刹车足够权限。
                           期望(按日志数值): Iqref 从 +0.47A 变成约 -0.5A,
                           冲过齿槽的 15.48° 应降到 5° 上下。------------------------- */
                        if (t > (ta + tc + td)) {
                            /* ★★ 2026-12-27: `lag` 必须按**运动方向**取, 不能直接拿 verr。
                               verr = ref − pos 的符号随 s_tm_sgn 翻:
                                 sgn=+1: 转子落后参考 ⇒ verr>0 ⇒ lag=1 ⇒ 满前馈 ✓
                                 sgn=−1: 转子落后参考 ⇒ verr<0 ⇒ 旧式 lag=clamp(verr/2)=**0**
                                         ⇒ 整个逼近段前馈被压成 0, 只剩 trim 的 0.03A/°。
                               实测(3600→0, fw 2026-12-27n): 卡在 29.21° 时
                                 tv(verr)=−15.2 ff=0.00 tr=−0.12 ⇒ 推不动齿槽 → 轨迹
                                 走完(tm 9→8)也没动 → 只能靠 hw==2/破黏脉冲救 ⇒ 停 7.9°
                                 (正好压在 arrive_tol 8° 边上)。
                               改成 sgn·verr 后两个方向完全对称。 */
                            float lag = ((float)s_tm_sgn) * verr / POS_TM_FF_LAG_DEG;
                            if (lag < 0.0f) lag = 0.0f;
                            if (lag > 1.0f) lag = 1.0f;
                            /* ⚠ 只缩放**正常巡航前馈**(hw==0)。收尾掉队前馈(hw==2)的
                               方向是 sign(verr), 正常工作点恰恰是 verr<0(转子超在参考
                               前面) ⇒ 若一起缩放, lag 恒为 0 ⇒ **收尾前馈被彻底关掉**。
                               实测(t=44565): err=-14.24°(远超 8° 门限)却只有
                               Iqref=-0.10A ⇒ 死等 800ms 推不动 → 轨迹结束后由
                               1300mA 的 CREEP 一推, 整个齿槽弹过去 = 用户看到的
                               "等 800ms 又突然动一个齿槽"。 */
                            if (hw == 0U) {
                                iq_f *= lag;
                            }
                            damp_gain *= s_appr_damp_mult;
                        }
                        /* ② 位置微调(弹簧): 有权限驱动也**有权限刹车** */
                        trim = POS_TM_P_TRIM_A_PER_DEG * verr;
                        if (trim >  POS_TM_P_TRIM_MAX_A) trim =  POS_TM_P_TRIM_MAX_A;
                        if (trim < -POS_TM_P_TRIM_MAX_A) trim = -POS_TM_P_TRIM_MAX_A;
                        /* ★ 2026-10-25 B1: trim 斜率限制(**只限增**, 减小不限速)
                           见 POS_TRIM_SLEW_EN 的说明。 */
#if POS_TRIM_SLEW_EN
                        {
                            float dmax = POS_TRIM_SLEW_UP_A_S * dt_s;
                            if (trim > (s_tm_trim_out + dmax)) {
                                trim = s_tm_trim_out + dmax;
                            }
                            s_tm_trim_out = trim;
                        }
#endif
                        /* ③ 速度阻尼(用模型观测速度, 不用毛刺测速; 自带限幅) */
                        damp = damp_gain * (v_eff - s_tm_vobs);
                        if (damp >  POS_TM_DAMP_MAX_A) damp =  POS_TM_DAMP_MAX_A;
                        if (damp < -POS_TM_DAMP_MAX_A) damp = -POS_TM_DAMP_MAX_A;
                        s_tm_iq = iq_f + POS_TM_A_PER_DEG_S2 * a_eff + trim + damp;
                        if (s_tm_iq >  POS_DAMP_MAX_A) s_tm_iq =  POS_DAMP_MAX_A;
                        if (s_tm_iq < -POS_DAMP_MAX_A) s_tm_iq = -POS_DAMP_MAX_A;
                        /* ④ 驱动侧限流: 基准 1.70A 固定 + 掉队时线性放开到 band,
                           见 POS_TM_DRIVE_GATE_TA / POS_TM_DRIVE_BOOST_DEG 注释 */
                        {
                            float cap = POS_TM_IQ_DRIVE_DEF_A;
                            if (t > (ta * POS_TM_DRIVE_GATE_TA)) {
                                float e = fabsf(verr);
                                if (e > POS_TM_DRIVE_BOOST_DEG) {
                                    float k = (e - POS_TM_DRIVE_BOOST_DEG)
                                            / POS_TM_DRIVE_BOOST_SPAN;
                                    if (k > 1.0f) k = 1.0f;
                                    cap += (s_iq_cap_a - POS_TM_IQ_DRIVE_DEF_A) * k;
                                }
                            }
                            if (cap < POS_TM_IQ_DRIVE_DEF_A) cap = POS_TM_IQ_DRIVE_DEF_A;
                            if (cap > s_iq_cap_a)           cap = s_iq_cap_a;
                            s_iq_drive_cap = cap;
                            if (cap > s_tm_max_drive) { s_tm_max_drive = cap; }
                            {   float ts = (float)s_tm_sgn;
                                if (ts * s_tm_iq > cap) {
                                    s_tm_iq = ts * cap;
                                } }
                        }
                        /* ⑤ 收尾踢(hw==2)的总电流单独限幅 —— 见 POS_TM_TAIL_IQ_MAX_DEF_A。
                           只压"沿运动方向推"的那一侧; 刹车侧不限制。 */
                        if (hw == 2U) {
                            float ts  = (float)s_tm_sgn;
                            float lim = s_tail_iq_max;
                            if (lim > s_iq_cap_a) { lim = s_iq_cap_a; }
                            if ((ts * s_tm_iq) > lim) {
                                s_tm_iq = ts * lim;
                            }
                        }
                        /* ⑥ 逼近段"只破一格"限流 —— 见 POS_TM_APPROACH_IQ_MAX_DEF_A。
                           与上面的 ⑤ 的区别: ⑤ 只管收尾踢(hw==2); 这一条管**整个
                           逼近段**, 因为实测证明 1.5 个齿距的滑齿也可以在
                           hw==0 的普通逼近里发生。 */
                        if ((t > (ta + tc + td)) &&
                            (fabsf(verr) < s_appr_guard_deg)) {
                            float ts  = (float)s_tm_sgn;
                            float lim = s_appr_iq_max;
                            if (lim > s_iq_cap_a)    { lim = s_iq_cap_a; }
                            if ((ts * s_tm_iq) > lim) {
                                if ((s_pos_tail_log & 0x01U) == 0U) {
                                    s_pos_tail_log |= 0x01U;
                                    /* ⚠ 这里在**中断上下文**里, LOG_Printf 走的是
                                       LogFmt 那个极简整数格式化器(见 bsp_stm32g4.c),
                                       不支持 %f —— 写 %f 会打成 "?.2f" 并把后面的
                                       变参全部错位。所以一律用 milli 单位的整数。 */
                                    LOGD("[TM] approach cap: dem=%dmA -> %dmA (verr=%dmdeg)\r\n",
                                         (int)(ts * s_tm_iq * 1000.0f),
                                         (int)(lim * 1000.0f),
                                         (int)(verr * 1000.0f));
                                }
                                s_tm_iq = ts * lim;
                            }
                        }
                        /* ⑦ 越过目标还在往前冲 ⇒ 反打一脚刹车 -----------------------
                           判据(**无状态**, 不依赖任何 latch):
                             · sgn·err < 0            : 转子已经越过**目标**(不是越过
                                                        profile 参考 —— 这两者不一样!)
                             · sgn·vobs > 60 deg/s    : 还在沿驱动方向往前冲
                           两条同时成立就一直刹到"停下来"为止(每 60ms 续一次)。
                           停下后 vobs 掉到 60 以下 ⇒ 自动松手; 若齿槽把它拉回来、
                           err 变正 ⇒ 也不会再刹。
                           ⚠ 为什么必须是 err 而不是 verr(2026-12-06j 的 bug):
                             verr = ref − pos 是相对**时间参考**的误差, 爬行段
                             参考还没走到目标时, 转子追上参考就会让 verr 变号
                             (正常跟踪行为)。拿 verr 当"越过目标"用, 就会在
                             离目标还有 16° 的地方倒着刹车 —— 实测 move 135->270
                             被刹到反向, 然后一口气滑到 293.63(超 23.6°)。
                           刹车幅值见 POS_TM_TAIL_BRAKE_A(0.70A < 破黏 1.15A,
                           所以它只能把在动的转子刹住, 停住后推不动)。 */
                        if (((float)s_tm_sgn * err < 0.0f) &&
                            (((float)s_tm_sgn * s_tm_vobs) > POS_TM_TAIL_BRAKE_MIN_V) &&
                            (foc->tick >= s_pos_tail_brake_end)) {
                            s_pos_tail_brake_end = foc->tick + POS_TM_TAIL_BRAKE_TICKS;
                        }
                        if (s_pos_tail_brake_end != 0U) {
                            /* ⚠ 守卫: 只有"仍在前冲"(sgn·vobs > 0)才继续刹。
                               一旦转子停下/反向, 立刻撤刹车 —— 否则刹车会变成
                               反向驱动(2026-12-06l 就是这样失控的, 见上面注释)。 */
                            if ((foc->tick < s_pos_tail_brake_end) &&
                                (((float)s_tm_sgn * s_tm_vobs) > 0.0f)) {
                                float br = FOC_OvershootBrakeA();
                                s_tm_iq = -(float)s_tm_sgn * br;
                                if ((s_pos_tail_log & 0x02U) == 0U) {
                                    s_pos_tail_log |= 0x02U;
                                    LOGD("[TM] brake %dmA x %ums: err=%dmdeg vobs=%ddeg/s\r\n",
                                         (int)(br * 1000.0f),
                                         (unsigned)(POS_TM_TAIL_BRAKE_TICKS / FOC_TICKS_PER_MS),
                                         (int)(err * 1000.0f), (int)s_tm_vobs);
                                }
                            } else {
                                s_pos_tail_brake_end = 0U;
                            }
                        }
                        s_tm_dbg_verr = verr;
                        s_tm_dbg_ff   = iq_f;
                        s_tm_dbg_trim = trim + damp;
                        /* ★ 2026-10-24: 单次轨迹的峰值指标 */
                        if (fabsf(verr) > s_tm_max_tverr) { s_tm_max_tverr = fabsf(verr); }
                        if (fabsf(s_tm_iq) > s_tm_max_iq)  { s_tm_max_iq = fabsf(s_tm_iq); }
                        /* ⑤ 速度观测器更新(用刚算出的指令电流作为模型输入)
                           ★★★ cal18: 模型输入必须是"**真正产生加速度的那部分**
                           电流", 也就是 `s_tm_iq - iq_f`。原来减的是
                           `sgn × POS_TM_FRIC_SLIDE_A`(=0.20A 的**滑动**摩擦),
                           而实际减掉的是 `iq_f`(破黏期 1.45A) ⇒ 观测器以为
                           "还有 1.25A 在加速" ⇒ 速度被系统性抬高。
                           α-β 观测器的稳态偏置可以**精确地**算出来:
                             vobs_dot = K·u + wo²·oerr = 0  ⇒ oerr = -K·u/wo²
                             vobs = v_true - 2·wo·oerr = v_true + (2K/wo)·u
                           代入 K=10000, wo=30 ⇒ **vobs = v_true + 667·u** (°/s/A)。
                           日志验证(t=11660): iq=0.92, 真速 192 ⇒
                             预测 vobs = 192 + 667×(0.92-0.20) = 672, 实测 vob=676 ✔
                           于是阻尼项 0.002×(407-676) = -0.54A 恒被 -0.50A 限幅打死
                           ⇒ 环路退化成"纯 P 位置环"(ωn=17rad/s, ζ≈0) ⇒ 极限环。
                           现在 u = iq - iq_f, 稳态就是 a_ff + trim + damp ≈ 0
                           ⇒ 偏置消失, 阻尼真正生效。 */
                        {
                            float wo    = POS_TM_OBS_WO_RAD_S;
                            /* ★ cal28: 模型输入限幅，防止 trim 把观测速度吹大
                               (详见 POS_TM_OBS_IQNET_MAX_A 的注释) */
                            float iq_net = s_tm_iq - iq_f;
                            float oerr;
                            if (iq_net >  POS_TM_OBS_IQNET_MAX_A) iq_net =  POS_TM_OBS_IQNET_MAX_A;
                            if (iq_net < -POS_TM_OBS_IQNET_MAX_A) iq_net = -POS_TM_OBS_IQNET_MAX_A;
                            s_tm_vobs   += POS_TM_K_DEG_S2_PER_A * iq_net * dt_s;
                            s_tm_posobs += s_tm_vobs * dt_s;
                            oerr = pos_now_deg - s_tm_posobs;
                            s_tm_posobs += (2.0f * wo) * oerr * dt_s;
                            s_tm_vobs   += (wo * wo) * oerr * dt_s;
                            if (s_tm_vobs >  POS_TM_OBS_VMAX_DEG_S) s_tm_vobs =  POS_TM_OBS_VMAX_DEG_S;
                            if (s_tm_vobs < -POS_TM_OBS_VMAX_DEG_S) s_tm_vobs = -POS_TM_OBS_VMAX_DEG_S;
                        }
                    }
                    *v_tgt = v_eff * CFG_ERPM_PER_MECH_DEG_S_PP(foc->config.pole_pairs);   /* 仅供积分开闸/日志参考(不用作电流) */
                    /* ★★ 2026-10-11ap: 轨迹期间位置积分与爬行状态一律清零 ——
                       轨迹律是唯一权威, 不许"破齿槽助手"再叠上来。 */
                    s_pos_integ   = 0.0f;
                    s_pos_soft_on = 0U;
}

/* --------------------------------------------------------------------------
 * ⑤b 普通律(没有定时轨迹时的默认律)
 * --------------------------------------------------------------------------
 *  内容(全部为原 FOC_DoPositionLoop 里那一大段, 逐字搬过来):
 *    · S 曲线速度规划(巡航限速 + v=K√d 进近减速 + jerk/加速度限幅)
 *    · 定时轨迹的分发(有轨迹就交给 FOC_PosTrajLaw)
 *    · 贴近目标的"温柔爬行"(CREEP: 按连续失败次数逐级加大电流)
 *    · 位置积分(只在真堵转时才长, 见 POS_INTEG_* )
 *    · 五道旁路保护: 脱困刹车 / 超速保险 / 破黏脉冲 / 抖动抑制 / 分档限幅
 *
 *  ⚠ 这些量互相耦合很深(共享 iq_drive/hop/v_tgt/dist 等中间量), 再往下切会
 *    把中间量变成一堆出参, 反而更难读。所以保持为一个"一个职责 = 普通律"的
 *    函数; 真正需要单独改的(轨迹律/子状态/输入/输出)已经拆出去了。
 * -------------------------------------------------------------------------- */
static float FOC_PosApproachLaw(FOC_Control_t *foc, float err, float v,
                                uint8_t flying_fast, float pos_now_deg,
                                float dt_s, uint32_t err_run)
{
    uint8_t mi = foc->config.motor_id;   /* 下面用到的 s_pos_ / s_tm_ 宏都依赖它 */
    float iq_target = 0.0f;

            /* ⚠ 2026-10-11b: 进门多了"|v|<POS_ARRIVE_V_ERPM"这一条 —— 原来只要
               |err|<6° 就拓力矩, 而进容差时往往还有上百 eRPM 速度 ⇒ 靠惯性滑出去
               一个齿槽(15°)又变超差 ⇒ 在容差带边上反复。现在 "还在飞" 就不撤力矩,
               继续由下面的速度环把它杀回到接近 0 再撒手。 */
            /* ======== 位置 → 速度规划: jerk 受限 S 曲线 (2026-10-09j) ========
               用户要求"启动慢加速 → 匀速 → 接近目标减速"并按段划分。这里用
               加加速度受限的 S 曲线速度规划器, 7 个自然段(加速、减速各自再细分
               就是常说的 9 段):
                 ①加速起头(jerk+) ②恒加速 ③加速收尾(jerk-) ④匀速
                 ⑤减速起头(jerk-) ⑥恒减速 ⑦减速收尾(jerk+)
               ★ 与上一版的关键区别: 上一版只"限速不跟踪" ⇒ 驱动(P+积分 1.5~2.4A)
                 要靠 0.015×超速 去平衡 ⇒ 实际速度会稳在"允许速度 + 驱动/0.015"
                 (比允许速度高一倍!) ⇒ 过冲、目标附近大幅左右摆(实测 Tgt=180
                 在 120°~200° 之间荡)。现在速度是**被命令并被跟踪**的:
                      iq = Kv×(v_cmd − v) + 位置积分
                 速度被真正压在规划曲线上, 接近目标时 v_cmd→0 ⇒ 平滑停住。
               ★ 也不再要位置 P 项: P 与速度环互相顶正是"高出允许速度一倍"的
                 成因; 位置静差交给积分(它本来就是位置积分), 而积分只在"卡住
                 不动"时增长(破齿槽用), 不参与正常运动 ⇒ 不会来回摆。 */
            float iq_drive;
            uint8_t hop = 0U;      /* 2026-10-11s: 本拍是否在"有意掰一格" */
            {
                float dist = fabsf(err);

                /* 巡航限速 与 进近减速曲线 v=√(2ad) */
                float v_lim = (dist < POS_DECEL_ZONE_DEG)
                                  ? POS_DECEL_K_ERPM * sqrtf(dist)
                                  : POS_VCRUISE_ERPM;
                if (v_lim > POS_VCRUISE_ERPM) v_lim = POS_VCRUISE_ERPM;
                float v_tgt = (err > 0.0f) ? v_lim : -v_lim;

                /* ★★ 2026-10-11ae 定时轨迹接管速度规划(命令 `t<角度> d<秒>`):
                   直接用轨迹的"位置参考 + 速度前馈"代替 v=14√d 那套。
                   ⚠ 这里只改 v_tgt(及其后级限流/电流环), 不动后面的近目标
                   逻辑 —— 轨迹走完(t>=T)自动交回普通逻辑收尾。 */

                if (s_tm_active != 0U) {
                    FOC_PosTrajLaw(foc, err, pos_now_deg, dt_s, &v_tgt);
                } else {
                    s_tm_vprev_valid = 0U;
                }

                /* 积分"开闸"计时(见 POS_INTEG_ARM_TICKS 注释): 只要规划器还在
                   要求运动就算"想动", 从第一次要求开始计时 */
                if (fabsf(v_tgt) > 1.0f) {
                    if (s_pos_arm_tick == 0U) s_pos_arm_tick = foc->tick;
                } else {
                    s_pos_arm_tick = 0U;
                }

                /* ★★ 2026-10-11e 关键修正: 误差方向一变(转子越过目标), 立刻把命令
                   速度 v_cmd 清 0。这就是"摆不停"的元凶。
                   实测数据(10-11d 日志, Tgt=90): 转子刚冲过目标(err 由正变
                   -15.5°), 环路却还在出 **+1.28A 正推**, 而当时 vsp 只有 66eRPM
                   ⇒ 反推 0.015×(v_cmd−v)=1.28 得 **v_cmd≈+150** —— 即规划器还
                   在从 +200 按 DEC 斜坡往下走, 要 100~150ms 才变负。这 100~150ms
                   里 2.5A 继续往前推 ⇒ 多冲 **+500~750eRPM**(实测峰值 547/729eRPM,
                   而规划只允许 ≤190eRPM) ⇒ 冲过去 60~90° ⇒ 反向再来一次 ⇒ 在
                   0~105° 之间来回摆几秒, 每次都靠耗尽动能才停。
                   原理上: 越过目标时"正确速度"就是 0(或反向的很小值), 没有任何
                   理由保留上一个方向的命令速度 ⇒ 直接清 0, 下一拍从 0 重新向
                   新方向规划。方向突变 = 一步刹车(jerk 大但只是把电流从正拽到
                   负, 不会造成机械冲击/撞限位)。 */
                if ((err > 0.0f && s_pos_v_cmd < 0.0f) ||
                    (err < 0.0f && s_pos_v_cmd > 0.0f)) {
                    s_pos_v_cmd = 0.0f;
                    s_pos_a_cmd = 0.0f;
                }

                /* ①②③⑤⑥⑦: v_cmd 向 v_tgt 平滑逼近(限加速度 + 限 jerk) */
                {
                    float dv     = v_tgt - s_pos_v_cmd;
                    float a_need = dv / dt_s;
                    float a_max  = (dv > 0.0f) ? POS_ACC_ERPM_S : POS_DEC_ERPM_S;

                    if (a_need >  a_max) a_need =  a_max;
                    if (a_need < -a_max) a_need = -a_max;

                    float da     = a_need - s_pos_a_cmd;
                    float da_max = POS_JERK_ERPM_S2 * dt_s;
                    if (da >  da_max) da =  da_max;
                    if (da < -da_max) da = -da_max;

                    s_pos_a_cmd += da;
                    s_pos_v_cmd += s_pos_a_cmd * dt_s;
                    /* 不许冲过目标速度(否则会在目标速度上下反复) */
                    if ((dv > 0.0f && s_pos_v_cmd > v_tgt) ||
                        (dv < 0.0f && s_pos_v_cmd < v_tgt)) {
                        s_pos_v_cmd = v_tgt;
                        s_pos_a_cmd = 0.0f;
                    }
                }

                /* ★★ 2026-10-11n 滑动摩擦前馈(关键结构性修正):
                   本机**滑动摩擦 ≈1.18A**(实测破静摩擦 1.15~1.9A, 而 1A ≈ 10000°/s²)。
                   原来环路只有“速度环 ±Kv(v_cmd−v) + 堵转积分”:
                     · 静止时速度环只给 0.008×100 = **0.8A < 摩擦** ⇒ 根本起不动;
                       只能等积分长到 1.3A(要 450ms) 才能起步, 一动起来积分又
                       被清零 ⇒ 驱动立刻降回 0.8A < 摩擦 ⇒ 又停 —— 于是变成
                       “一下一下跳”, 且每次跳都由积分/破黏脉冲的能量决定, 不可控。
                   现在用一个**常值前馈**(误差方向, |err|≥5° 时满 1.25A)把摩擦补上:
                     iq = 1.25·sat(err/5°) + 0.008·(v_cmd−v)
                     · 静止: 1.25A > 1.18A ⇒ 真的能起步(加速度≈700°/s², 很慢);
                     · 加速到 v≈100~150eRPM 时前馈刚好被速度环抵消 ⇒ **自限速**
                       在这个区间 —— 而实测“齿槽能擒住的极限”就是 ~130eRPM;
                     · 误差变小 ⇒ v_cmd=14√d 降下来 ⇒ 速度环给反向力 ⇒ 减速;
                     · 真正的刹车仍可到 2.5A(限幅分档不变)。 */
                if (s_tm_active) {
                    /* ★★ 2026-10-11am 轨迹: 直接用模型前馈给出的电流
                       (2026-10-11ao: 摩擦前馈按速度成型 + 位置微调 + 阻尼,
                       见 POS_TM_FRIC_STATIC_A / POS_TM_DAMP_A_PER_DEG_S),
                       不走速度环 —— 本机这个速度段的测速全是毛刺。 */
                    iq_drive = s_tm_iq;
                } else {
                    float iq_ff = POS_FF_FRIC_A * (err / POS_FF_RAMP_DEG);
                    if (iq_ff >  POS_FF_FRIC_A) iq_ff =  POS_FF_FRIC_A;
                    if (iq_ff < -POS_FF_FRIC_A) iq_ff = -POS_FF_FRIC_A;
                    iq_drive = iq_ff + POS_KV_A_PER_ERPM * (s_pos_v_cmd - v);
                }
                {
                    float iq_lim = s_tm_active ? POS_DAMP_MAX_A : POS_IQ_RUN_A;
                    if (!s_tm_active &&
                        ((v > 0.0f && iq_drive < 0.0f) ||
                         (v < 0.0f && iq_drive > 0.0f))) {
                        iq_lim = POS_DAMP_MAX_A;
                    }
                    if (iq_drive >  iq_lim) iq_drive =  iq_lim;
                    if (iq_drive < -iq_lim) iq_drive = -iq_lim;
                }
                /* ★★ 2026-10-11w 近目标温柔档(见 POS_SOFT_ZONE_DEG 注释):
                   位置分辨率只有 15.5°, 而 2.5A 在 35ms 内就能把转子撺过 15.5°
                   ⇒ 近目标用满力 = 看不见的增益雪崩。这里把电流限到"刚好过破黏",
                   让它一次只走一个齿槽(末速 ~195°/s = 齿槽能擒住的 130eRPM)。 */
                if (!s_pos_flying && !s_tm_active && fabsf(err) < POS_SOFT_ZONE_DEG) {
                    if (flying_fast && fabsf(err) < POS_SOFT_BRAKE_DEG) {
                        /* ★★ 2026-10-11aj 最后一段**真刹车**(见 POS_DIR_RUN_MIN):
                           幅值按速度估计(自限: 转子一慢下来它就自己消失, 不会
                           把转子反过来推), 方向用 hall.dir(离散可靠)。
                           目标: 把“冲过齿槽再被推回来”改成“停在齿槽沙里”。 */
                        float mag = POS_KV_A_PER_ERPM * fabsf(s_pos_erpm_filt);
                        if (mag > POS_DAMP_MAX_A) mag = POS_DAMP_MAX_A;
                        iq_drive = ((int8_t)foc->hall.dir >= 0) ? -mag : mag;
                    } else {
                        /* 慢: 限到 POS_SOFT_HOLD_A(0.85A) < 破黏 1.15A ⇒ 环路
                           自己拽不动转子, 不可能自激; 起步交给爬行脉冲。 */
                        if (iq_drive >  POS_SOFT_HOLD_A) iq_drive =  POS_SOFT_HOLD_A;
                        if (iq_drive < -POS_SOFT_HOLD_A) iq_drive = -POS_SOFT_HOLD_A;
                    }
                }

                /* ★★ 2026-10-11j 温柔脱困: 近目标 + 基本没动 ⇒ 撤掉速度环驱动,
                   只靠积分慢慢顶(见 POS_GENTLE_ZONE_DEG 注释) */
                if (!s_tm_active &&
                    fabsf(err) < POS_GENTLE_ZONE_DEG &&
                    fabsf(v) < POS_INTEG_GATE_ERPM) {
                    iq_drive = 0.0f;
                }

                /* ★★ 2026-10-11x/y 近目标爬行(见 POS_SOFT_ON_DEG / POS_SOFT_TRAVEL_DEG
                   注释): 取代 10-11s 的"掰一格" —— 它的条件(since_edge>400ms)在
                   扇区边界抖动时永远不成立。
                   退出条件(2026-10-11y 关键修正): **按"推了多少位移"退, 不按时间/误差退**。 */
                {
                    /* ★★ 2026-10-11aa: "认输"不再是永久的。
                       实测(10-11y/z 日志) `t=42867..45847 Pos=195.47 err=-15.47
                       Iqref=-0.00 dte 1500→4481` —— 认输后环路**永久静默**,
                       一个扇区的静差就永远留在那里(而且日志里再也看不到任何
                       CREEP/GIVE UP, 完全无从判断)。现在认输后只安静
                       POS_SOFT_GIVE_RETRY_TICKS, 再从最小电流重新爬一轮。 */
                    if (s_pos_hop_give && s_pos_soft_end_tick != 0U &&
                        (foc->tick - s_pos_soft_end_tick) > POS_SOFT_GIVE_RETRY_TICKS) {
                        s_pos_hop_give = 0U;
                        s_pos_hop_cnt  = 0U;
                        LOGD("[POS] CREEP retry after give-up (err=%dmdeg)\r\n",
                             (int)(err * 1000.0f));
                    }
                    if (s_pos_soft_on) {
                        float travel = (pos_now_deg - s_pos_soft_start_deg)
                                       * (float)s_pos_soft_dir;
                        /* ★ 2026-10-11ah 脉宽与电流成反比(近似"等冲量"): 电流
                           上爬到 2.0A 时 80ms 的行程会从 4° 涨到 30°(≈两格) ——
                           "推一下、冲两格、再推"就是这么来的。 */
                        float amp0 = POS_SOFT_IQ_A + POS_SOFT_STEP_A * (float)s_pos_hop_cnt;
                        uint32_t pulse_max = POS_SOFT_PUSH_TICKS;
                        if (amp0 > POS_SOFT_IQ_A) {
                            pulse_max = (uint32_t)((float)POS_SOFT_PUSH_TICKS *
                                                   (POS_SOFT_IQ_A / amp0));
                        }
                        if (pulse_max < 400U) pulse_max = 400U;   /* 至少 20ms */
                        if (fabsf(err) < POS_SOFT_OFF_DEG ||
                            travel > POS_SOFT_TRAVEL_DEG ||
                            (foc->tick - s_pos_soft_tick) > pulse_max) {
                            s_pos_soft_on       = 0U;
                            s_pos_soft_end_tick = foc->tick;
                            /* ★ 10-11z/aa: 结算本次推动 —— "到底有没有真的动"由
                               **霍尔边沿**裁决(位置只能数到半个扇区, 而边沿是
                               物理事件): 推动期间出现过任何一条被接受的边沿
                               ⇒ 转子真的挪过一格 ⇒ 配额清零; 一条都没有 ⇒
                               齿槽太深/读数是外推虚值 ⇒ 失败次数 +1、电流上爬。 */
                            if (foc->hall.edge_tick != s_pos_soft_etick0 ||
                                foc->angle.sect_run  != s_pos_soft_sect0) {
                                s_pos_hop_cnt = 0U;   /* 动了 ⇒ 配额清零 */
                            } else {
                                if (s_pos_hop_cnt < 250U) s_pos_hop_cnt++;
                                if (s_pos_hop_cnt > POS_HOP_MAX &&
                                    !s_pos_hop_give) {
                                    s_pos_hop_give = 1U;
                                    LOGW("[POS] CREEP give up: %u x push at err=%dmdeg with NO hall edge (even %dmA) -> quiet %ums, then retry.\r\n",
                                         (unsigned)POS_HOP_MAX, (int)(err * 1000.0f),
                                         (int)(POS_SOFT_IQ_MAX_A * 1000.0f),
                                         (unsigned)(POS_SOFT_GIVE_RETRY_TICKS / FOC_TICKS_PER_MS));
                                }
                            }
                        }
                    } else if (!s_tm_active && !s_pos_hop_give && !s_pos_flying &&
                               (s_pos_soft_end_tick == 0U ||
                                (foc->tick - s_pos_soft_end_tick) > POS_SOFT_RETRY_TICKS) &&
                               (foc->tick - foc->hall.edge_tick) > POS_SOFT_QUIET_TICKS &&
                               fabsf(err) >= POS_SOFT_ON_DEG &&
                               fabsf(err) <  POS_SOFT_ZONE_DEG) {
                        s_pos_soft_on        = 1U;
                        s_pos_soft_dir       = (err > 0.0f) ? 1 : -1;
                        s_pos_soft_tick      = foc->tick;
                        s_pos_soft_start_deg = pos_now_deg;
                        s_pos_soft_sect0     = foc->angle.sect_run;
                        s_pos_soft_etick0    = foc->hall.edge_tick;
                        LOGD("[POS] CREEP(%u): %dmdeg off, push %dmA\r\n",
                             (unsigned)s_pos_hop_cnt, (int)(err * 1000.0f),
                             (int)((POS_SOFT_IQ_A + POS_SOFT_STEP_A
                                    * (float)s_pos_hop_cnt) * 1000.0f));
                    }
                    if (s_pos_soft_on) {
                        /* 电流按"连续失败次数"分档上爬: 1.30 / 1.40 / ... / 上限 2.00A
                           (实测各齿槽破黏门槛在 1.15~1.6A 之间变化)。
                           因为退出按位移算, 电流大只会走得更快, 不会推得更远。 */
                        float amp = POS_SOFT_IQ_A + POS_SOFT_STEP_A * (float)s_pos_hop_cnt;
                        if (amp > POS_SOFT_IQ_MAX_A) amp = POS_SOFT_IQ_MAX_A;
                        iq_drive    = (float)s_pos_soft_dir * amp;
                        s_pos_integ = 0.0f;
                    }
                }
                if (fabsf(err) < POS_HOLD_IN_DEG) {
                    s_pos_hop_cnt = 0U;   /* 到位 ⇒ 配额清零 */
                }
            }

            /* 位置积分: 只在"确实动不了"时才增长。三个条件必须同时成立:
               ① 规划器已持续要求运动 300ms(开闸, 防"换目标就靠积分冲");
               ② 滤波速度接近 0;  ③ 150ms 没有霍尔边沿(真没动)。
               正常运动时①②③至少一个不成立 ⇒ 积分冻结/按 0.1s 泄放。
               ★ 10-11w: 近目标温柔档内**冻结积分** —— 那一档已经由 1.30A 前馈
               负责"把转子从一个齿槽里挤出去", 再加上积分(≤0.8A)就变成 2.1A,
               又把"看不见的增益雪崩"带回来了。 */
            if (!s_pos_flying && fabsf(err) < POS_SOFT_ZONE_DEG) {
                s_pos_integ = 0.0f;
            }
            if (hop == 0U && s_pos_arm_tick != 0U &&
                (foc->tick - s_pos_arm_tick) > POS_INTEG_ARM_TICKS &&
                fabsf(v) < POS_INTEG_GATE_ERPM &&
                (foc->tick - foc->hall.edge_tick) > POS_INTEG_STALL_TICKS) {
                float pre = iq_drive + s_pos_integ;
                if (!((pre >  POS_IQ_CAP_A && err > 0.0f) ||
                      (pre < -POS_IQ_CAP_A && err < 0.0f))) {
                    s_pos_integ += POS_KI_A_PER_DEG_S * err * dt_s;
                    if (s_pos_integ >  POS_INTEG_MAX_A) s_pos_integ =  POS_INTEG_MAX_A;
                    if (s_pos_integ < -POS_INTEG_MAX_A) s_pos_integ = -POS_INTEG_MAX_A;
                }
            } else if (fabsf(v) >= POS_INTEG_GATE_ERPM) {
                /* ★★ 2026-10-11i: 转子一旦真动起来, 积分的任务(破齿槽)就完成了,
                   必须**立即清零**。原来只按 τ=0.1s 衰减 ⇒ 脱困后那 1.2A 会:
                   ① 和驱动相加, 使总电流回到 2.5A 继续猛推(实测脱困后 vsp 冲到
                      ±500eRPM, 行程 40~50°);
                   ② 刹车时把反向 2.5A 吃掉一半(-2.5+1.2 = -1.3A) ⇒ 刹车距离从
                      12° 变成 24° ⇒ 飞出去停不下来。
                   清零只是一次"电流下降", 不会造成冲击；下次卡住它会重新长回来。 */
                s_pos_integ = 0.0f;
            } else {
                s_pos_integ *= (1.0f - dt_s / 0.10f);
            }

            iq_target = iq_drive + s_pos_integ;

            /* ★★ 2026-10-11ap: 轨迹激活期间**跳过**下面全部"实测速度驱动"的
               旁路逻辑(脱困刹车 / 超速保险 / 破黏脉冲 / 分档限流) ——
               它们全部依赖 vsp, 而本机这个速度段的 vsp 是毛刺。
               实测(`8` = 360°/1s) 中段 `Iqref` 在 **±2.50A 之间打摆**、
               位置读数在 299↔314↔320 之间来回: 就是"超速保险"
               (`s_pos_flying && |vsp|>250eRPM ⇒ 满刹车`) 在按**假速度**砸电流
               —— 而转子当时明明还在规划后面(tv=+36°)。轨迹律自己有完整
               限幅(驱动 ≤POS_TM_IQ_DRIVE_MAX_A, 刹车 ≤POS_DAMP_MAX_A),
               这里直接跳过 ⇒ "规划 = 唯一权威"。 */
            if (!s_tm_active) {
            /* ---- 堵转破黏脉冲 ----
               ⚠ 原版只把"上限"抬到 2.5A —— 实测那是**空操作**: 卡住时环路自己
               只出 -1.32A(或更糟的 -0.01A), 本来就低于 1.8A 的原上限, 抬上限
               根本不多给力; 日志里 STICTION kick 打了但 Iqref 一点没变。
               现在: 脉冲期间**强制**按误差方向给定 POS_KICK_A(绕过速度环+积分)。
               ★★ 2026-10-11b: 脉冲 200ms→60ms, 并且**一见霍尔边沿立刻收手**
               (see s_pos_kick_edge_tick)。原因(2026-10-11 实测): 200ms/2.5A 对
               这个很轻的转子 = ~5000°/s², 200ms 里跑 100° —— 从 195.47° 卡点
               直接飛回 90°, 而 90° 又是另一个齿槽 ⇒ 环路在 90° 又把转子推到 195°
               ⇒ **90↔207 永动极限环**(日志里连打 7 次破黏)。现在脉冲只负责
               "把齿槽掰开", 一有边沿就松手, 由速度环接管减速/定位。 */
            {
                uint32_t since_edge = foc->tick - foc->hall.edge_tick;
                uint8_t  kicking = 0U;

                if (s_pos_kick_end_tick != 0U && foc->tick < s_pos_kick_end_tick &&
                    foc->hall.edge_tick == s_pos_kick_edge_tick &&
                    fabsf(s_pos_erpm_filt) < POS_KICK_EXIT_ERPM) {
                    kicking = 1U;                      /* 脉冲进行中、还没动、速度还小 */
                } else if (err_run > POS_KICK_STALL_TICKS &&
                           since_edge > POS_KICK_STALL_TICKS &&
                           fabsf(err) > POS_KICK_MIN_ERR_DEG &&
                           !s_pos_blocked_hard &&
                           (s_pos_kick_next_tick == 0U || foc->tick >= s_pos_kick_next_tick)) {
                    /* ★10-11l: 先结算上一次脉冲有没有效果(有没有出现过霍尔边沿) */
                    if (s_pos_kick_edge_tick != 0U &&
                        foc->hall.edge_tick == s_pos_kick_edge_tick) {
                        if (s_pos_kick_fail < 255U) s_pos_kick_fail++;
                    } else {
                        s_pos_kick_fail = 0U;
                    }
                    if (s_pos_kick_fail >= POS_KICK_MAX_FAIL) {
                        /* 连续多次全力脉冲 + 完全无霍尔边沿 ⇒ 机构推不动。
                           静默 POS_BLOCK_RETRY_TICKS 后由上面的看门狗自动清零重试;
                           按数字键/换目标也会立刻清零。 */
                        if (s_pos_blocked_hard == 0U) {
                            s_pos_blocked_hard = 1U;
                            s_pos_block_tick   = foc->tick;
                            LOGW("[POS] BLOCKED: %u kicks x %dmA produced NO hall edge (err=%dmdeg, since_edge=%lums).\r\n",
                                 (unsigned)s_pos_kick_fail, (int)(POS_KICK_A * 1000.0f),
                                 (int)(err * 1000.0f),
                                 (unsigned long)(since_edge / FOC_TICKS_PER_MS));
                            LOGW("[POS] -> torque is not reaching the rotor (mechanism jammed/loaded, or commutation angle wrong).\r\n");
                            LOGW("[POS] -> hold %us then retry automatically (or press a digit key / 'r').\r\n",
                                 (unsigned)(POS_BLOCK_RETRY_TICKS / FOC_TICKS_PER_S));
                        }
                    } else {
                        s_pos_kick_end_tick  = foc->tick + POS_KICK_TICKS;
                        s_pos_kick_next_tick = s_pos_kick_end_tick + POS_KICK_COOLDOWN_TICKS;
                        s_pos_kick_edge_tick = foc->hall.edge_tick;
                        s_pos_kick_cnt++;
                        kicking = 1U;
                        /* ★10-11k: 脉冲是"干净的一下" —— 位置积分清零(不叠加),
                           并预置电流环积分让脉冲 1ms 内就达到目标电流 */
                        s_pos_integ = 0.0f;
                        CurrentLoop_SetQInteg(&foc->current_loop,
                                              ((err > 0.0f) ? POS_KICK_A : -POS_KICK_A)
                                              * (float)foc->torque_dir * POS_FF_DUTY_PER_A);
                        LOGW("[POS] STICTION kick #%u: %dmA for %ums (err=%dmdeg, stalled %lums)\r\n",
                             (unsigned)s_pos_kick_cnt, (int)(POS_KICK_A * 1000.0f),
                             (unsigned)(POS_KICK_TICKS / FOC_TICKS_PER_MS),
                             (int)(err * 1000.0f), (unsigned long)(since_edge / FOC_TICKS_PER_MS));
                    }
                }

                if (s_pos_brake_end != 0U && foc->tick < s_pos_brake_end && foc->hall.dir != 0) {
                    /* 刚脱困: 强制全刹车(方向与刚走的方向相反), 停在下一个齿槽 */
                    iq_target = -(float)foc->hall.dir * POS_DAMP_MAX_A;
                } else if (s_pos_flying && fabsf(s_pos_erpm_filt) > POS_OVERSPEED_ERPM) {
                    /* ★10-11m 超速保险(最后一道): 无论规划器怎么说, 只要速度
                       真的冲上去了就闭眼满刹车。
                       ★★ 2026-10-11w 必须加 `s_pos_flying`: 实测近目标处位置读数
                       跳一个齿槽就能让 vsp 假报到 500~600eRPM ⇒ 超速保险每次
                       都被假尖刺触发、砸 2.5A(那是"近目标持续摆动"的主力之一)。
                       而真的跑飞一定会持续跨扇区 ⇒ s_pos_flying=1, 保护依然有效。 */
                    iq_target = (s_pos_erpm_filt > 0.0f) ? -POS_DAMP_MAX_A
                                                         :  POS_DAMP_MAX_A;
                } else if (kicking) {
                    iq_target = (err > 0.0f) ? POS_KICK_A : -POS_KICK_A;
                } else {
                    /* ★10-11l: 已判定机构推不动(连续全力脉冲都无霍尔边沿)
                       ⇒ 完全撤力, 不再白烧电流/不再刷屏 */
                    /* ★★ 2026-10-11aa: 只在"没有温和爬行"时才撤力。
                       原来这条把爬行的输出也一起清零(爬行块在前面已经把 iq_drive
                       写好了) ⇒ 一旦判定"机构推不动", 环路就**永久**一点力都不出,
                       连一个齿槽的静差都修不了。爬行本身是限幅的(≤2.0A、单次
                       ≤600ms、按位移退出), 让它继续工作; 被这条挡住的只是
                       2.0A 冲量脉冲。 */
                    if (s_pos_blocked_hard && !s_pos_soft_on) {
                        iq_target   = 0.0f;
                        s_pos_integ = 0.0f;
                    }
                    /* ★ 10-11k 抖动抑制: 近目标且误差符号刚翻过 ⇒ 撤掉一切电流
                       (位置读数分辨率只有半个扇区, 此时驱动就是自激振动的源)
                       ★★ 2026-10-11m 关键修正: 必须加 `|v| < 40`! 否则会变成
                       "转子高速穿过目标 → 误差翻号 → 撤力 → 惯性冲过去 30° →
                       150ms 后满力反推 → 再穿过来" = 大摆继电器环。实测
                       `t=23879 Pos=74.24 err=+15.8 vsp=-37 Iqref=0.00` 就是它。
                       只有"已经基本停住"时才需要这个去抖。 */
                    if (fabsf(err) < POS_HOLD_BAND_DEG &&
                        fabsf(v) < POS_ARRIVE_V_ERPM &&
                        s_pos_err_flip_tick != 0U &&
                        (foc->tick - s_pos_err_flip_tick) < POS_ERR_HYST_TICKS) {
                        iq_target   = 0.0f;
                        s_pos_integ = 0.0f;
                    }
                    /* ★ 10-11k "半个扇区内卡住" ⇒ 静默接受(见 POS_ACCEPT_BAND_DEG) */
                    {   float acc_band = POS_ACCEPT_BAND_DEG;
                        /* ★ 2026-10-25 精度模式: 同样要跟着 arrive_tol 缩,
                           否则 3.34° < 8° ⇒ 永远被"静默接受", E 键白按。 */
                        if (foc->position_loop.arrive_tol_deg < acc_band) {
                            acc_band = foc->position_loop.arrive_tol_deg;
                        }
                        if (fabsf(err) < acc_band &&
                            (foc->tick - foc->hall.edge_tick) > POS_INTEG_STALL_TICKS) {
                            iq_target   = 0.0f;
                            s_pos_integ = 0.0f;
                        }
                    }
                    /* ★★ 2026-10-11i 总输出按状态分档限幅:
                       ① |v|<40(基本没动) ⇒ 允许 2.5A —— 这是掰开齿槽的**唯一**手段;
                       ② 在动 & 电流与运动**同向**(驱动) ⇒ 只给 POS_IQ_RUN_A(1.6A),
                          不让它"脱困后一路加速冲过头";
                       ③ 在动 & 电流反向(刹车) ⇒ 允许 2.5A, 保证刹得住。 */
                    float iq_lim = POS_IQ_CAP_A;
                    if (fabsf(v) >= POS_INTEG_GATE_ERPM &&
                        ((v > 0.0f && iq_target > 0.0f) ||
                         (v < 0.0f && iq_target < 0.0f))) {
                        iq_lim = POS_IQ_RUN_A;
                    }
                    if (iq_target >  iq_lim) iq_target =  iq_lim;
                    if (iq_target < -iq_lim) iq_target = -iq_lim;
                }
            }
            }   /* ← 2026-10-11ap: 关闭"轨迹期间跳过旁路逻辑" */

    return iq_target;
}

/* --------------------------------------------------------------------------
 * ⑤ 出力决策
 * --------------------------------------------------------------------------
 *  ★★ 2026-12-06 (P1) 这里原来是三路 if/else 链, 而"能不能给力"由 6 个散落的布尔
 *     标志临时拼出来(hard-coded 优先级藏在 else-if 的顺序里)。历史 bug 里的
 *     "夹缝"就是这么来的: 两个标志的门限一旦不一致, 就有一段误差区间谁也
 *     不管(实测 4~8° 不静音、6~13° 无限期硬开关)。
 *     现在先把优先级显式写成一个枚举 s_pos_sub, 再按它 switch ——
 *     问"这一拍该不该出力"只有一个地方可看, 日志里也能直接读到 ps=N。
 *
 *     优先级(与历史行为完全一致, 后面的覆盖前面的):
 *       APPROACH(普通律) → TRACK(轨迹) → ARRIVED(容差内且不快) → SETTLE(撤力)
 * -------------------------------------------------------------------------- */
static float FOC_PosForceLaw(FOC_Control_t *foc, float err, float v,
                             uint8_t flying_fast, float pos_now_deg,
                             float dt_s, uint32_t err_run)
{
    uint8_t mi = foc->config.motor_id;
    float iq_target = 0.0f;

    s_pos_sub = FOC_POSSUB_APPROACH;
    if (s_tm_active != 0U) {
        s_pos_sub = FOC_POSSUB_TRACK;
    }
    if ((fabsf(err) < foc->position_loop.arrive_tol_deg) &&
        (fabsf(v) < POS_ARRIVE_V_ERPM)) {
        s_pos_sub = FOC_POSSUB_ARRIVED;
    }
    if ((s_tm_active == 0U) &&
        (s_pos_hold || s_pos_settling || s_pos_frozen)) {
        s_pos_sub = FOC_POSSUB_SETTLE;
    }

    switch (s_pos_sub) {
    case FOC_POSSUB_SETTLE: {      /* 撤力: 到位死区 / 松手静默 / 读数冻结 */
        /* ★★ 2026-10-11ap: 轨迹激活期间这几条全部让位 —— 它们靠读数/测速
           判"停没停", 而本机这两样在运动中都不可信; 实测 `8` 中段就是被
           它们抢走控制权后在 ±2.5A 打摆。 */
        /* ① 已停在目标齿槽里(hl) 或 ② 刚跨过一条近目标边界(sl, settle):
           一律**完全撤力**(靠齿槽本身保持), 并且不再理会任何速度估计 ——
           这个区间里它们全是尖刺, 一理就自激(含"换向时带旧符号"那一种)。 */
        iq_target = 0.0f;
        s_pos_integ = 0.0f;
        s_pos_v_cmd = 0.0f;
        s_pos_a_cmd = 0.0f;
        s_pos_kick_end_tick  = 0U;
        s_pos_kick_next_tick = 0U;
        break;
    }
    case FOC_POSSUB_ARRIVED: {     /* 容差内且已不快: 撤力 + 清规划器 */
        /* 到位(且在容差内已经不快了): 撤力矩 + 清零积分 */
        iq_target = 0.0f;
        s_pos_integ = 0.0f;   /* ★10-11k: 到位就是"放手", 积分直接清零(原来只泄放) */
        /* 到位即清脉冲与规划器: 下次移动可从零开始 */
        s_pos_kick_end_tick  = 0U;
        s_pos_kick_next_tick = 0U;
        s_pos_arm_tick       = 0U;
        s_pos_v_cmd = 0.0f;
        s_pos_a_cmd = 0.0f;
        break;
    }
    default: {                     /* TRACK(轨迹) / APPROACH(普通律): 出力 */
        iq_target = FOC_PosApproachLaw(foc, err, v, flying_fast,
                                       pos_now_deg, dt_s, err_run);
        break;
    }
    }

    /* ★★ 2026-10-11ab 近目标"驱动电流"硬限 —— **本轮抖动的直接主因**:
       实测(10-11aa 日志) `t=50715 Pos=163.52 err=16.48 Iqref=+2.50 vsp=-236`
       —— 转子在 16° 外用 2.5A 往回推: 净 1.32A ⇒ 13200°/s² ⇒ 到目标时速度
       660°/s, **远超齿槽能擒住的 195°/s** ⇒ 冲过目标 1~2 个齿槽、再被反碰
       ⇒ `156↔195` 的持续摆动(用户: "4 还是抖动")。
       而 2.5A 会出现, 是因为位置环把 `v` 强制当 0(没在飞) ⇒ 判不出
       "这是驱动还是刹车" ⇒ 走了驱动档 2.5A(见上面 v 的注释)。
       物理规律: 近目标要"刚好过破黏"就够 —— 距离 d 越大所需的净加速度
       越小(a = v_cap²/2d), 所以 **任何 d 下 1.30A 都刚好**:
         d=15.5° ⇒ 1.30A ⇒ 末速 195°/s ✓ ; d=31° ⇒ 1.24A ✓
       于是:
         · 转子**停着**(≥400ms 无边沿) ⇒ 允许到 POS_SOFT_IQ_MAX_A(1.6A,
           破黏最深的一格) —— 这是唯一能让它离开齿槽的手段;
         · 转子**一动** ⇒ 驱动方向一律 ≤1.30A(再大只会积累冲过目标的动能);
         · 电流**反着**运动方向(真刹车) ⇒ 仍可到 2.5A。
       这条放在最后(压过阻尼/脉冲/脱困刹车/积分), 保证近目标不会"越推越摆"。 */
    if (!s_tm_active && fabsf(err) < POS_SOFT_ZONE_DEG && !s_pos_flying) {
        uint8_t quiet   = ((foc->tick - foc->hall.edge_tick) > POS_SOFT_QUIET_TICKS)
                          ? 1U : 0U;
        uint8_t braking = ((fabsf(v) >= POS_CAPTURE_ERPM) &&
                           ((v > 0.0f && iq_target < 0.0f) ||
                            (v < 0.0f && iq_target > 0.0f))) ? 1U : 0U;
        float   lim     = quiet ? POS_SOFT_IQ_MAX_A : POS_SOFT_IQ_A;
        if (braking) lim = POS_DAMP_MAX_A;
        if (iq_target >  lim) iq_target =  lim;
        if (iq_target < -lim) iq_target = -lim;
    }

    /* ⑦b 普通律 / CREEP 的"越过目标即刹车" -------------------------------------
       与轨迹律 ⑦ 是**同一套判据和同一条电流曲线**(FOC_OvershootBrakeA), 只是这里
       没有 s_tm_sgn, 用 err 与 v 的符号关系判断:
         · err*v < 0            ⇒ 转子在**背离**目标跑(= 已经越过目标还带着速)
         · |err| 1.5~15 deg     ⇒ 不是齿槽平衡点残差, 也不接管"卡住/换目标"工况
         · |v| > 100eRPM        ⇒ 正常 CREEP(~130eRPM)永不触发, 只有破黏滑出去
                                   (200~400eRPM)才刹
       为什么普通律也需要: 定时轨迹在 err 还有十几度时 giveup(250ms 无进展)之后
       就交给 CREEP, 而 CREEP 最大能出 POS_SOFT_IQ_MAX_A(1.60A), 一破黏就滑过
       1.5 个齿 —— 实测 fw 2026-12-06j 的 135->270: 轨迹结束后一口气滑 40deg,
       冲过目标 23.63deg。⑦ 只覆盖定时轨迹, 这一段一直在裸奔。
       ⚠ 只接管 APPROACH 子状态: TRACK 由轨迹律 ⑦ 负责(用 s_tm_sgn 判方向, 更准);
         ARRIVED / SETTLE 是**故意撤力**(PWM 关断)的状态, 不许在这里重新给力矩
         —— 它们要求 |v| < POS_ARRIVE_V_ERPM(40eRPM), 与这里的 >100eRPM 本来
         就互斥, 但显式写出来更不容易被后人改坏。 */
    if ((s_pos_sub == FOC_POSSUB_APPROACH) && ((err * v) < 0.0f) &&
        (fabsf(err) > POS_OVERSHOOT_BRAKE_MIN_DEG) &&
        (fabsf(err) < POS_OVERSHOOT_BRAKE_MAX_DEG) &&
        (fabsf(v)   > POS_OVERSHOOT_BRAKE_MIN_ERPM)) {
        if (foc->tick >= s_pos_tail_brake_end) {
            s_pos_tail_brake_end = foc->tick + POS_TM_TAIL_BRAKE_TICKS;
        }
        if (foc->tick < s_pos_tail_brake_end) {
            float br = FOC_OvershootBrakeA();

            iq_target = (err > 0.0f) ? br : -br;
            if ((s_pos_tail_log & 0x04U) == 0U) {
                s_pos_tail_log |= 0x04U;
                LOGD("[POS] overshoot brake %dmA: err=%dmdeg v=%derpm\r\n",
                     (int)(br * 1000.0f), (int)(err * 1000.0f), (int)v);
            }
        }
    }

    return iq_target;
}

/* --------------------------------------------------------------------------
 * ⑥ 输出: 兜底钳位 + 电流环积分预置 + 写指令
 * -------------------------------------------------------------------------- */
static void FOC_PosOutput(FOC_Control_t *foc, float iq_target)
{
    uint8_t mi = foc->config.motor_id;

    /* 指令兜底 + 大阶跃预置积分 + 下发 */
    /* ★10-11k 兜底: 任何非有限/离谱的值都不许进电流环(实测日志出现过
       Iqref=-637.50 的一瞬间 ⇒ 电流环立刻饱和、相电流冲到 9.5A 过流跳闸) */
    if (!(iq_target >= -POS_IQ_CAP_A && iq_target <= POS_IQ_CAP_A)) {
        iq_target = 0.0f;
    }
    /* ★★ 2026-10-11v 见 POS_IQ_STEP_PRELOAD_A: 指令电流大阶跃 ⇒ 直接把电流环的
       q 积分预置到稳态值, 使它 1~5ms 内到位。不预置的话, 位置环想要的
       2.5A 刹车要 250ms 才出得来, 而整个暂态只有几十毫秒 = 等于没刹车。 */
    if (fabsf(iq_target - s_pos_iq_prev) > POS_IQ_STEP_PRELOAD_A) {
        CurrentLoop_SetQInteg(&foc->current_loop,
                              iq_target * (float)foc->torque_dir
                              * POS_FF_DUTY_PER_A);
    }
    s_pos_iq_prev = iq_target;
    foc->current_loop.id_ref = 0.0f;
    foc->current_loop.iq_ref = iq_target;
}

/* --------------------------------------------------------------------------
 * 位置环主调度: 只负责"谁在什么时候跑"
 * -------------------------------------------------------------------------- */
static void FOC_DoPositionLoop(FOC_Control_t *foc, float dt_s)
{
    uint8_t mi = foc->config.motor_id;
    float erpm_now;
    float pos_now_deg;
    float err;
    float v;
    uint8_t flying_fast;
    float iq_target;
    uint32_t err_run = 0U;

    /* ---- ① 输入 + 诊断(每拍必跑) ---- */
    if (FOC_PosInput_Update(foc, dt_s, &erpm_now, &pos_now_deg, &err_run) == 0U) {
        return;                 /* 探针在跑 / 已判跑飞 ⇒ 本拍结束 */
    }

    /* ★★★ cal25 位置律分频门（见 POS_LAW_DIV 的说明）
       到这里为止，下面这些**已经按控制拍频跑完了**（不能降）:
         FOC_UpdateAngle / 霍尔边沿计数 / 10ms 测速窗 / s_pos_erpm_filt /
         100ms 扇区窗 / 跑飞保护 / 堵转看门狗
       从这里开始才是"外层位置律"（带宽 3Hz）。分频后跳过的拍只跑电流环，
       foc->current_loop.iq_ref / id_ref 沿用上一拍的值。
       ⚠ 计时打点(s_law_t0 / PRE 段累加)必须放在 #if 外面 —— 它们原来只在
         分频门里执行, POS_LAW_DIV=1 时整段被编译掉 ⇒ s_law_t0 永不更新,
         [PROF] 的 LAW 会打出 DWT->CYCCNT 级别的假数据(实测 avg=844us
         max=11.7s)、PRE 恒为 0。 */
#if (POS_LAW_DIV > 1U)
    {
        if (++s_law_div < (uint8_t)POS_LAW_DIV) {
            FOC_ProfAcc(BSP_Cycle_Now() - s_pre_t0,
                        &s_pre_cyc_sum, &s_pre_cyc_max, &s_pre_cyc_cnt);
            FOC_UpdateCurrent(foc);      /* 本拍: 只更新角度 + 电流环 */
            return;
        }
        s_law_div = 0U;
        dt_s *= (float)POS_LAW_DIV;      /* 外层律的真实步长 = N 拍 */
    }
#endif
    s_law_t0 = BSP_Cycle_Now();              /* ★ 位置律开始计时(与 DIV 无关) */
    FOC_ProfAcc(s_law_t0 - s_pre_t0,
                &s_pre_cyc_sum, &s_pre_cyc_max, &s_pre_cyc_cnt);

    /* ---- 位置环律 v4 (2026-10-01): 到位完全撤力矩; 运动中 P + 限幅阻尼 + 门控积分 ----
       v1(纯 PD kp=0.025) 出不了力; v2(+积分 kp=0.06) 到位后在目标周围 ±1 个霍尔
       扇区、~3Hz 振荡; v3(低增益+强阻尼+速度门控积分) 能把目标走到了
       (`Pos=90.00 err=-0.00 arr=1`、`Pos=44.48 arr=1` 都出现过), 但**到位后
       会嗡嗡振**: 日志显示 err=0.00 而 `vsp=±250eRPM`、`Iqref` 在 ±1.7A 来回。
       原因: err≈0 ⇒ 电流全部来自阻尼项 -kd*v, 而 v 在霍尔边界抖动时是尖刺,
       乘 kd=0.006 就变成 ±1.5A 真电流 —— 把机构掘起(交叉堆掘/爬行),
       偏偏位置反馈对扇区内的掘动又"看不见"(adv 被限幅) ⇒ 自激嗡嗡。
       v4: ① 到位(|err|<容差) 时 **完全撤力矩**(靠静摩擦保持, 不发热, 也不会
       自激); ② 运动中阻尼项限幅 ±0.7A, 不让测速尖刺直接变成大电流。
       v4 的关键还有**不要让总电流饱和**: 饱和后 iq=clamp(p+d+∫) 里阻尼项被
       限幅吃掉 ⇒ 阻尼完全失去权限, 控制律退化成继电器 ⇒ 必然极限环
       (日志: Tgt=0 时 Iqref 恒 ±1.80A 来回、vsp ±700、Pos 在 ±16° 之间荡)。
       所以把 总限幅压到 1.6A、积分限幅压到 0.7A:
         卡住时 p+∫ ≤ 0.66+0.7 = 1.36A > 起动阈值 ~1.15A ⇒ 起得来;
         动起来时 p+d+∫ ≈ 0.66-0.7+0.7 = 0.66A < 阈值 ⇒ 自然减速停住。 */
    err = foc->position_loop.pos_err_deg;
    /* ★★ 2026-10-11r: 位置环用**可信速度**。50ms 净位移判定"没在动"时,
       直接把速度当 0 —— 不是丢弃, 而是不去理会它:
         ① 阻尼项 Kv×(v_cmd−v) 不再被 ±100eRPM 的假速度灌成 ±0.8A 真电流
            (这电流正是把转子从齿槽里推出去、读数跳半个扇区、误差翻号、
             再反向推的那台"发动机", 用户看到的就是"到目标后一直摆");
         ② "|v|<40" 的温柔脱困区/到位撤力/积分门控立刻能成立 ⇒ 近目标
            只剩被 0.8A 限幅的积分(0.8A < 破黏 1.15A) ⇒ 推不动 ⇒ 真的静。 */
    /* ★★ 2026-10-11ab: 上面这条把 v 当 0 的做法近目标“过火”了 ——
       实测(10-11aa 日志)转子从目标冲出去后以 **200~570eRPM** 倒滑
       (ob/vp/vsp 三路一致、`mv=1`, 即真在动), 而 `v` 被当 0 ⇒
         ① `|v|<40` 成立 ⇒ 温柔区 **把驱动清零** ⇒ 什么都不做，转子白滑 20~40°;
         ② 后面分档限幅判不出”驱动/刹车“ ⇒ 驱动给了 2.5A(见文件末尾注释)。
       改为: “200ms 内净跨过扇区(位置上确实在走) **且** 滤波速度超过齿槽能
       擒住的上限(POS_CAPTURE_ERPM=150eRPM=225°/s)” ⇒ 认为真在动。
       低速时不认(转子会被齿槽自己接住, 而且避免 10-11w 那种"把半个
       扇区的抖动乘 Kv 变成方波电流"的病)。 */
    {
        uint8_t moving = ((foc->tick - foc->hall.edge_tick) < POS_EDGE_MOVE_TICKS)
                             ? 1U : 0U;

        v = (s_pos_flying || s_pos_move || moving) ? s_pos_erpm_filt : 0.0f;
    }
    /* ★★ 2026-10-11ah 符号校正(近目标极限环的"发动机"之一):
       滤波速度(τ=12ms)**在换向瞬间**还带着旧方向的数值 —— 实测
       `Tgt=180` 时 `vsp=+205eRPM` 而 `vp=-462eRPM`(转子明明在倒着走),
       环路拿它去"刹车"就变成**顺着运动方向推** ⇒ 每换一次向就往振荡里
       灌一次能量 ⇒ ±13° 永动。瞬时估计 `erpm_now`(10ms 位置差分/边沿,
       上面已经和观测器做过同号仲裁)的方向是可靠的 ⇒ 只借它的**符号**,
       幅值仍用滤波值(平滑), 这样既不带相位滞后也不会反向出错。 */
    if (v != 0.0f && (v * erpm_now) < 0.0f) v = -v;

    /* ★★ 2026-10-11aj “真在飞”(快判据, 见 POS_DIR_RUN_MIN) */
    flying_fast = ((s_pos_dir_run >= POS_DIR_RUN_MIN) &&
                   ((foc->tick - foc->hall.edge_tick) < POS_DIR_RUN_TICKS)) ? 1U : 0U;

    /* ---- ② 轨迹心跳 ---- */
    FOC_PosTrajHeartbeat(foc, err);

    /* ---- ③ 子状态检测 ---- */
    FOC_PosGateUpdate(foc, err);

    /* ---- ④⑤ 出力决策(轨迹律 / 普通律 / 撤力) ---- */
    iq_target = FOC_PosForceLaw(foc, err, v, flying_fast, pos_now_deg, dt_s, err_run);

    /* ---- ⑥ 输出 ---- */
    FOC_PosOutput(foc, iq_target);

    /* ★ 位置律计时结束(不含 FOC_UpdateCurrent) */
    {
        uint32_t cyc = BSP_Cycle_Now() - s_law_t0;
        s_law_cyc_sum += cyc;
        s_law_cyc_cnt++;
        if (cyc > s_law_cyc_max) { s_law_cyc_max = cyc; }
    }

    /* 出到功率级(电流环 → SVPWM → TIM1) */
    FOC_UpdateCurrent(foc);
}

static void FOC_DoBrake(FOC_Control_t *foc, float dt_s)
{
    uint8_t mi = foc->config.motor_id;
    (void)foc;
    (void)dt_s;
    PWM_Output_Disable(foc->config.motor_id);
    s_pwm_on = 0;
}

static void FOC_DoFault(FOC_Control_t *foc)
{
    uint8_t mi = foc->config.motor_id;
    foc->flags.fault = 1;
    PWM_Output_Disable(foc->config.motor_id);
    s_pwm_on = 0;
}

/* =====================================================================
 * 手动开环 (o 键) —— 手上只有万用表时的主手段
 * ---------------------------------------------------------------------
 * 自动测试的问题: 一旦哪里不对就中止, 而且一步给一大截, 用户插不上手。
 * 手动模式把控制权全交给按键:
 *   o = 进入/重进,  u = 电压 +0.01,  i = 电压 -0.01,
 *   h = 电频率 +1Hz, l = -1Hz,       f = 反向,  t = 停止
 * 推荐流程:
 *   step1 保持 f=0Hz(静止), 用 u 每步 +0.01 duty 慢慢升压, 同时拿万用表量
 *         任意两相引出线之间的电压, 和日志 `[MAN] ... Vll=..V` 对比:
 *         * 两者接近 → 电压真的加到电机上了, 问题在电流采样标定;
 *         * 万用表几乎不动而 Vll 一直在涨 → 电压根本没加上(高边/自举/驱动),
 *           这同时也直接解释了"电机不转"。
 *   step2 把频率用 h 升到 3~5Hz(pp=4 → 45~75rpm), 电机应该开始转。
 * 全程纯电压开环: 不用电流环、不用霍尔、不用观测器, 只用电流幅值做软限流
 * (超 3A 就把电压打八折并向用户回报, 不中止)。
 * ===================================================================== */
static void FOC_DoManual(FOC_Control_t *foc, float i_amp)
{
    uint8_t mi = foc->config.motor_id;
    float valpha, vbeta;
    float i_abs;

    /* 角度按设定频率自行累加 */
    foc->ol_omega = 6.28318531f * foc->ol_man_hz / foc->config.pwm_freq;
    foc->ol_theta += (float)foc->ol_dir * foc->ol_omega;
    while (foc->ol_theta >= 6.28318531f) foc->ol_theta -= 6.28318531f;
    while (foc->ol_theta <  0.0f)       foc->ol_theta += 6.28318531f;
    foc->angle.theta = foc->ol_theta;

    /* 软限流 */
    if (i_amp > OL_MAN_ILIM) {
        foc->ol_man_v *= 0.8f;
        if (foc->tick - foc->ol_last_warn > (200U * FOC_TICKS_PER_MS)) {   /* 200ms 最多一条 */
            foc->ol_last_warn = foc->tick;
            LOGW("[MAN] |I|=%.2fA > %.1fA -> v down to %.4f\n",
                 i_amp, OL_MAN_ILIM, foc->ol_man_v);
        }
    }

    /* 硬保护: 持续大电流 → 关 PWM。即使 v=0 也会触发(下管击穿时的回流路径)。 */
    if (i_amp > OL_MAN_TRIP_A) {
        s_man_oc_cnt++;
        if (s_man_oc_cnt > (OL_MAN_TRIP_MS * FOC_TICKS_PER_MS)) {
            s_man_oc_cnt = 0U;
            foc->ol_man_v = 0.0f;
            LOGW("[MAN] !! %0.2fA for %ums -> PWM OFF. HW FAULT? check W-phase FET/shunt. press u to re-arm\n",
                 i_amp, (unsigned)OL_MAN_TRIP_MS);
            FOC_Control_SetFault(foc, 0x0001);
            return;
        }
    } else {
        s_man_oc_cnt = 0U;
    }
    foc->ol_v_amp = foc->ol_man_v;

    /* 矢量固定在 q 轴(vd=0, vq=v) → 施加角度 = theta+90° */
    InvPark_Transform(0.0f, foc->ol_v_amp, foc->ol_theta, &valpha, &vbeta);
    PWM_Output_SVPWM(&foc->pwm, valpha, vbeta,
                     foc->current.u, foc->current.v, foc->current.w);
    PWM_Output_Apply(&foc->pwm);
    if (!s_pwm_on) s_pwm_on_tick = foc->tick;
    s_pwm_on = 1;

    /* 统计 */
    if (foc->current.vbus > 0.1f) {
        if (foc->ol_vb_min <= 0.0f || foc->current.vbus < foc->ol_vb_min) {
            foc->ol_vb_min = foc->current.vbus;
        }
        if (foc->current.vbus > foc->ol_vb_max) {
            foc->ol_vb_max = foc->current.vbus;
        }
    }
    i_abs = fabsf(foc->current.u);
    if (fabsf(foc->current.v) > i_abs) i_abs = fabsf(foc->current.v);
    if (fabsf(foc->current.w) > i_abs) i_abs = fabsf(foc->current.w);
    if (i_abs > foc->ol_i_peak) foc->ol_i_peak = i_abs;

    /* 霍尔跳变计数: 客观证明转子有没有转 */
    if (foc->hall.state != foc->ol_hall_prev &&
        foc->hall.state >= 1U && foc->hall.state <= 6U) {
        foc->ol_hall_edges++;
        foc->ol_hall_prev = foc->hall.state;
    }
}

void FOC_Control_StartManualTest(FOC_Control_t *foc)
{
    uint8_t mi = foc->config.motor_id;
    foc->ol_active     = 1;
    foc->ol_manual     = 1;
    foc->ol_pwm_only   = 0;
    foc->ol_phase      = 0;
    foc->ol_phase_tick = 0;
    foc->ol_tick       = 0;
    foc->ol_dir        = 1;
    foc->ol_man_v      = 0.0f;      /* 电压从 0 开始, 由用户一步步加 */
    foc->ol_man_hz     = 0.0f;      /* 频率从 0 开始(静止) */
    foc->ol_theta      = 0.0f;
    foc->ol_omega      = 0.0f;
    foc->ol_v_amp      = 0.0f;
    foc->ol_total      = 0xFFFFFFFFU;   /* 不自动停, 靠 t 键 */
    foc->ol_i_peak     = 0.0f;
    foc->ol_vb_min     = 0.0f;
    foc->ol_vb_max     = 0.0f;
    foc->ol_hall_edges = 0U;
    foc->ol_hall_prev  = foc->hall.state;
    foc->ol_last_warn  = 0U;
    s_man_oc_cnt       = 0U;

    foc->flags.fault   = 0;
    foc->fault_code    = 0;
    foc->flags.enabled = 1;
    FOC_Control_SetState(foc, FOC_STATE_OPENLOOP);   /* ★ P1: 统一走 SetState */

    CurrentLoop_ResetInteg(&foc->current_loop);
    s_oc_cnt = 0;

    LOGD("[MAN] START manual open-loop. v=0 f=0. vb=%.1fV pp=%d\r\n",
         foc->current.vbus, (int)foc->config.pole_pairs);
    LOGD("[MAN] step1: f=0Hz, press 'u' step by step; put DMM across 2 motor wires,\r\n");
    LOGD("[MAN]        compare with Vll in the [MAN] log (if DMM stays ~0 while Vll grows,\r\n");
    LOGD("[MAN]        the voltage is NOT reaching the motor -> high-side / bootstrap problem)\r\n");
    LOGD("[MAN] step2: press 'h' to raise freq to 3~5Hz -> motor should spin\r\n");
}

void FOC_Control_ManualAdjust(FOC_Control_t *foc, float dv, float dhz)
{
    uint8_t mi = foc->config.motor_id;
    if (!foc->ol_active || !foc->ol_manual) {
        LOGD("[MAN] not in manual mode, press 'o' first\r\n");
        return;
    }

    foc->ol_man_v += dv;
    if (foc->ol_man_v < 0.0f)  foc->ol_man_v = 0.0f;
    if (foc->ol_man_v > 0.45f) foc->ol_man_v = 0.45f;

    /* 重设状态: 上一版被过流踢出 FAULT 后, 用户以为还在手动模式, 其实 PWM
       早被关掉 → DMM 量到 0V 却不明所以. 现在每次调节都重新进入 OPENLOOP. */
    foc->flags.fault = 0;
    foc->fault_code  = 0;
    FOC_Control_SetState(foc, FOC_STATE_OPENLOOP);   /* ★ P1: 统一走 SetState */
    s_oc_cnt = 0;

    foc->ol_man_hz += dhz;
    if (foc->ol_man_hz < 0.0f)  foc->ol_man_hz = 0.0f;
    if (foc->ol_man_hz > 30.0f) foc->ol_man_hz = 30.0f;

    /* 回到静止时把相位复位, 免得再起转时突然大跳 */
    if (foc->ol_man_hz <= 0.0f) foc->ol_theta = 0.0f;

    LOGD("[MAN] v=%.4f (Vll=%.2fV)  f=%.1fHz (%.0frpm@pp=%d)\r\n",
         foc->ol_man_v,
         1.7320508f * foc->ol_man_v * foc->current.vbus,
         foc->ol_man_hz,
         foc->ol_man_hz * 60.0f / (float)foc->config.pole_pairs,
         (int)foc->config.pole_pairs);
}

/* =====================================================================
 * 开环速度测试 (S 键) —— 单独验证"功率级 + 电机 + 供电"
 * ---------------------------------------------------------------------
 * 为什么完全不用电流环: 前几版的教训 —— ALIGN 里 `Iq=+1.9A 而 vq=-0.40 顶在
 * 限幅`, 也就是"电压矢量与电流矢量几乎反向", 说明电流环的符号/相序链路上
 * 有问题; 一旦掺进电流环, 就分不清"电机不转"是功率级问题还是环路符号问题.
 * 所以本测试**只做纯电压开环**, 反馈只用电流"幅值"
 *     |I| = sqrt(2/3*(iu^2+iv^2+iw^2))  (与相序/符号完全无关)
 * 并用它做限流和慢速调节, 对 dq 符号免疫.
 *
 * 段0 (0 ~ 3.3s): 静止. 电压从 0 **线性缓慢**升到 0.06 duty(每拍只动 ~2e-6,
 *     没有任何阶跃 —— 上一版一跳变就冒出 6.75A 假尖峰, 就是阶跃引起的).
 *     电流到 2.5A 或升到顶就冻结电压, 再稳压 0.3s 求平均 →
 *         R_eq = v / |I|
 *     这就是最近几轮唯一悬而未决的量(闭环日志折算 ≈3Ω, 与实测 0.6Ω线间矛盾).
 *
 * 段1 (3.3 ~ 10s): 开环 V/f 旋转. theta 由内部斜坡 0→15Hz(电)产生,
 *     施加电压矢量固定在 q 轴, 幅值由"幅值型慢速调节器"拉到 ol_i_ref(1A)。
 *     转子被旋转电压矢量拖着走 —— 只要功率级和电机正常就会转。
 *
 * 不依赖霍尔、不依赖观测器、不依赖电流环符号; 10s 到点自动停, 或按 T 停,
 * 运行中按 F 可翻转旋转方向。
 * ===================================================================== */
static void FOC_DoOpenLoop(FOC_Control_t *foc, float dt_s)
{
    uint8_t mi = foc->config.motor_id;
    float ia, ib, i_amp;
    float valpha, vbeta;
    float i_abs;

    (void)dt_s;

    if (!foc->ol_active) {
        FOC_Control_SetState(foc, FOC_STATE_IDLE);   /* ★ P1: 统一走 SetState */
        return;
    }

    foc->ol_tick++;

    /* 电流幅值(对相序/符号免疫) */
    ia = foc->current.u;
    ib = (foc->current.u + 2.0f * foc->current.v) * 0.57735027f;
    i_amp = sqrtf(ia * ia + ib * ib);
    foc->ol_i_meas = i_amp;

    /* 只为日志填 id/iq(不做 PID) */
    Park_Transform(ia, ib, foc->ol_theta,
                   &foc->current_loop.id, &foc->current_loop.iq);

    /* 手动开环: 电压/频率全由按键给, 直接在这里做完返回 */
    if (foc->ol_manual) {
        FOC_DoManual(foc, i_amp);
        return;
    }

    switch (foc->ol_phase) {
    case 0U:    /* ---- 段0a: 三相短接放电 0.1s, 把 ALIGN 残留电流放掉 ---- */
        foc->ol_phase_tick++;
        foc->ol_v_amp = 0.0f;      /* v=0 → du=dv=dw=0.5, 三相端子短接, 电流按 L/R 衰减 */
        if (!foc->ol_pwm_only && foc->ol_phase_tick >= foc->ol_settle) {
            foc->ol_phase      = 1U;
            foc->ol_phase_tick = 0U;
        }
        break;

    case 1U:    /* ---- 段0b: 慢速线性升压 ---- */
        foc->ol_phase_tick++;
        foc->ol_v_amp = OL_DC_VMAX * (float)foc->ol_phase_tick /
                        (float)foc->ol_dc_ramp;
        if (foc->ol_phase_tick >= foc->ol_dc_ramp || i_amp >= OL_DC_I_FREEZE) {
            foc->ol_phase      = 2U;
            foc->ol_phase_tick = 0U;
            foc->ol_dc_sum_u   = 0.0f;
            foc->ol_dc_sum_v   = 0.0f;
            foc->ol_dc_sum_w   = 0.0f;
            foc->ol_dc_cnt     = 0U;
            LOGD("[OL] DC freeze: duty=%.4f |I|=%.2fA\r\n",
                 foc->ol_v_amp, i_amp);
        }
        break;

    case 2U:    /* ---- 段0c: 电压冻结, 平均 0.3s 算 R ---- */
        foc->ol_phase_tick++;
        foc->ol_dc_sum_u += foc->current.u;
        foc->ol_dc_sum_v += foc->current.v;
        foc->ol_dc_sum_w += foc->current.w;
        foc->ol_dc_cnt++;
        if (foc->ol_phase_tick >= foc->ol_dc_hold) {
            float iu_avg = 0.0f, iv_avg = 0.0f, iw_avg = 0.0f;
            float v_volts;

            if (foc->ol_dc_cnt > 0U) {
                iu_avg = foc->ol_dc_sum_u / (float)foc->ol_dc_cnt;
                iv_avg = foc->ol_dc_sum_v / (float)foc->ol_dc_cnt;
                iw_avg = foc->ol_dc_sum_w / (float)foc->ol_dc_cnt;
            }
            ia = iu_avg;
            ib = (iu_avg + 2.0f * iv_avg) * 0.57735027f;
            foc->ol_dc_amp = sqrtf(ia * ia + ib * ib);
            v_volts        = foc->ol_v_amp * foc->current.vbus;
            foc->ol_dc_vv  = v_volts;
            foc->ol_dc_r   = (foc->ol_dc_amp > 0.02f)
                             ? (v_volts / foc->ol_dc_amp) : 0.0f;
            /* θ=0 时 InvPark(0, v) 给出 dv-dw = +√3*v, 所以 V-W 两相之间
               万用表(读 PWM 平均值)应读到 √3 * ol_v_amp * vbus。 */
            LOGD("[OL] DC test: duty=%.4f vb=%.1fV -> Vph_amp=%.2fV | DMM across V-W should read %.2fV\r\n",
                 foc->ol_v_amp, foc->current.vbus, v_volts,
                 1.7320508f * v_volts);
            LOGD("[OL] DC test: |I|avg=%.2fA (iu=%.2f iv=%.2f iw=%.2f) => R_eq=%.2fohm  [real R=%.2fohm]\r\n",
                 foc->ol_dc_amp, iu_avg, iv_avg, iw_avg, foc->ol_dc_r,
                 (double)foc->config.rs_ohm);
            /* 判据按相电阻的相对倍数给(原来写死 1.5 / 0.25 是 0.52Ω 的 2.88× / 0.48×)
               ★ 2026-12-27p: 用本台电机的 rs_ohm(两台可不同型号) */
            if (foc->ol_dc_r > (foc->config.rs_ohm * 2.88f)) {
                LOGW("[OL] => R_eq >> %.2fohm: the commanded voltage is NOT reaching the motor\r\n",
                     (double)foc->config.rs_ohm);
                LOGW("[OL] => check HIGH-SIDE gate drive / bootstrap (scope HO vs phase) - not a current-sense issue\r\n");
            } else if (foc->ol_dc_r < (foc->config.rs_ohm * 0.48f)) {
                LOGW("[OL] => R_eq << %.2fohm: current reading is too SMALL (sensing gain/shunt wrong)\r\n",
                     (double)foc->config.rs_ohm);
            }
            foc->ol_phase      = 3U;
            foc->ol_phase_tick = 0U;
        }
        break;

    default:    /* ---- 段1: 开环 V/f 旋转 + 幅值型慢速调流 ---- */
        foc->ol_phase_tick++;

        /* 只用电流幅值做反馈: 与 dq 符号/相序无关, 不会跑飞。
           OL_I_REG_KI=2.5e-5 duty/(A·tick) ≈ 0.5 duty/(A·s)。 */
        foc->ol_v_amp += OL_I_REG_KI * (foc->ol_i_ref - i_amp);
        if (foc->ol_v_amp < OL_V_AMP_MIN) foc->ol_v_amp = OL_V_AMP_MIN;
        if (foc->ol_v_amp > OL_V_AMP_MAX) foc->ol_v_amp = OL_V_AMP_MAX;

        if (foc->ol_phase_tick < foc->ol_ramp) {
            foc->ol_omega = foc->ol_omega_tgt *
                            (float)foc->ol_phase_tick / (float)foc->ol_ramp;
        } else {
            foc->ol_omega = foc->ol_omega_tgt;
        }
        foc->ol_theta += (float)foc->ol_dir * foc->ol_omega;
        while (foc->ol_theta >= 6.28318531f) foc->ol_theta -= 6.28318531f;
        while (foc->ol_theta <  0.0f)       foc->ol_theta += 6.28318531f;
        break;
    }

    /* ---------- 施加电压: 纯电压开环, 完全不走电流环 ----------
       矢量固定在 q 轴(vd=0, vq=ol_v_amp), 于是施加角度 = theta+90°;
       段0 里 theta 恒为 0 → 矢量停在 90°, 转子对齐; 段1 theta 一转就拖动转子. */
    foc->angle.theta = foc->ol_theta;
    InvPark_Transform(0.0f, foc->ol_v_amp, foc->ol_theta, &valpha, &vbeta);
    PWM_Output_SVPWM(&foc->pwm, valpha, vbeta,
                     foc->current.u, foc->current.v, foc->current.w);
    PWM_Output_Apply(&foc->pwm);
    if (!s_pwm_on) s_pwm_on_tick = foc->tick;
    s_pwm_on = 1;

    /* ---------- 统计 + 安全 ---------- */
    if (foc->current.vbus > 0.1f) {
        if (foc->ol_vb_min <= 0.0f || foc->current.vbus < foc->ol_vb_min) {
            foc->ol_vb_min = foc->current.vbus;
        }
        if (foc->current.vbus > foc->ol_vb_max) {
            foc->ol_vb_max = foc->current.vbus;
        }
    }
    i_abs = fabsf(foc->current.u);
    if (fabsf(foc->current.v) > i_abs) i_abs = fabsf(foc->current.v);
    if (fabsf(foc->current.w) > i_abs) i_abs = fabsf(foc->current.w);
    if (i_abs > foc->ol_i_peak) foc->ol_i_peak = i_abs;

    /* 霍尔跳变计数: 用来客观判断转子有没有真的动。电流保持在 1A 时, 光看电流
       分不清是"拖着转子同步转"还是"转子没跟上、电流在绕组里原地打转"。 */
    if (foc->hall.state != foc->ol_hall_prev &&
        foc->hall.state >= 1U && foc->hall.state <= 6U) {
        foc->ol_hall_edges++;
        foc->ol_hall_prev = foc->hall.state;
    }

    /* 硬限流: 目标才 1A, 单相超限说明桥臂直通/短路 → 立即停.
       放电段(ph=0)不判: 那时残留的是上一个状态(ALIGN)的电流, 本来就可能在
       衰减中, 交给全局 6A 过流保护即可. */
    if (foc->ol_phase >= 1U && i_abs > OL_TRIP_A) {
        LOGW("[OL] ABORT over-current %.2fA (>%.1fA)\n", i_abs, OL_TRIP_A);
        FOC_Control_StopOpenLoopTest(foc, "overcurrent");
        return;
    }

    if (foc->ol_tick >= foc->ol_total) {
        FOC_Control_StopOpenLoopTest(foc, "timeout");
    }
}

void FOC_Control_StartOpenLoopTest(FOC_Control_t *foc, float hz,
                                   float current_A, uint32_t dur_ms)
{
    uint8_t  mi  = foc->config.motor_id;
    float    tpm = foc->config.pwm_freq / 1000.0f;   /* tick 每毫秒 */
    uint32_t n   = (uint32_t)((float)dur_ms * tpm);

    foc->ol_dc_ramp = (uint32_t)((float)OL_DC_RAMP_MS * tpm);
    foc->ol_settle  = (uint32_t)((float)OL_SETTLE_MS * tpm);
    foc->ol_dc_hold = (uint32_t)((float)OL_DC_HOLD_MS * tpm);
    foc->ol_ramp    = (uint32_t)((float)OL_ACC_RAMP_MS * tpm);
    if (foc->ol_settle == 0U)  foc->ol_settle = 1U;
    if (foc->ol_dc_ramp == 0U) foc->ol_dc_ramp = 1U;
    if (foc->ol_dc_hold == 0U) foc->ol_dc_hold = 1U;
    if (foc->ol_ramp == 0U)    foc->ol_ramp = 1U;
    /* 至少要留出段0 + 2s 的旋转时间 */
    if (n < foc->ol_settle + foc->ol_dc_ramp + foc->ol_dc_hold + 40000U) {
        n = foc->ol_settle + foc->ol_dc_ramp + foc->ol_dc_hold + 40000U;
    }

    foc->ol_active     = 1;
    foc->ol_pwm_only   = 0U;
    foc->ol_phase      = 0U;
    foc->ol_dir        = 1;
    foc->ol_tick       = 0U;
    foc->ol_phase_tick = 0U;
    foc->ol_total      = n;
    foc->ol_theta      = 0.0f;
    foc->ol_omega      = 0.0f;
    foc->ol_omega_tgt  = 2.0f * 3.14159265f * hz / foc->config.pwm_freq;
    foc->ol_v_amp      = 0.0f;
    foc->ol_i_ref      = current_A;
    foc->ol_i_meas     = 0.0f;
    foc->ol_i_peak     = 0.0f;
    foc->ol_vb_min     = 0.0f;
    foc->ol_vb_max     = 0.0f;
    foc->ol_dc_sum_u   = 0.0f;
    foc->ol_dc_sum_v   = 0.0f;
    foc->ol_dc_sum_w   = 0.0f;
    foc->ol_dc_cnt     = 0U;
    foc->ol_dc_amp     = 0.0f;
    foc->ol_dc_vv      = 0.0f;
    foc->ol_dc_r       = 0.0f;
    foc->ol_hall_edges = 0U;
    foc->ol_hall_prev  = foc->hall.state;

    /* 测试全程走纯电压开环, torque_dir 不参与; 仍记录并还原以免影响后续闭环 */
    foc->ol_saved_torque = foc->torque_dir;

    foc->flags.fault   = 0;
    foc->fault_code    = 0;
    foc->flags.enabled = 1;
    FOC_Control_SetState(foc, FOC_STATE_OPENLOOP);   /* ★ P1: 统一走 SetState */

    CurrentLoop_ResetInteg(&foc->current_loop);
    SpeedLoop_ResetInteg(&foc->speed_loop);
    s_erpm_filt = 0.0f;
    s_oc_cnt = 0;

    LOGD("[OL] START f=%.1fHz(elec) %.1frpm@pp=%d I=%.2fA dur=%ums (dc-ramp=%ums hold=%ums)\r\n",
         hz, hz * 60.0f / (float)foc->config.pole_pairs,
         (int)foc->config.pole_pairs, current_A, dur_ms,
         (uint32_t)((float)foc->ol_dc_ramp / tpm),
         (uint32_t)((float)foc->ol_dc_hold / tpm));
}

void FOC_Control_StopOpenLoopTest(FOC_Control_t *foc, const char *reason)
{
    uint8_t mi = foc->config.motor_id;
    if (!foc->ol_active) return;

    foc->ol_active = 0;
    foc->ol_manual = 0;
    foc->ol_pwm_only = 0;
    foc->current_loop.id_ref = 0.0f;
    foc->current_loop.iq_ref = 0.0f;
    foc->torque_dir = foc->ol_saved_torque;
    PWM_Output_Disable(foc->config.motor_id);
    s_pwm_on = 0;
    FOC_Control_SetState(foc, FOC_STATE_IDLE);   /* ★ P1: 统一走 SetState */

    /* 一条总结: 转了多少电角度 / 峰值电流 / 母线电压范围 / 段0 测得的电阻 /
       霍尔跳变次数. hall_edges>0 就是转子真的转过(每电周期 6 次跳变). */
    LOGD("[OL] STOP (%s) t=%.2fs theta=%.1fdeg hall_edges=%u peak|i|=%.2fA vb=[%.1f, %.1f]V R_eq=%.2fohm\r\n",
         reason,
         (float)foc->ol_tick / foc->config.pwm_freq,
         foc->ol_theta * 57.29577951f,
         foc->ol_hall_edges,
         foc->ol_i_peak, foc->ol_vb_min, foc->ol_vb_max, foc->ol_dc_r);
}

void FOC_Control_FlipOpenLoopDir(FOC_Control_t *foc)
{
    foc->ol_dir = (int8_t)(-foc->ol_dir);
    LOGD("[OL] dir -> %+d\r\n", (int)foc->ol_dir);
}

/* ---- 硬件烟测: 三相均为 50% 占空比(v=0), 不旋转, 直到按 T ----
   为什么单独做这个: 日志里在"三相同占空比(绕组短接)"状态下读到 8.75A 且还在
   涨到 17.9A —— 短接的绕组电流只能衰减, 不可能上升。所以要么是开关期间的采样
   被污染, 要么是功率级有旁路/直通。把电机三根引出线拆掉再跑这个测试:
     * |I| ≈ 0  → 采样链路 OK, 那就真的是功率级在实际导通, 查驱动/桥臂;
     * |I| 仍很大 → 与电机无关, 是采样链路(运放/ADC触发点/地)被开关噪声污染。
   注意此时 du=dv=dw=0.5 严格相等(已关掉死区补偿), 不存在人为电压差。 */
void FOC_Control_StartPwmSmokeTest(FOC_Control_t *foc)
{
    FOC_Control_StartOpenLoopTest(foc, 15.0f, 0.0f, 10000U);
    foc->ol_pwm_only = 1U;
    foc->ol_phase    = 0U;
    foc->ol_phase_tick = 0U;
    foc->ol_total    = 0xFFFFFFFFU;   /* 不自动停, 靠 T 键 */
    LOGD("[OL] PWM smoke test: du=dv=dw=0.5 (v=0) until 't'. MOTOR WIRES DISCONNECTED?\r\n");
}

/* ---- 角度更新: 调观测器算出本拍的电角度与转速 ---- */
static void FOC_UpdateAngle(FOC_Control_t *foc, float *erpm_out)
{
    float erpm;
    /* creep_suppress=1: 闭环(位置/速度/电流环)下停转时不再按1Hz开环蠕动.
       蠕动会让 theta 与转子真实角度脱开, 换相扭矩对不上 → 电机只振不转.
       停住时保持最后有效扇区角度, 转子一动霍尔边沿自会更新. */
    foc->angle.theta = AngleObserver_GetTheta(&foc->angle,
                                              &foc->hall,
                                              foc->tick,
                                              foc->config.pwm_freq,
                                              FOC_TICKS_PER_S,
                                              1.0f,
                                              1,
                                              &erpm);
    if (erpm_out != NULL) *erpm_out = erpm;
}

/* ---- 电流环 + SVPWM 输出(每拍跑, 20kHz) ---- */
/* ---- ★ 2026-10-24 到位静音判定(见 PWM_IDLE_OFF_* 的说明) ----
   返回 1 = 当前处于"已关断"。
   抽成函数的两个目的:
     ① 关断期间可以**整段跳过** Clarke/Park/PI/逆Park/SVPWM —— PWM 已经关了,
        没有电流可调, 那 8.3us 全是白花的; 重新使能时会 CurrentLoop_ResetInteg
        清积分, 不会残留旧积分。
     ② 日志改成"只置事件标志", 由主循环打印 —— 实测在中断里 LOGD
        (vsnprintf + RTT 写入) 会把那一拍从 8.3us 拉到 17us。 */
static uint8_t FOC_PwmIdleEval(FOC_Control_t *foc)
{
    uint8_t mi = foc->config.motor_id;
    uint8_t want_off = 0U;
    uint8_t base_ok;
    float   aerr = fabsf(foc->position_loop.pos_err_deg);
    float   infl = fabsf(foc->current_loop.iq_ref);

    /* 前提: 静音开关使能 + 在位置环 + 轨迹没在跑 + 电流指令≈0(真的不出力) */
    base_ok = ((s_pwm_idle_en != 0U) &&
               (foc->state == FOC_STATE_POSITION_LOOP) &&
               (s_tm_active == 0U) &&
               (infl < PWM_IDLE_OFF_CUR_A)) ? 1U : 0U;

    if (s_pwm_idle_off != 0U) {
        /* ---- 已静音: 退出判据必须比进入**更宽**, 否则会在门限附近 on/off
           反复开关(每次 150ms, 听感是"咔…咔…")。 ---- */
        if ((base_ok == 0U) || (aerr > PWM_HOLD_SILENT_DEG)) {
            want_off = 0U;
        } else {
            want_off = 1U;
        }
    } else {
        /* ---- 未静音: 三条进入通道(都要 base_ok) ----
           ① arrived 通道: 位置律已判"到位"(|err| < arrive_tol, 连续 200ms) 且
              **电流指令≈0**(base_ok 里已保证) ⇒ 律已经不出力了, 关桥臂在机械上
              没有区别, 直接静音。
              ⚠ 2026-12-06: 原来这里还多一个 `|err| < PWM_IDLE_OFF_DEG(4°)` 的
              门, 而 arrive_tol 已经放宽到 8° ⇒ **4~8° 的残差既不静音也不出力**,
              载波会无限期响下去(实测 t=25042 Pos=187.69 err=-7.69 arr=1 po=0
              一直不关断)。语义上"律已经接受这个残差"就该静音, 所以去掉那个多余的
              4° 门; `infl < 0.06A` 才是"真的不出力"的判据, 由 base_ok 保证。
           ② 快速通道: 轨迹收工 + |err| < 2°(更严, 用于抢在 arrived 之前静音)
           ③ 死区通道: 位置律已在到位死区里撤力 ⇒ 同上 */
        uint8_t ok = 0U;

        if (base_ok != 0U) {
            if (foc->position_loop.arrived != 0U) {
                ok = 1U;                                        /* ① */
            } else if (aerr < PWM_IDLE_OFF_QUIET_DEG) {
                ok = 1U;                                        /* ② */
            } else if ((s_pos_hold != 0U) && (aerr < PWM_HOLD_SILENT_DEG)) {
                ok = 1U;                                        /* ③ */
            }
        }

        if (ok != 0U) {
            if (s_pwm_idle_tick == 0U) {
                s_pwm_idle_tick = foc->tick;
            } else if ((foc->tick - s_pwm_idle_tick) >= PWM_IDLE_OFF_ARM_TICKS) {
                want_off = 1U;
            }
        } else {
            s_pwm_idle_tick = 0U;
        }
    }

    if ((want_off != 0U) && (s_pwm_idle_off == 0U)) {
        s_pwm_idle_off = 1U;
        PWM_Output_Disable(foc->config.motor_id);
        s_pwm_on = 0U;      /* 关断期间采样无意义 ⇒ 不参与过流判断 */
        s_pwm_evt     = 1U; /* 交给主循环打印 */
        s_pwm_evt_pos = (int32_t)(foc->position_loop.pos_now_deg * 1000.0f);
        s_pwm_evt_err = 0;
    } else if ((want_off == 0U) && (s_pwm_idle_off != 0U)) {
        s_pwm_idle_off = 0U;
        CurrentLoop_ResetInteg(&foc->current_loop);
        s_pwm_evt     = 2U;
        s_pwm_evt_pos = (int32_t)(foc->position_loop.pos_now_deg * 1000.0f);
        s_pwm_evt_err = (int32_t)(foc->position_loop.pos_err_deg * 1000.0f);
    }
    return s_pwm_idle_off;
}

static void FOC_UpdateCurrent(FOC_Control_t *foc)
{
    uint8_t mi = foc->config.motor_id;
    float ialpha, ibeta, id, iq;
    float valpha, vbeta;
    uint32_t pt0 = BSP_Cycle_Now();   /* ★ 拆分计时的 CUR 段起点 */

    /* ★★ 已关断 ⇒ 只做"要不要重新打开"的滞环判定, 电流环整段跳过。
       实测: 到位保持时(po=1) CUR 从 8.34us 降到 ~0.3us,
             整拍从 21.3us 降到 ~13us, 中断负载 43% → ~26%。 */
    if (s_pwm_idle_off != 0U) {
        (void)FOC_PwmIdleEval(foc);
        if (s_pwm_idle_off != 0U) {
            FOC_ProfAcc(BSP_Cycle_Now() - pt0,
                        &s_cur_cyc_sum, &s_cur_cyc_max, &s_cur_cyc_cnt);
            return;
        }
    }

    /* Clarke 变换: 三相 → α/β */
    Clarke_Transform(foc->current.u, foc->current.v, foc->current.w,
                     &ialpha, &ibeta);

    /* Park 变换: α/β + 电角度 → d/q */
    Park_Transform(ialpha, ibeta, foc->angle.theta, &id, &iq);

    /* 方向修正放在指令侧(torque_dir×iq_ref), 反馈保持正常负反馈,
       电流环才稳定. (不能取负反馈, 会变正反馈→q电流跑飞过流) */
    {
        float saved  = foc->current_loop.iq_ref;
        float iq_cmd = saved * (float)foc->torque_dir;
        /* ★★ 2026-10-11k 兜底: 任何非有限/离谱的参考值都不许进电流环。
           实测(10-11j 日志)出现过 Iqref=-637.50 的一瞬间 —— 电流环立刻饱和、
           相电流冲到 9.5A、过流跳闸(du 从 0.52 直接跳到 0.797)。位置环自己
           的限幅是 ±2.5A, 所以超过 8A 就说明数值/内存异常, 直接按 0 处理,
           不让它变成真的 9.5A。 */
        if (!(iq_cmd >= -8.0f && iq_cmd <= 8.0f)) iq_cmd = 0.0f;
        foc->current_loop.iq_ref = iq_cmd;
        /* ★ 2026-10-24: dt_s = 1/f 是常量, 原来每拍要除一次 */
        if (s_cur_dt_s <= 0.0f) { s_cur_dt_s = 1.0f / foc->config.pwm_freq; }
        CurrentLoop_Update(&foc->current_loop, id, iq, s_cur_dt_s);
        foc->current_loop.iq_ref = saved;
    }

    /* 逆 Park 变换: d/q → α/β */
    InvPark_Transform(CurrentLoop_GetVd(&foc->current_loop),
                      CurrentLoop_GetVq(&foc->current_loop),
                      foc->angle.theta,
                      &valpha, &vbeta);

    /* SVPWM: α/β → 三相占空比(含零序注入与死区补偿) */
    PWM_Output_SVPWM(&foc->pwm, valpha, vbeta,
                     foc->current.u, foc->current.v, foc->current.w);

    /* ---- ★ 2026-10-24 到位静音判定(见 PWM_IDLE_OFF_* / FOC_PwmIdleEval) ---- */
    if (FOC_PwmIdleEval(foc) != 0U) {
        FOC_ProfAcc(BSP_Cycle_Now() - pt0,
                    &s_cur_cyc_sum, &s_cur_cyc_max, &s_cur_cyc_cnt);
        return;                 /* 关断中: 不再下发占空比, 也不置 s_pwm_on */
    }

    PWM_Output_Apply(&foc->pwm);
    if (!s_pwm_on) s_pwm_on_tick = foc->tick;   /* 记录开通时刻, 用于过流消隐 */
    s_pwm_on = 1;   /* 三相输出已使能, 之后的采样才有效, 可做过流判断 */

    FOC_ProfAcc(BSP_Cycle_Now() - pt0,
                &s_cur_cyc_sum, &s_cur_cyc_max, &s_cur_cyc_cnt);
}

/* ==========================================================================
 * ★★★ 2026-12-06 (架构评审 P1) 状态进入动作
 * --------------------------------------------------------------------------
 *  以前"切状态"有两种写法:
 *    · FOC_Control_SetState() —— 只做 IDLE 关 PWM + 收尾开环测试;
 *    · 另有 10 处 **直接** `foc->state = ...`, 并且在赋值旁边各自内联了
 *      进入动作(STARTUP 起计时、POSITION_LOOP 清零观测器/锚定目标…)。
 *  ⇒ 想加"非法转移保护"或"状态切换日志"要改 10 个地方, 而且漏一处就是
 *    某条路径进状态时没做初始化(实测踩过的坑: 没清积分 ⇒ 一进位置环就冲)。
 *
 *  现在: **所有**状态写入都经过 FOC_Control_SetState(), 进入动作集中在这里。
 *  这台电机要进某状态该做什么, 只在这个 switch 里找就够。
 * ========================================================================== */
static void FOC_State_OnEnter(FOC_Control_t *foc, FOC_State_t state)
{
    uint8_t mi = foc->config.motor_id;

    switch (state) {
    case FOC_STATE_IDLE:
        /* 三相不驱动。过流判定也要求 s_pwm_on, 所以这里必须清掉。 */
        PWM_Output_Disable(foc->config.motor_id);
        s_pwm_on = 0;
        break;

    case FOC_STATE_ALIGN:
        /* 让 FOC_DoAlign 重新开始计时(它把 align_tick==0 当作"首拍")。
           ★ 以前只有 AutoStartIfIdle / 'r' 会清它, 手动盘轴验证退出时不清
             ⇒ 进 ALIGN 的第一拍就按"已过 1500ms"直接跳到 STARTUP。 */
        foc->align_tick    = 0;
        foc->align_done    = 0;
        foc->flags.aligned = 0;
        break;

    case FOC_STATE_STARTUP:
        foc->startup_tick        = foc->tick;
        foc->current_loop.id_ref = 0.0f;
        foc->current_loop.iq_ref = foc->config.startup_current;
        LOGD("[STARTUP] I-F startup, target=%dmHz\n",
             (int)(foc->config.startup_hz * 1000.0f));
        break;

    case FOC_STATE_POSITION_LOOP:
        /* I-F → 闭环的交接: 以交接点为机械零点。
           ① 先让观测器按当前扇区产出一拍 theta(把相位展开器对齐到扇区角),
              否则 I-F 期间被开环直接改写的 theta 会在交接后第一次展开时被
              当成一次大跳变;
           ② 再清零连续电角度(绝对值算法 ⇒ 搬参考点);
           ③ 多边沿测速历史一起清掉(I-F 期间没更新, 旧差值是垃圾);
           ④ 模型速度清零: I-F 结束时的"速度"是开环给的, 交接到闭环后转子
              靠摩擦减速, 而模型会带旧速度继续指数衰减地"爬"(实测爬 9.4°),
              位置读数过量 ⇒ 位置环去反推一个已经停住的转子。 */
        foc->current_loop.id_ref = 0.0f;
        foc->current_loop.iq_ref = 0.0f;
        CurrentLoop_ResetInteg(&foc->current_loop);
        SpeedLoop_ResetInteg(&foc->speed_loop);
        (void)AngleObserver_GetTheta(&foc->angle, &foc->hall, foc->tick,
                                     foc->config.pwm_freq, FOC_TICKS_PER_S,
                                     1.0f, 1, NULL);
        AngleObserver_ZeroPos(&foc->angle);
        {
            int i;
            for (i = 0; i < 4; i++) {
                foc->angle.edge_hist_tick[i] = 0U;
                foc->angle.edge_hist_acc[i]  = 0.0f;
            }
        }
        foc->angle.edge_hist_idx = 0U;
        foc->angle.omega         = 0.0f;
        foc->angle.omega_filt    = 0.0f;
        foc->angle.alpha_filt    = 0.0f;
        /* 只要用户在这轮里设过目标就保留它(否则 ALIGN/STARTUP 期间按的数字键
           会被静默丢掉 —— 实测"按 r 后马上按 1 电机没反应"就是这个)。 */
        if (!foc->pos_target_user_set) {
            foc->pos_target_deg_cmd =
                AngleObserver_GetMechDeg(&foc->angle, foc->config.pole_pairs);
        }
        break;

    case FOC_STATE_FAULT:
        PWM_Output_Disable(foc->config.motor_id);
        s_pwm_on = 0;
        break;

    default:
        /* BRAKE / CURRENT_LOOP / SPEED_LOOP / OPENLOOP: 各执行体自己管 */
        break;
    }
}

/* ---- 状态机: 切状态(唯一的写入点) ----
   顺序: ① 故障守卫 ② 收尾正在跑的开环自检 ③ 改状态 ④ 进入动作 */
void FOC_Control_SetState(FOC_Control_t *foc, FOC_State_t state)
{
    /* 故障锁存: 只有"进 FAULT"能穿过(SetFault 会先置 flags 再进来)。
       要退出 FAULT 必须先清 flags.fault(按 'r' 或上层重发标定流程)。 */
    if (foc->flags.fault && (state != FOC_STATE_FAULT)) { return; }

    /* 开环测试(手动/自动 V-f/烟测)进行中要切到别的状态 → 先干净地停掉测试
       (恢复 torque_dir)。注意: **不能在这里 return**, 否则状态停在 IDLE,
       调用方(如按 'r' 要进 ALIGN)看起来就像"按了没反应", 得按两次才生效。 */
    if (foc->ol_active && state != FOC_STATE_OPENLOOP) {
        FOC_Control_StopOpenLoopTest(foc, "state change");
    }
    if (foc->state == state) { return; }   /* 同状态不重跑进入动作 */

    foc->state = state;
    FOC_State_OnEnter(foc, state);
}

void FOC_Control_SetPosTarget(FOC_Control_t *foc, float target_deg)
{
    uint8_t mi = foc->config.motor_id;
    foc->pos_target_deg_cmd = target_deg;
    foc->pos_target_user_set = 1U;   /* 即使还在 ALIGN/STARTUP 也要记住 */
    /* ★ 2026-10-11ae: 任何"设目标"(数字键/0~9/z/t)都取消正在跑的定时轨迹 */
    s_tm_active = 0U;
    s_tm_phase  = 0U;
    /* 换目标 = 换一次"起步": 清掉上次顶静摩擦积下来的积分, 避免新方向
       一开始就被旧积分顶着(表现为换了目标还先往老方向动一下) */
    s_pos_integ = 0.0f;
    /* 破黏脉冲也一并复位: 换目标后 400ms 就能打第一枪, 不用等冷却 */
    s_pos_kick_end_tick  = 0U;
    s_pos_kick_next_tick = 0U;
    s_pos_kick_cnt       = 0U;
    s_pos_err_run_tick   = 0U;
    s_pos_blocked_logged = 0U;
    s_pos_arm_tick       = 0U;
    s_pos_kick_edge_tick = 0U;
    s_pos_v_cmd          = 0.0f;   /* 规划器复位: 新目标从 0 开始加速 */
    s_pos_a_cmd          = 0.0f;
    s_pos_vdiff_tick     = 0U;     /* 位置差分测速重新起算 */
    s_pos_vdiff_deg      = AngleObserver_GetMechDeg(&foc->angle, foc->config.pole_pairs);
    /* 2026-10-11r/t: 位置差基准/边沿计数/动-静历史也全部重起 */
    s_pos_win10_edges    = 0U;
    s_pos_edge_seen      = foc->hall.edge_tick;
    s_pos_sect_prev      = foc->angle.sect_run;
    s_pos_sect_tick      = 0U;
    s_pos_move           = 0U;
    s_pos_flying         = 0U;
    s_pos_fly_cnt        = 0U;
    s_pos_jump_cnt       = 0U;
    s_pos_hop_give       = 0U;
    s_pos_hop_cnt        = 0U;
    s_pos_soft_on        = 0U;
    s_pos_soft_dir       = 0;
    s_pos_soft_tick      = 0U;
    s_pos_soft_start_deg = 0.0f;
    s_pos_soft_end_tick  = 0U;
    s_pos_soft_sect0     = foc->angle.sect_run;
    s_pos_soft_etick0    = foc->hall.edge_tick;
    s_pos_iq_prev        = 0.0f;
    s_pos_esc_stalled    = 0U;
    s_pos_brake_end      = 0U;
    s_pos_tail_brake_end = 0U;
    s_pos_tail_log       = 0U;     /* 每次移动重新打一次"限流/刹车已触发" */
    s_pos_err_sign       = 0;
    s_pos_err_flip_tick  = 0U;
    s_pos_hold           = 0U;     /* 新目标 ⇒ 退出到位死区 */
    s_pos_hold_in_tick   = 0U;
    s_pos_kick_fail      = 0U;     /* 新目标 ⇒ 允许重新尝试破黏 */
    s_pos_blocked_hard   = 0U;
    if (foc->state == FOC_STATE_POSITION_LOOP) {
        PositionLoop_ResetArrived(&foc->position_loop);
    }
}

/* ---- 2026-10-11ae 定时移动: 目标角度 + "到达所需时间(秒)" ----------
   命令语法(终端/ RTT): `t<角度> d<秒>` + 回车, 例:
     t180 d2      → 走到 180°, 全程 2s(1/9 加速 + 7/9 匀速 + 1/9 减速)
     t-45 d1.5    → 走到 -45°, 1.5s
     t180d2       → 同上(空格可省)
     t180         → 不给 d = 普通移动(不过轨迹)
   用时过短(会超过巡航/加速度上限)时 **自动延长** 并打 [TM] 警告 ——
   与其硬冲过去撞齿槽(前几轮实测: 1000eRPM 撞进齿槽 = 抖动), 不如花够时间。 */
void FOC_Control_SetTimedTarget(FOC_Control_t *foc, float target_deg, float dur_s)
{
    uint8_t mi = foc->config.motor_id;
    float pos0, dist, D, T, Tmin_a, Tmin_v;
    float T_eff;                     /* ★ 夹位后的实际总时长(≤ T) */
    float ta, tc, td, tapp;          /* ★ 4 段时长(唯一真源见 TM_SegTimes) */
    uint8_t acc_capped;              /* 1 = 本次触发了加减速时长上限(日志用) */
    uint8_t creep_capped;            /* 1 = 本次触发了逼近段时长上限(日志用) */
    const char *tm_tag;              /* [TM] 行尾标记 */

    FOC_Control_SetPosTarget(foc, target_deg);   /* 先走普通换目标(复位一切) */
    if (!(dur_s > 0.0f)) {
        LOGD("[TM] no duration given -> normal move\r\n");
        return;                                   /* 没给 d ⇒ 普通移动 */
    }
    pos0 = AngleObserver_GetMechDeg(&foc->angle, foc->config.pole_pairs);
    dist = foc->pos_target_deg_cmd - pos0;
    D    = fabsf(dist);
    if (D < 1.0f) {
        LOGD("[TM] already at target (D=%.2fdeg) -> normal hold\r\n", D);
        return;
    }
    /* 最短用时: ① 加速度上限 ② 巡航上限。
       ★ 2026-10-11an: 改成 4 段(加速2/9+匀速3/9+减速2/9+逼近2/9)后
       vc ≈ 1.8·D/T、峰值加速度 ≈ 12.7·D/T² ⇒ 下面两个系数就是该近似。 */
    Tmin_a = sqrtf(12.7f * D / POS_TM_ACC_MAX_DEG_S2);
    Tmin_v = 1.8f * D / POS_TM_VMAX_MECH_DEG_S;
    T = (Tmin_a > Tmin_v) ? Tmin_a : Tmin_v;
    if (dur_s < T) {
        /* ★ cal28: 降为 LOGD —— d<合理值 时每按一次都会提示, 算正常行为,
           不该每次刷一条 WARN。真要查就开 verbose。 */
        LOGD("[TM] %.2fs too short for %.1fdeg -> use %.2fs (accel/capture limit)\r\n",
             dur_s, D, T);
    } else {
        T = dur_s;
    }
    s_tm_t0     = 0U;        /* 0 = 还没起步(第一拍位置环里锚定时间轴) */
    s_tm_deg0   = pos0;
    s_tm_sgn    = (dist >= 0.0f) ? 1 : -1;
    /* ★ 2026-10-11an 4 段: 加速 2/9 + 匀速 3/9 + 减速 2/9 + 逼近 2/9。
       由 D = vc·(ta/2+tc+td/2) + vapp·(td/2+tapp) 反解 vc。
       ★★ 2026-10-17 短行程修正: 以前 vc 低于 vapp 时直接把 vc 钳到 vapp,
       但那样**总行程就超过 D 了** —— 例: T=1.5s、D=45° 时钳位后实际走
       40×(ta/2+tc+td/2) + 40×(td/2+tapp) = 40×1.333 = 53.3° > 45°,
       即轨迹自己会多冲 8°。现在改成“短行程时按比例降 vapp”, 两边同时缩,
       保证总行程严格等于 D。 (vc=vapp 时的最小行程 = vapp×1.333s) */
    {
        float den, dmin_k, vapp, vc;

        /* ★ 2026-11-22: 加减速段超过 POS_TM_ACC_TIME_MAX_S 就夹住，
           ★★ 被砍掉的时间**不补回匀速段** ⇒ 实际总时长 T_eff 小于名义 T。 */
        T_eff = TM_SegTimes(T, &ta, &tc, &td, &tapp);
        s_tm_ta   = ta;      /* ★ 固化下来, 位置律逐拍直接用 */
        s_tm_tc   = tc;
        s_tm_td   = td;
        s_tm_tapp = tapp;
        acc_capped = ((POS_TM_ACC_TIME_MAX_S > 0.0f) &&
                      ((T * POS_TM_TA_FRAC) > (POS_TM_ACC_TIME_MAX_S + 1.0e-4f))) ? 1U : 0U;
        creep_capped = ((POS_TM_APP_TIME_MAX_S > 0.0f) &&
                        ((T * (1.0f - POS_TM_TA_FRAC - POS_TM_TC_FRAC - POS_TM_TD_FRAC))
                         > (POS_TM_APP_TIME_MAX_S + 1.0e-4f))) ? 1U : 0U;
        den = ta * 0.5f + tc + td * 0.5f;
        /* ★ cal19 同理: 逼近段改为 vapp 线性减到 0, 其平均速度是 vapp/2 ⇒
           总行程里的 vapp 系数从 (td/2 + tapp) 变成 (td/2 + tapp/2)。
           dmin_k(= vc=vapp 时的最小行程 / vapp) = ta/2 + tc + td + tapp/2。 */
        dmin_k = ta * 0.5f + tc + td + tapp * 0.5f;
        vapp   = POS_TM_VAPP_DEG_S;

        if (D < vapp * dmin_k) {
            vapp = D / dmin_k;                          /* 短行程: 等比例降逼近速度 */
            if (vapp < 1.0f) vapp = 1.0f;
        }
        vc = (D - vapp * (td * 0.5f + tapp * 0.5f)) / den;
        if (vc < vapp) vc = vapp;
        s_tm_vapp = vapp;
        s_tm_vc   = vc;
    }
    /* ★★ 2026-11-22: 夹位后总时长变短 ⇒ Ttick 必须用 T_eff,
       否则段号推进/结束判据会按名义 T 跑, 和轨迹曲线对不上。 */
    s_tm_Ttick  = (uint32_t)(T_eff * (float)FOC_CTRL_HZ + 0.5f);
    s_tm_phase  = 1U;
    s_tm_active = 1U;
    s_tm_iq           = 0.0f;   /* 2026-10-11am 模型前馈状态复位 */
    s_tm_vprev       = 0.0f;
    s_tm_vprev_valid = 0U;
    /* ★ 2026-10-11ao 速度观测器复位(位置也锚到当前读数, 免得第一拍就炸) */
    s_tm_vobs        = 0.0f;
    s_tm_posobs      = pos0;
    s_tm_dbg_verr    = 0.0f;   /* 轨迹诊断清零: 免得上一轮的残留值误导日志 */
    s_tm_dbg_ff      = 0.0f;
    s_tm_dbg_trim    = 0.0f;
    s_tm_max_tverr   = 0.0f;   /* ★ 本次轨迹的峰值指标 */
    s_tm_max_iq      = 0.0f;
    s_tm_max_drive   = POS_TM_IQ_DRIVE_DEF_A;
#if POS_TRIM_SLEW_EN
    s_tm_trim_out    = 0.0f;   /* ★ B1: slew 状态随轨迹复位 */
#endif
    tm_tag = "";
    if (acc_capped != 0U) {
        tm_tag = (s_tm_vc > POS_TM_VMAX_MECH_DEG_S)
                     ? "  <== accel/decel capped; v_cruise OVER speed band"
                     : "  <== accel/decel capped";
    } else if (creep_capped != 0U) {
        tm_tag = "  <== creep capped (time moved to cruise)";
    }
    LOGD("[TM] %.1f -> %.1fdeg (D=%.1f) in %.2fs | accel %.2fs + cruise %.2fs + decel %.2fs + creep %.2fs%s | v_cruise=%.1f -> v_app=%.1f deg/s\r\n",
         pos0, foc->pos_target_deg_cmd, D, T_eff,
         ta, tc, td, tapp,
         tm_tag,
         s_tm_vc, s_tm_vapp);
    /* ★ 2026-10-25 大角度排障: 把武装结果也打出来。
       如果发了命令却不动, 看这一行就知道是"没武装"还是"武装了但没跑"。 */
    LOGD("[TM] armed | tgt=%.1f sgn=%d Ttick=%lu (%.2fs) | vc=%.1f vapp=%.1f\r\n",
         foc->pos_target_deg_cmd, (int)s_tm_sgn,
         (unsigned long)s_tm_Ttick, (float)s_tm_Ttick / (float)FOC_CTRL_HZ,
         s_tm_vc, s_tm_vapp);
}

/* 0 = 未在跑定时轨迹; 1..9 = 当前处于第几份(1=加速, 9=减速) */
uint8_t FOC_Control_GetTimedPhase(uint8_t motor)
{
    uint8_t mi = motor;
    return s_tm_active ? s_tm_phase : 0U;
}

/* ★ 2026-10-11ao 轨迹诊断(仅日志用): tv=轨迹位置误差(°), ff=摩擦前馈(A),
   tr=位置微调+阻尼(A), vob=观测速度(°/s)。判断“环是不是又在饱和打摆”。 */
void FOC_Control_GetTrajDiag(uint8_t motor, float *verr, float *iq_ff, float *iq_trim, float *vobs)
{
    uint8_t mi = motor;
    if (verr    != 0) *verr    = s_tm_dbg_verr;
    if (iq_ff   != 0) *iq_ff   = s_tm_dbg_ff;
    if (iq_trim != 0) *iq_trim = s_tm_dbg_trim;
    if (vobs    != 0) *vobs    = s_tm_vobs;
}

/* 位置环积分项(A) — 只给日志看, 判断"是不是靠积分顶着静摩擦" */
float FOC_Control_GetPosIntegA(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pos_integ;
}

/* ★ 2026-10-11r 诊断: 1 = 50ms 窗判定"真的在动"; 0 = 判定已停(速度被当 0 用) */
uint8_t FOC_Control_GetPosMove(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pos_move;
}

/* ★ 2026-10-11r 诊断: 位置读数被判为"跳变"而丢弃的次数(0 = 读数全程可信) */
uint16_t FOC_Control_GetPosJumpCnt(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pos_jump_cnt;
}

/* ★ 2026-10-11r 诊断: 50ms 窗口净位移测速(eRPM) — 唯一可信的速度 */
float FOC_Control_GetVelWinErpm(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pos_v_sect;
}

/* ★★ 2026-10-11aa 诊断: 三个"静默锁" —— 用来区分"环路在等"还是"环路已放弃"
   (实测日志里 Iqref=-0.00 + 一个齿槽静差时, 光看 MAIN 行分不清是哪一把锁)。 */
uint8_t FOC_Control_GetPosHoldFlag(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pos_hold;          /* 1 = 在到位死区里(撤力) */
}

uint8_t FOC_Control_GetPosGiveFlag(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pos_hop_give;      /* 1 = 爬行认输中 */
}

uint8_t FOC_Control_GetPosBlockFlag(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pos_blocked_hard;  /* 1 = 判定"力矩没加到转子上" */
}

/* ★ 2026-10-11ah 诊断: 1 = 正在"近目标松手静默"(跨过边界后强行撤力 250ms) */
uint8_t FOC_Control_GetPosSettleFlag(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pos_settling;
}

uint16_t FOC_Control_GetPosHopCnt(uint8_t motor)
{
    uint8_t mi = motor;
    return (uint16_t)s_pos_hop_cnt;   /* 本轮爬行的连续失败次数 */
}

/* 位置环阻尼用的滤波速度(eRPM) — 只给日志看, 判断振荡/蠕动幅度 */
float FOC_Control_GetPosErpm(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pos_erpm_filt;
}

/* 2026-10-11o 诊断: “位置差分”那一路算出来的原始测速(eRPM)。
   专门用来定位“转子明明停住、而 vsp 却很大”到底是哪一路来的:
   观测器(ob)/位置差分(vp)/两者取最大后的 vsp, 一对比就清楚。 */
float FOC_Control_GetVelPosErpm(uint8_t motor)
{
    uint8_t mi = motor;
    return s_pos_vpos_raw;
}

void FOC_Control_SetSpeedRef(FOC_Control_t *foc, float ref_erpm)
{
    foc->speed_ref_erpm_cmd = ref_erpm;
}

void FOC_Control_SetIqRef(FOC_Control_t *foc, float iq_ref)
{
    foc->iq_ref_cmd = iq_ref;
}

void FOC_Control_SetTorqueProbe(FOC_Control_t *foc, float iq_A, uint32_t dur_ms)
{
    if (foc->state != FOC_STATE_POSITION_LOOP) {
        LOGD("[PROBE] ignored: state not POSITION_LOOP (%d)\n", (int)foc->state);
        return;
    }
    uint32_t n = dur_ms * FOC_TICKS_PER_MS;   /* 控制拍 */
    if (n == 0U) n = 1U;
    foc->probe_iq_A  = iq_A;
    foc->probe_total = n;
    foc->probe_remain = n;
    LOGD("[PROBE] START iq=%+.2fA dur=%ums torque_dir=%d mech=%.1fdeg\n",
         iq_A, dur_ms, (int)foc->torque_dir,
         AngleObserver_GetMechDeg(&foc->angle, foc->config.pole_pairs));
}

void FOC_Control_SetFault(FOC_Control_t *foc, uint32_t code)
{
    uint8_t mi = foc->config.motor_id;
    foc->fault_code = code;
    foc->flags.fault = 1;                 /* 先置标志, SetState 的故障守卫才会放行进 FAULT */
    FOC_Control_SetState(foc, FOC_STATE_FAULT);   /* ★ P1: 统一走 SetState(关 PWM 在进入动作里) */
    (void)mi;
    s_oc_cnt = 0;
    /* 故障码 + 跳闸瞬间三相电流 + 母线电压:
       0x0001=过流, 0x0002=启动超时(霍尔没同步).
       母线电压是关键: 若 vb 远低于 24V, 说明电源被限流/供电塌陷, 此时
       "0.45 占空比"根本没有 11V 输出, 电流环必然顶到限幅也拉不到目标值. */
    LOGD("[FAULT] code=0x%04X iu=%dmA iv=%dmA iw=%dmA state=%d vb=%dmV tick=%u\n",
         code, (int)(foc->current.u * 1000.0f), (int)(foc->current.v * 1000.0f),
         (int)(foc->current.w * 1000.0f),
         (int)foc->state, (int)(foc->current.vbus * 1000.0f), foc->tick);
}

FOC_State_t FOC_Control_GetState(const FOC_Control_t *foc)
{
    return foc->state;
}

uint8_t FOC_Control_IsFault(const FOC_Control_t *foc)
{
    return foc->flags.fault;
}

/* ==========================================================================
 * ★★★ 2026-12-06 (架构评审 P3) 应用层门面实现(声明/说明见 foc_app.h)
 * --------------------------------------------------------------------------
 *  ★ 关键结构变化: **电机实例归 foc 层所有**(s_inst[])。
 *    以前 app.c 自己定义 `static FOC_Control_t g_foc_inst[2]` 并把指针传进来,
 *    于是应用层天然可以(也的确一直在)直接读 state/flags/current_loop/angle/
 *    ol_* 等 ~40 个内部字段 —— 控制层任何结构改动都会连锁改日志。
 *    现在 app 只按电机索引调用 FOC_App_xxx, 拿不到 FOC_Control_t 指针。
 *
 *  三个层次(从上到下):
 *    ① 调参档  FOC_App_SetTuning / SetTorque / SetSpeed      (两台共用)
 *    ② 动作    FOC_App_<Verb>(mot, ...)                      (按电机索引)
 *    ③ 快照    FOC_App_GetSnap(mot, &snap)                   (日志唯一入口)
 * ========================================================================== */
static FOC_Control_t s_inst[CFG_MOTOR_NUM];
static uint8_t       s_inst_ok[CFG_MOTOR_NUM];

/* 取实例指针(未装配 / 索引越界一律返回 0, 调用方必须判空) */
static FOC_Control_t *FOC_App_Inst(uint8_t mot)
{
    if (mot >= (uint8_t)CFG_MOTOR_NUM) { return 0; }
    if (!s_inst_ok[mot])               { return 0; }
    return &s_inst[mot];
}

void FOC_App_Attach(uint8_t mot, const FOC_Config_t *cfg)
{
    if ((mot >= (uint8_t)CFG_MOTOR_NUM) || (cfg == 0)) { return; }
    FOC_Control_Init(&s_inst[mot], cfg);
    s_inst_ok[mot] = 1U;
}

void FOC_App_Init(void)
{
    /* 回到默认档 —— 与改动前完全一致的数值 */
    FOC_App_SetIqCap(FOC_APP_TORQUE_DEF_A);
    FOC_App_SetSpeedInt(FOC_APP_SPEED_DEF_DEG_S);
}

void FOC_App_Run(uint8_t mot, float dt_s)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);

    if (foc == 0) { return; }
    g_sensor.Poll(foc);        /* 霍尔轮询/边沿检测(每拍一次, 有副作用) */
    FOC_Control_Run(foc, dt_s);
}

void FOC_App_SetPhaseCurrents(uint8_t mot, float iu, float iv, float iw)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);

    if (foc == 0) { return; }
    foc->current.u = iu;
    foc->current.v = iv;
    foc->current.w = iw;
}

void FOC_App_SetBusVolts(uint8_t mot, float v)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);

    if (foc == 0) { return; }
    foc->current.vbus = v;
}

FOC_State_t FOC_App_GetState(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    return (foc != 0) ? foc->state : FOC_STATE_IDLE;
}

uint32_t FOC_App_GetFaultCode(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    return (foc != 0) ? foc->fault_code : 0U;
}

const FOC_Config_t *FOC_App_GetConfig(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    return (foc != 0) ? &foc->config : 0;
}

const char *FOC_App_GetSensorName(void)
{
    return g_sensor.name;
}

uint8_t FOC_App_IsOpenLoopActive(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    return (foc != 0) ? foc->ol_active : 0U;
}

void FOC_App_SetEnabled(uint8_t mot, uint8_t en)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    foc->flags.enabled = en ? 1U : 0U;
}

void FOC_App_SetState(uint8_t mot, FOC_State_t st)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    FOC_Control_SetState(foc, st);
}

void FOC_App_ClearFault(uint8_t mot, uint8_t enabled)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    foc->flags.fault   = 0U;
    foc->fault_code    = 0U;
    foc->flags.enabled = enabled ? 1U : 0U;
}

/* 强制作到 IDLE(三相关断)。手动盘轴验证/维修场景用 —— 绝不能顺手进 ALIGN,
   因为带故障的半桥会被一直驱动着烧掉。 */
void FOC_App_ForceIdle(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    foc->flags.fault   = 0U;
    foc->fault_code    = 0U;
    foc->flags.enabled = 0U;
    FOC_Control_SetState(foc, FOC_STATE_IDLE);   /* IDLE 分支里会 PWM_Output_Disable */
}

/* 清故障 + 重新 ALIGN(按键 'r' / 自动启动共用)。
   reset_target=1 ⇒ 目标清零(原地重新对齐并保持); 0 ⇒ 保留用户刚设的目标。 */
void FOC_App_ClearFaultAndAlign(uint8_t mot, uint8_t reset_target)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    foc->flags.fault   = 0U;
    foc->fault_code    = 0U;
    foc->flags.enabled = 1U;
    foc->align_tick    = 0U;       /* 让 DoAlign 重新计时 */
    foc->startup_tick  = 0U;
    if (reset_target != 0U) {
        foc->pos_target_user_set = 0U;
    }
    FOC_Control_SetState(foc, FOC_STATE_ALIGN);
}

void FOC_App_SetPosTarget(uint8_t mot, float target_deg)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    FOC_Control_SetPosTarget(foc, target_deg);
}

void FOC_App_SetTimedTarget(uint8_t mot, float target_deg, float dur_s)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    FOC_Control_SetTimedTarget(foc, target_deg, dur_s);
}

void FOC_App_FlipTorqueDir(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    foc->torque_dir = (int8_t)(-foc->torque_dir);
}

/* 现场翻转霍尔相序(按键 'D'): 观测器与配置必须同时改, 否则下次 ALIGN 又用回旧值 */
void FOC_App_FlipHallDir(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    foc->angle.hall_dir_rev  = foc->angle.hall_dir_rev ? 0U : 1U;
    foc->config.hall_dir_rev = foc->angle.hall_dir_rev;
}

void FOC_App_StartOpenLoopTest(uint8_t mot, float hz, float amp_a, uint32_t dur_ms)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    FOC_Control_StartOpenLoopTest(foc, hz, amp_a, dur_ms);
}

void FOC_App_StopOpenLoopTest(uint8_t mot, const char *reason)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    FOC_Control_StopOpenLoopTest(foc, reason);
}

void FOC_App_FlipOpenLoopDir(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    FOC_Control_FlipOpenLoopDir(foc);
}

void FOC_App_StartPwmSmokeTest(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    FOC_Control_StartPwmSmokeTest(foc);
}

void FOC_App_StartManualTest(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    FOC_Control_StartManualTest(foc);
}

void FOC_App_ManualAdjust(uint8_t mot, float dv, float dhz)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    FOC_Control_ManualAdjust(foc, dv, dhz);
}

void FOC_App_SetTorqueProbe(uint8_t mot, float iq_a, uint32_t dur_ms)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    if (foc == 0) { return; }
    FOC_Control_SetTorqueProbe(foc, iq_a, dur_ms);
}

void FOC_App_SetPwmIdleOff(uint8_t mot, uint8_t en)
{
    FOC_Control_SetPwmIdleOff(mot, en);
}

uint8_t FOC_App_GetPwmIdleOff(uint8_t mot)
{
    return FOC_Control_GetPwmIdleOff(mot);
}

uint8_t FOC_App_GetPwmIdleOffActive(uint8_t mot)
{
    return FOC_Control_GetPwmIdleOffActive(mot);
}

void FOC_App_TakeSplitProf(uint8_t mot, FOC_AppSplitProf_t *out)
{
    FOC_SplitProf_t sp;

    if (out == 0) { return; }
    FOC_Control_TakeSplitProf(mot, &sp);
    out->pre_avg = sp.pre_avg; out->pre_max = sp.pre_max; out->pre_n = sp.pre_n;
    out->ang_avg = sp.ang_avg; out->ang_max = sp.ang_max; out->ang_n = sp.ang_n;
    out->law_avg = sp.law_avg; out->law_max = sp.law_max; out->law_n = sp.law_n;
    out->cur_avg = sp.cur_avg; out->cur_max = sp.cur_max; out->cur_n = sp.cur_n;
}

uint8_t FOC_App_TakePwmEvent(uint8_t mot, int32_t *pos_mdeg, int32_t *err_mdeg)
{
    return FOC_Control_TakePwmEvent(mot, pos_mdeg, err_mdeg);
}

/* 运行状态快照 —— 日志/诊断的唯一入口(见 foc_app.h 的 FOC_AppSnap_t) */
void FOC_App_GetSnap(uint8_t mot, FOC_AppSnap_t *out)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    uint8_t mi;
    float td_verr, td_ff, td_trim, td_vobs;

    if (out == 0) { return; }
    memset(out, 0, sizeof(*out));
    if (foc == 0) { return; }
    mi = foc->config.motor_id;
    if (mi >= (uint8_t)CFG_MOTOR_NUM) { mi = 0U; }   /* 防御: 未装配的实例 */

    /* 状态机 */
    out->state         = (uint8_t)foc->state;
    out->fault         = foc->flags.fault;
    out->fault_code    = foc->fault_code;
    out->tick          = foc->tick;
    out->torque_dir    = foc->torque_dir;
    out->hall_dir_rev  = foc->angle.hall_dir_rev;

    /* 位置 / 角度 */
    out->mech_deg        = g_sensor.GetMechDeg(foc);
    out->elec_theta_deg  = foc->angle.theta * 57.29577951f;
    out->adv_deg         = foc->angle.adv * 57.29577951f;
    out->target_deg      = foc->pos_target_deg_cmd;
    out->pos_err_deg     = foc->position_loop.pos_err_deg;
    out->arrive_tol_deg  = foc->position_loop.arrive_tol_deg;
    out->arrived         = foc->position_loop.arrived;
    out->synced          = foc->angle.synced;
    out->hall_state      = foc->hall.state;
    out->hall_edge_tick  = foc->hall.edge_tick;
    out->sector          = g_sensor.GetSector(foc);
    out->erpm            = g_sensor.GetErpm(foc);

    /* 电流 / 电压 / 占空比 */
    out->iu          = foc->current.u;
    out->iv          = foc->current.v;
    out->iw          = foc->current.w;
    out->vbus        = foc->current.vbus;
    out->id          = foc->current_loop.id;
    out->iq          = foc->current_loop.iq;
    out->iq_ref_applied = foc->current_loop.iq_ref * (float)foc->torque_dir;
    out->vd          = foc->current_loop.vd;
    out->vq          = foc->current_loop.vq;
    out->du          = PWM_Output_GetDu(&foc->pwm);
    out->dv          = PWM_Output_GetDv(&foc->pwm);
    out->dw          = PWM_Output_GetDw(&foc->pwm);

    /* 速度环 */
    out->spd_ref_erpm = foc->speed_loop.ref_erpm;
    out->spd_erpm     = foc->speed_loop.erpm_now;

    /* 位置环诊断 */
    out->pos_integ_a = s_priv[mi].pos_integ;
    out->pos_erpm    = s_priv[mi].pos_erpm_filt;
    out->velpos_erpm = s_priv[mi].pos_vpos_raw;
    out->velwin_erpm = s_priv[mi].pos_v_sect;
    out->move        = s_priv[mi].pos_move;
    out->jump_cnt    = s_priv[mi].pos_jump_cnt;
    out->hold        = s_priv[mi].pos_hold;
    out->give        = s_priv[mi].pos_hop_give;
    out->block       = s_priv[mi].pos_blocked_hard;
    out->settle      = s_priv[mi].pos_settling;
    out->pos_sub     = s_priv[mi].pos_sub;
    out->hop_cnt     = (uint16_t)s_priv[mi].pos_hop_cnt;
    out->timed_phase = s_priv[mi].tm_active ? s_priv[mi].tm_phase : 0U;

    /* 定时轨迹诊断 */
    FOC_Control_GetTrajDiag(mot, &td_verr, &td_ff, &td_trim, &td_vobs);
    out->td_verr = td_verr;
    out->td_ff   = td_ff;
    out->td_trim = td_trim;
    out->td_vobs = td_vobs;

    /* 到位静音 */
    out->pwm_idle_off = s_priv[mi].pwm_idle_off;

    /* 开环测试 / 手动开环 */
    out->ol_active   = foc->ol_active;
    out->ol_manual   = foc->ol_manual;
    out->ol_man_v    = foc->ol_man_v;
    out->ol_man_hz   = foc->ol_man_hz;
    out->ol_dir      = foc->ol_dir;
    out->ol_theta_deg = foc->ol_theta * 57.29577951f;
    out->ol_i_meas   = foc->ol_i_meas;
    out->ol_v_amp    = foc->ol_v_amp;
    out->ol_tick     = foc->ol_tick;
    out->ol_phase    = foc->ol_phase;
}

uint8_t FOC_App_SetTuning(const FOC_AppTuning_t *cfg)
{
    if (cfg == 0) { return 0U; }

    if (cfg->torque_a > 0.0f)    { FOC_App_SetIqCap((float)cfg->torque_a); }
    if (cfg->speed_deg_s > 0.0f) { FOC_App_SetSpeedInt((float)cfg->speed_deg_s); }
    return 1U;
}

void FOC_App_GetTuning(FOC_AppTuning_t *out)
{
    if (out == 0) { return; }
    out->torque_a    = s_iq_cap_a;
    out->speed_deg_s = s_vmax_deg_s;
}

void FOC_App_SetTorque(float amp)  { FOC_App_SetIqCap(amp); }
float FOC_App_GetTorque(void)      { return s_iq_cap_a; }
void FOC_App_SetSpeed(float deg_s) { FOC_App_SetSpeedInt(deg_s); }
float FOC_App_GetSpeed(void)       { return s_vmax_deg_s; }

float FOC_App_GetIqLimitDrive(void) { return s_iq_drive_cap; }
float FOC_App_GetIqLimitTrim(void)  { return s_trim_cap; }
float FOC_App_GetIqLimitDamp(void)  { return s_tm_damp_cap; }
float FOC_App_GetIqLimitKick(void)  { return s_kick_cap; }

/* ★ 2026-12-06i 运行时调参(按键可调, 免烧录)
   三个都只影响"定时轨迹"这一段, 与 band(总电流上限)无关; 上限/下限只是
   防止按键连点打出无意义的数值。 */
void FOC_App_SetApproachDampMult(float mult)
{
    if (!(mult > 1.0f)) { mult = 1.0f; }
    if (mult > 5.0f)    { mult = 5.0f; }
    s_appr_damp_mult = mult;
}

float FOC_App_GetApproachDampMult(void) { return s_appr_damp_mult; }

void FOC_App_SetApproachIqMax(float amp_a)
{
    if (!(amp_a > 0.60f)) { amp_a = 0.60f; }
    if (amp_a > 3.00f)    { amp_a = 3.00f; }
    s_appr_iq_max = amp_a;
}

float FOC_App_GetApproachIqMax(void) { return s_appr_iq_max; }

void FOC_App_SetApproachGuardDeg(float deg)
{
    if (!(deg > 10.0f)) { deg = 10.0f; }
    if (deg > 60.0f)    { deg = 60.0f; }
    s_appr_guard_deg = deg;
}

float FOC_App_GetApproachGuardDeg(void) { return s_appr_guard_deg; }

void FOC_App_SetTailIqMax(float amp_a)
{
    if (!(amp_a > 0.60f)) { amp_a = 0.60f; }
    if (amp_a > 3.00f)    { amp_a = 3.00f; }
    s_tail_iq_max = amp_a;
}

float FOC_App_GetTailIqMax(void) { return s_tail_iq_max; }

/* ★ 2026-10-25 上层轮询用的只读查询 */
float FOC_App_GetPos(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);

    if (foc == 0) { return 0.0f; }
    return g_sensor.GetMechDeg(foc);
}

uint8_t FOC_App_Arrived(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);

    if (foc == 0) { return 0U; }
    return (foc->position_loop.arrived != 0U) ? 1U : 0U;
}

uint8_t FOC_App_IsFault(uint8_t mot)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);

    if (foc == 0) { return 0U; }
    return FOC_Control_IsFault(foc);
}

/* 取走上一段定时轨迹的客观指标(主循环调, 读即清)。
   返回 1 = 有新数据。单位: 0.001° / 0.001A */
uint8_t FOC_App_TakeMoveStats(uint8_t mot, int32_t *max_tv_mdeg, int32_t *max_iq_ma,
                              int32_t *band_ma, int32_t *drive_ma)
{
    uint8_t mi = mot;
    uint8_t ev;

    if (mi >= (uint8_t)CFG_MOTOR_NUM) { return 0U; }
    __disable_irq();
    ev = s_tm_done_evt;
    s_tm_done_evt = 0U;
    if (max_tv_mdeg != 0) { *max_tv_mdeg = s_tm_done_tv; }
    if (max_iq_ma    != 0) { *max_iq_ma    = s_tm_done_iq; }
    if (band_ma      != 0) { *band_ma      = s_tm_done_band; }
    if (drive_ma     != 0) { *drive_ma     = s_tm_done_drive; }
    __enable_irq();
    return ev;
}

/* 按「行程 + 速度」反算总时长。
   4 段轨迹(加速2/9 + 匀速3/9 + 减速2/9 + 逼近2/9)的巡航速度满足
       vc ≈ 1.8 × 行程 / 总时长
   ⇒ 总时长 T = 1.8 × 行程 / 速度; 再与"加速度上限"给出的最短用时取大。
   若给定速度 > 速度档, 用速度档(避免超出机械/齿槽能力)。 */
float FOC_App_EstimateTime(float dist_deg, float speed_deg_s)
{
    float D = fabsf(dist_deg);
    float v = (speed_deg_s > 0.0f) ? speed_deg_s : s_vmax_deg_s;
    float T, Tmin_a;

    if (D < 1.0f) { return 0.0f; }          /* 已在目标上 */
    if (v < 1.0f) { v = 1.0f; }
    if (v > s_vmax_deg_s) { v = s_vmax_deg_s; }

    T      = 1.8f * D / v;
    Tmin_a = sqrtf(12.7f * D / s_accmax_deg_s2);
    if (T < Tmin_a) { T = Tmin_a; }
    if (T < 0.20f)  { T = 0.20f; }          /* 再短就没有意义了 */
    return T;
}

uint8_t FOC_App_MoveTo(uint8_t mot, float target_deg, float speed_deg_s, float dur_s)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    float vmax_saved, acc_saved;
    float pos0, D, T;

    if (foc == 0) { return 0U; }
    if (!((target_deg > -100000.0f) && (target_deg < 100000.0f))) { return 0U; }

    vmax_saved = s_vmax_deg_s;
    acc_saved  = s_accmax_deg_s2;
    if (speed_deg_s > 0.0f) {
        FOC_App_SetSpeedInt((float)speed_deg_s);   /* 本动临时改速度档 */
    }

    if (dur_s > 0.0f) {
        /* 给了时长 ⇒ 时长优先(与原 `t<deg> d<sec>` 语义一致) */
        FOC_Control_SetTimedTarget(foc, target_deg, dur_s);
    } else {
        pos0 = g_sensor.GetMechDeg(foc);
        D = fabsf(target_deg - pos0);
        T = FOC_App_EstimateTime(D, 0.0f);          /* 用当前速度档 */
        if (T <= 0.0f) {
            /* 读数上已经在目标上 ⇒ 仍然设目标(交给普通律去微调/保持),
               但返回 0 让上层知道"没有启动一段轨迹"。 */
            FOC_Control_SetPosTarget(foc, target_deg);
            s_vmax_deg_s    = vmax_saved;
            s_accmax_deg_s2 = acc_saved;
            return 0U;
        }
        FOC_Control_SetTimedTarget(foc, target_deg, T);
    }

    s_vmax_deg_s    = vmax_saved;                    /* 恢复速度档 */
    s_accmax_deg_s2 = acc_saved;

    /* 一键启动: 不在闭环里就自动走一次 ALIGN(与 app 层 AutoStartIfIdle 一致) */
    if ((foc->state == FOC_STATE_IDLE) || (foc->state == FOC_STATE_FAULT)) {
        foc->flags.fault   = 0U;
        foc->fault_code    = 0U;
        foc->flags.enabled = 1U;
        foc->align_tick    = 0U;
        foc->startup_tick  = 0U;
        FOC_Control_SetState(foc, FOC_STATE_ALIGN);
    }
    return 1U;
}

void FOC_App_GetHw(uint8_t mot, uint16_t zero_counts, FOC_AppHw_t *out)
{
    FOC_Control_t *foc = FOC_App_Inst(mot);
    float shunt, gain, vref, res, v_per_a, v_zero;

    if ((out == 0) || (foc == 0)) { return; }

    shunt = foc->config.shunt_r;
    gain  = foc->config.op_gain;
    vref  = foc->config.vref;
    res   = (float)foc->config.adc_resolution;

    v_per_a = shunt * gain;              /* V/A */
    if (v_per_a < 1.0e-6f) { v_per_a = 1.0e-6f; }
    v_zero  = ((float)zero_counts) * vref / (res - 1.0f);

    out->shunt_ohm = shunt;
    out->amp_gain  = gain;
    out->v_per_a   = v_per_a;
    out->a_per_lsb = vref / (res - 1.0f) / v_per_a;
    out->v_zero    = v_zero;
    /* 运放输出可摆到接近 0V 和接近 Vref(轨到轨), 所以:
         正方向可测 = (Vref − V_zero) / (V/A)
         负方向可测 =  V_zero        / (V/A)            */
    out->range_neg_a = v_zero / v_per_a;
    out->range_pos_a = (vref - v_zero) / v_per_a;
}


