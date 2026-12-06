/**
  * @file    foc_app.h
  * @brief   ★ 2026-10-24 应用层接口(位置环「速度档 / 力矩档」+ 移动命令)
  *
  * ============================================================================
  * 这个文件是给**上层应用**用的门面, 上层的 MCU/PLC/上位机只需要这三件事:
  *
  *   ① 设/读「力矩档」—— 位置环允许输出的最大 q 轴电流(A)
  *   ② 设/读「速度档」—— 定时轨迹的巡航速度(机械 °/s)
  *   ③ 发一条「走到某角度」的命令(可指定速度、时长)
  *
  * 典型用法:
  *     FOC_AppTuning_t cfg = { .torque_a = 3.0f, .speed_deg_s = 240.0f };
  *     FOC_App_SetTuning(&cfg);                // 设一次, 之后一直生效
  *     FOC_App_MoveTo(0, 180.0f, 0.0f, 0.0f);  // 电机 0 按当前速度档走到 180°
  *     FOC_App_MoveTo(1, 0.0f, 600.0f, 0.0f);  // 电机 1 这一动用 600°/s
  *     FOC_App_MoveTo(0, 90.0f, 0.0f, 1.5f);   // 这一动限时 1.5s(时长优先)
  *
  * ★ 2026-12-06 (P3): 所有和"某一台电机"相关的接口都带 mot(0/1) ——
  *   电机实例归 foc 层所有, 上层只有索引。
  *
  * ============================================================================
  * 硬件链路(实测值, 见 FOC_App_GetHw())
  * ----------------------------------------------------------------------------
  *   采样电阻 R_shunt = 10 mΩ, 内部运放 PGA 增益 = ×8
  *   ⇒ 灵敏度 = 0.01 × 8 = **0.08 V/A**
  *   ⇒ 12bit/3.3V 下 **1 LSB ≈ 10.1 mA**
  *   零电流输出 ≈ 2621 counts ≈ 2.11 V
  *   ⇒ 正方向余量 3.3 − 2.11 = 1.19 V ⇒ **+14.8 A**; 负方向 ⇒ −26 A
  *   ⇒ 6 A 只用到正向余量的约 40%
  *
  *   为什么不能把增益提到 ×16 来"充分利用":
  *     零电流偏置被 ×16 放大后 = 2.11 V × 2 = **4.2 V > 3.3 V** ⇒ 运放/ADC 直接
  *     饱和, 读数恒为满量程。所以 **×8 已经是该偏置下的最大可用增益**。
  *     想再提高分辨率只能改硬件(把 0.2V 级偏置降到 0.1V 级), 固件做不到。
  *
  *   力矩档上限为什么定 5.0A 而不是 6.0A:
  *     过流保护 CFG_OVER_CURRENT_A = 6.0A 是按**相电流峰值**判的, 而 q 轴
  *     电流指令最终就对应相电流幅值 ⇒ 若把力矩档也设到 6A, 一进入稳态就
  *     立刻触发过流跳闸。所以固件把上限压在 5.0A(留 1A 余量),
  *     见 FOC_APP_TORQUE_MAX_A。
  * ============================================================================
  */

#ifndef FOC_APP_H
#define FOC_APP_H

#include <stdint.h>
#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ★ 2026-10-11ak "默认目标"的定时轨迹时长: 数字键/`z` 按目标一键到位时,
   ≤360° 的移动统一按这个时长走 4 段轨迹(加速 2/9 + 匀速 3/9 + 减速 2/9 +
   逼近 2/9), 而不是靠"速度环 + 长距爬行"的旧律(旧律在齿槽上是一跳一跳的)。
   ★★ 2026-10-17 1.0 → 1.5s(用户要求"更平滑"): 实测 270°/360° 的 1s 轨迹里
   `tv`(轨迹位置误差) 会摆 ±20~38° —— 读数滞后 + 中速段测速不可信导致跟踪不上,
   进而环路饱和、速度忽快忽慢。拉到 1.5s 后需要的加速度/巡航速度都降到 ~2/3
   (360° 的巡航从 624 → 408°/s), 跟踪误差和读数摆动明显变小。
   代价: 长行程慢 0.5s; 想要快就用命令 `t<角度> d<秒>` 单独指定。
   (★ 2026-12-06 P3: 从 foc_control.h 搬到这里 —— 它是**应用层调参量**,
    上层不该为了一个常量去认识 FOC_Control_t。) */
#define FOC_POS_DEFAULT_TM_S   0.85f   /* ★ cal30: 0.8→0.85s
                                          Tmin(360°) = 1.8×360/VMAX(800) = 0.81s
                                          ⇒ 0.8 小于它 ⇒ 每按一次都刷一条
                                          "[TM] 0.8s too short -> use 0.81s"。
                                          0.85 越过了该门槛, 警告自然消失。
                                          历史: 407°/s 正好卡在本机齿槽"过不去"
                                          门槛上(384~681°/s) ⇒ 15° 一顿一顿;
                                          1.0s ⇒ v_cruise≈632°/s, 用户实测
                                          "平滑很多"; 1.5s 又太慢故未采用。 */

/* ---- 力矩档(A): 位置环允许输出的最大 q 轴电流 ---------------------------- */
#define FOC_APP_TORQUE_DEF_A     3.00f   /* 2026-10-25 A2e: 2.50 → 3.00
                                            （默认值，上电即生效；`[`/`]` 仍可±0.1A）
                                            理由：2.50 时破黏电流不够，长行程最后一段
                                            反复“卡 500ms → 滑一格”。3.00 让
                                            trim/kick 上限同步抬高 20%（r=cap/2.5）。 */
#define FOC_APP_TORQUE_MIN_A     0.30f
#define FOC_APP_TORQUE_MAX_A     5.00f   /* 过流 6A 留 1A 余量 */

/* 速度档(机械 °/s): 定时轨迹的巡航速度上限 -------------------------------- */
/* 速度档与「时长」的关系: 4 段轨迹的巡航速度 vc ≈ 1.8 × 行程 / 总时长
   ⇒ 给定速度与行程时, 固件自动反算时长 T = 1.8 × 行程 / 速度,
   再交由原有的定时轨迹去跑(不需要改轨迹算法)。
   ⚠ 速度档同时是 `SetTimedTarget` 里的最短用时门限(Tmin_v), 所以它也会
     影响**数字键 0~9 / z** 的手感 —— 默认 800°/s 与改动前完全一致。 */
#define FOC_APP_SPEED_DEF_DEG_S  800.0f  /* 默认 = 原 POS_TM_VMAX_MECH_DEG_S。
                                            ★ 必须保持 800！数字键的时长是
                                            `Tmin_v = 1.8×D/vmax`, 改成别的值会把
                                            用户调好的手感直接改掉(试过 648 ⇒ 360°
                                            从 0.85s 变成 1.00s)。 */
#define FOC_APP_SPEED_MIN_DEG_S  10.0f
#define FOC_APP_SPEED_MAX_DEG_S  1500.0f /* 实际还受加速度上限限制, 见说明 */

/* 速度档与「时长」的关系: 4 段轨迹的巡航速度 vc ≈ 1.8 × 行程 / 总时长
   ⇒ 给定速度与行程时, 固件自动反算时长 T = 1.8 × 行程 / 速度,
   再交由原有的定时轨迹去跑(不需要改轨迹算法)。 */

typedef struct {
    float torque_a;       /* 力矩档(A), <=0 表示"不改这个" */
    float speed_deg_s;    /* 速度档(°/s), <=0 表示"不改这个" */
} FOC_AppTuning_t;

typedef struct {
    float shunt_ohm;      /* 采样电阻(Ω) */
    float amp_gain;       /* 运放增益(倍) */
    float v_per_a;        /* = shunt × gain, 每安培对应的运放输出电压 */
    float a_per_lsb;      /* ADC 1 LSB 对应多少安培 */
    float v_zero;         /* 零电流时运放输出电压(V) */
    float range_pos_a;    /* 正方向可测上限(A) */
    float range_neg_a;    /* 负方向可测上限(A) */
} FOC_AppHw_t;

/* ---------------------------------------------------------------- */

/* 力矩档 / 速度档: 一次设两个(任一字段 <=0 = 不改) */
uint8_t FOC_App_SetTuning(const FOC_AppTuning_t *cfg);
void    FOC_App_GetTuning(FOC_AppTuning_t *out);

/* 单参数版本 */
void    FOC_App_SetTorque(float amp);
float   FOC_App_GetTorque(void);
void    FOC_App_SetSpeed(float deg_s);
float   FOC_App_GetSpeed(void);

/* 力矩档派生出来的各项实际上限(调试用: 确认档位真的生效)
   力矩档 X 安时: drive=0.68X trim=0.80X damp=0.32X kick=0.80X */
float   FOC_App_GetIqLimitDrive(void);
float   FOC_App_GetIqLimitTrim(void);
float   FOC_App_GetIqLimitDamp(void);
float   FOC_App_GetIqLimitKick(void);

/* ★ 2026-12-06i 运行时调参 —— 只影响定时轨迹的逼近/收尾段, 免烧录。
   approach_damp: 逼近段阻尼倍率(默认 3.00×, 范围 1.00~5.00)
   approach_iq  : 逼近段"只破一格"驱动侧上限(默认 1.30A, 范围 0.60~3.00)
   approach_grd : 逼近段限流的误差门限(默认 35°, 范围 10~60°)
   tail_iq      : 收尾踢驱动侧上限(默认 1.30A, 范围 0.60~3.00) */
void    FOC_App_SetApproachDampMult(float mult);
float   FOC_App_GetApproachDampMult(void);
void    FOC_App_SetApproachIqMax(float amp_a);
float   FOC_App_GetApproachIqMax(void);
void    FOC_App_SetApproachGuardDeg(float deg);
float   FOC_App_GetApproachGuardDeg(void);
void    FOC_App_SetTailIqMax(float amp_a);
float   FOC_App_GetTailIqMax(void);

/* 取走上一段定时轨迹的客观指标(主循环调, 读即清)。返回 1 = 有新数据。
   max_tv   : 本次最大跟踪误差(参考−实际)    单位 0.001°
   max_iq   : 本次最大 |Iqref|              单位 0.001A
   band     : 当时的力矩档                  单位 0.001A
   drive    : 当时派生的驱动侧上限(=0.68×band) 单位 0.001A
   ★ 判据: 若 max_iq ≈ drive 且 max_tv 很大 ⇒ 驱动侧**权限不够**;
           若 max_iq 明显小于 drive    ⇒ 不是权限问题, 是没撞上深齿槽。 */
uint8_t FOC_App_TakeMoveStats(uint8_t motor, int32_t *max_tv_mdeg, int32_t *max_iq_ma,
                              int32_t *band_ma, int32_t *drive_ma);

/* 移动命令。
     target_deg : 目标机械角度(多圈, 可负)
     speed_deg_s: 本次巡航速度(°/s); <=0 ⇒ 用当前速度档
     dur_s      : 本次总时长(s);     >0 ⇒ **优先用时长**(此时忽略 speed)
   返回 1 = 已接受并开始执行; 0 = 参数非法/未初始化(目标无效或已在目标上) */
uint8_t FOC_App_MoveTo(uint8_t mot, float target_deg, float speed_deg_s, float dur_s);

/* 反算: 走 dist_deg 需要多少秒(按当前/给定速度), 用于上位机预估 */
float   FOC_App_EstimateTime(float dist_deg, float speed_deg_s);

/* 硬件链路实测参数(需要传入零电流 ADC 码值, 例如 [ADCR] 里的 offU) */
void    FOC_App_GetHw(uint8_t mot, uint16_t zero_counts, FOC_AppHw_t *out);

/* ---- 只读状态查询(给上层轮询用) ------------------------------------------ */
/* 当前机械角度(多圈、可负)。上电/重新标定后原点会重置, 上层需自己幂等 */
float   FOC_App_GetPos(uint8_t mot);
/* 1 = 已在目标容差内且停住(arrive_ms 消抖已过); 0 = 还在走/已超差 */
uint8_t FOC_App_Arrived(uint8_t mot);
/* 1 = 处于 FAULT 状态(过流/跑飞), 需重新标定(按 'r' 或上层重发标定流程) */
uint8_t FOC_App_IsFault(uint8_t mot);

/* ==========================================================================
 * ★★★ 2026-12-06 (架构评审 P3) 双电机控制门面
 * --------------------------------------------------------------------------
 *  背景: 原来 app.c 除了 49 处直接调 FOC_Control_xxx(), 还直接读
 *        FOC_Control_t 的 ~40 个字段做日志(状态机/三个环/观测器/开环测试…)。
 *        ⇒ "应用层"实际上被 FOC 的内部数据结构焊死, 想动控制层先得改日志。
 *
 *  现在分三类接口把这条缝堵上:
 *    ① **动作**: FOC_App_<Verb>(mot, ...)  —— 全部按电机索引, 实例归 foc 层所有
 *    ② **快照**: FOC_App_GetSnap(mot, &snap) —— 一条结构体覆盖日志要的全部量
 *    ③ **配置**: FOC_App_GetConfig(mot) —— 只暴露纯数据的 FOC_Config_t
 *
 *  ⚠ app 层从此**不持有** FOC_Control_t, 也不再 include foc_control.h。
 * ========================================================================== */

/* 实例生命周期(实例数组在 foc 层内部, 上层拿不到指针) */
void    FOC_App_Attach(uint8_t mot, const FOC_Config_t *cfg); /* 装配配置 + 清状态 */
void    FOC_App_Init(void);          /* 力矩档/速度档回默认(两台共用) */
void    FOC_App_Run(uint8_t mot, float dt_s); /* 20kHz 一拍: 传感器轮询 + 控制环 */

/* 采样链路: ISR 把三相电流写进去 / 主循环把母线电压写进去 */
void    FOC_App_SetPhaseCurrents(uint8_t mot, float iu, float iv, float iw);
void    FOC_App_SetBusVolts(uint8_t mot, float v);

/* 状态机 / 命令 */
FOC_State_t FOC_App_GetState(uint8_t mot);
uint32_t    FOC_App_GetFaultCode(uint8_t mot);
const FOC_Config_t *FOC_App_GetConfig(uint8_t mot);
const char *FOC_App_GetSensorName(void);   /* 位置传感器驱动的名字(日志用) */
uint8_t     FOC_App_IsOpenLoopActive(uint8_t mot);
void    FOC_App_SetEnabled(uint8_t mot, uint8_t en);
void    FOC_App_SetState(uint8_t mot, FOC_State_t st);
/* 只清故障码(+可选设 enabled), 不动状态机 —— 手动盘轴验证等场合用 */
void    FOC_App_ClearFault(uint8_t mot, uint8_t enabled);
/* 强制作到 IDLE: 清故障 + enabled=0 + 关断三相输出(不进 ALIGN) */
void    FOC_App_ForceIdle(uint8_t mot);
void    FOC_App_ClearFaultAndAlign(uint8_t mot, uint8_t reset_target);
void    FOC_App_SetPosTarget(uint8_t mot, float target_deg);
void    FOC_App_SetTimedTarget(uint8_t mot, float target_deg, float dur_s);
void    FOC_App_FlipTorqueDir(uint8_t mot);
void    FOC_App_FlipHallDir(uint8_t mot);

/* 自检 / 手动开环 / 探针 */
void    FOC_App_StartOpenLoopTest(uint8_t mot, float hz, float amp_a, uint32_t dur_ms);
void    FOC_App_StopOpenLoopTest(uint8_t mot, const char *reason);
void    FOC_App_FlipOpenLoopDir(uint8_t mot);
void    FOC_App_StartPwmSmokeTest(uint8_t mot);
void    FOC_App_StartManualTest(uint8_t mot);
void    FOC_App_ManualAdjust(uint8_t mot, float dv, float dhz);
void    FOC_App_SetTorqueProbe(uint8_t mot, float iq_a, uint32_t dur_ms);

/* 到位静音 */
void    FOC_App_SetPwmIdleOff(uint8_t mot, uint8_t en);
uint8_t FOC_App_GetPwmIdleOff(uint8_t mot);       /* 1 = 功能开启 */
uint8_t FOC_App_GetPwmIdleOffActive(uint8_t mot); /* 1 = 当前已关断 */

/* 一拍拆分计时 / 静音事件(都是"读即清", 供主循环打印) */
typedef struct {
    uint32_t pre_avg, pre_max, pre_n;
    uint32_t ang_avg, ang_max, ang_n;
    uint32_t law_avg, law_max, law_n;
    uint32_t cur_avg, cur_max, cur_n;
} FOC_AppSplitProf_t;

void    FOC_App_TakeSplitProf(uint8_t mot, FOC_AppSplitProf_t *out);
uint8_t FOC_App_TakePwmEvent(uint8_t mot, int32_t *pos_mdeg, int32_t *err_mdeg);

/* ---- 运行状态快照(日志/诊断的唯一入口) -------------------------------- */
typedef struct {
    /* 状态机 */
    uint8_t   state;            /* FOC_State_t */
    uint8_t   fault;
    uint32_t  fault_code;
    uint32_t  tick;             /* 控制拍计数 */
    int8_t    torque_dir;
    uint8_t   hall_dir_rev;

    /* 位置 / 角度(全部已换算好, 上层不用再碰观测器) */
    float     mech_deg;         /* 机械角(多圈, °) */
    float     elec_theta_deg;   /* 电流矢量用的电角度(°) */
    float     adv_deg;          /* 扇区内进角(°) */
    float     target_deg;
    float     pos_err_deg;
    float     arrive_tol_deg;
    uint8_t   arrived;
    uint8_t   synced;
    uint8_t   hall_state;
    uint32_t  hall_edge_tick;
    uint8_t   sector;           /* 传感器扇区(霍尔 1..6) */
    float     erpm;             /* 传感器滤波转速(eRPM) */

    /* 电流 / 电压 / 占空比 */
    float     iu, iv, iw, vbus;
    float     id, iq;
    float     iq_ref_applied;   /* 实际施加的 q 轴指令(已乘 torque_dir) */
    float     vd, vq;
    float     du, dv, dw;

    /* 速度环 */
    float     spd_ref_erpm;
    float     spd_erpm;

    /* 位置环诊断 */
    float     pos_integ_a;
    float     pos_erpm;
    float     velpos_erpm;
    float     velwin_erpm;
    uint8_t   move;
    uint16_t  jump_cnt;
    uint8_t   hold;
    uint8_t   give;
    uint8_t   block;
    uint8_t   settle;
    uint8_t   pos_sub;          /* FOC_PosSub_t: 位置环子状态(0=APPROACH 1=TRACK
                                   2=ARRIVED 3=SETTLE) —— 日志里 ps=N */
    uint16_t  hop_cnt;
    uint8_t   timed_phase;      /* 0=无轨迹, 1..9=轨迹段号 */

    /* 定时轨迹诊断 */
    float     td_verr, td_ff, td_trim, td_vobs;

    /* 到位静音 */
    uint8_t   pwm_idle_off;

    /* 开环测试 / 手动开环 */
    uint8_t   ol_active;
    uint8_t   ol_manual;
    float     ol_man_v;
    float     ol_man_hz;
    int8_t    ol_dir;
    float     ol_theta_deg;
    float     ol_i_meas;
    float     ol_v_amp;
    uint32_t  ol_tick;
    uint8_t   ol_phase;
} FOC_AppSnap_t;

void    FOC_App_GetSnap(uint8_t mot, FOC_AppSnap_t *out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_APP_H */
