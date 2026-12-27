/**
  ******************************************************************************
  * @file    motor_config.h
  * @brief   【电机 + 控制参数】—— 换电机 / 换采样链路 / 调控制量只改这里。
  ******************************************************************************
  *
  *  ★ 2026-12-06 从 board_config.h 拆出来的两个文件:
  *
  *      motor_config.h   电机本体与控制参数   ← **本文件**, 不含任何 HAL/CMSIS
  *      board_config.h   芯片与板级硬件(PIN/外设句柄/DMA/定时器/串口)
  *
  *    拆分的目的(见架构评审 P2):
  *      · 换芯片只需动 board_config.h + Core/bsp/ 下的文件(本文件一个字不用改);
  *      · 换电机只需动本文件(引脚/外设完全不用看);
  *      · 纯算法层(foc/pid/transform/…)可以只 include 本文件就拿全参数,
  *        不会被拖进 stm32g4xx_hal.h —— 这正是"分层方便换芯片"的前提。
  *
  *    ⚠ 依赖方向: board_config.h → motor_config.h (单向)。
  *      本文件**不许** include board_config.h / main.h / 任何 HAL 头。
  *
  ******************************************************************************
  */
#ifndef __MOTOR_CONFIG_H__
#define __MOTOR_CONFIG_H__

/* ==========================================================================
 * 1) 电机数量
 *    0 = 电机 A(TIM1/ADC1+2/OPAMP1..3/TIM2 霍尔)
 *    1 = 电机 B(TIM8/ADC5+4/OPAMP4..6/TIM5 霍尔)
 *    (具体的 TIM/ADC/OPAMP/TIM 编号属于板级信息, 见 board_config.h)
 * ========================================================================== */
#define CFG_MOTOR_NUM             2

/* ==========================================================================
 * 2) 电机本体标定(实测值, 换电机才需要改)
 *    两个电机按同一型号配置; 若两台电机/采样链路不同, 在 app.c 的
 *    App_ConfigDefaults() 里按电机索引分别覆盖即可。
 * ========================================================================== */
#define CFG_MOTOR_POLE_PAIRS      4         /* 4 对极(42BLH90) */
#define CFG_MOTOR_RS_OHM          0.52f     /* 相电阻(同时用于推导电流环 kp/ki, 见第 4 节) */
#define CFG_HALL_DIR_REV          1         /* 霍尔相序方向(实测唯一稳定组合) */

/* ---- ★ 2026-12-27: 由极对数自动推导的换算常数 ----------------------------
   换电机只改 CFG_MOTOR_POLE_PAIRS, 下面三个会跟着变, 不用再去 foc_control.c 里
   找写死的 1.5f(=6/4 对极) / 15.467。

     1 eRPM = 1 电周期/分钟 = (360/pp) 机械度/分钟 = (6/pp) 机械度/秒
     1 个霍尔扇区 = 1/6 电周期 = (60/pp) 机械度

   实测核对: pp=4 ⇒ 1.5 机械度/s per eRPM、15.0 机械度/扇区(实测平均 15.47)。 */
/* ★ 2026-12-27p: 提成"按极对数入参"的宏 —— 两台电机可以不同型号, foc_control.c
   里的运行期换算一律传 config->pole_pairs 进来; 下面三个不带参的版本只是
   "基准电机"的值(别在新代码里用)。 */
#define CFG_MECH_DEG_S_PER_ERPM_PP(pp)  (6.0f / (float)(pp))
#define CFG_ERPM_PER_MECH_DEG_S_PP(pp)  ((float)(pp) / 6.0f)
#define CFG_SECTOR_DEG_MECH_PP(pp)      (60.0f / (float)(pp))
#define CFG_MECH_DEG_S_PER_ERPM   CFG_MECH_DEG_S_PER_ERPM_PP(CFG_MOTOR_POLE_PAIRS)
#define CFG_ERPM_PER_MECH_DEG_S   CFG_ERPM_PER_MECH_DEG_S_PP(CFG_MOTOR_POLE_PAIRS)
#define CFG_SECTOR_DEG_MECH       CFG_SECTOR_DEG_MECH_PP(CFG_MOTOR_POLE_PAIRS)

/* ---- ★ 2026-12-27p: 每台电机一份的「电机本体」参数 ------------------------
   上面 CFG_MOTOR_* 是"两台同型号"时的基准; 需要两台不同型号时在下面按电机覆盖
   (App_ConfigDefaults() 里按 mot 装配进 FOC_Config_t, 下游全部走 config 字段)。

   ⚠⚠ 临时测试开关: CFG_M2_NEW_MOTOR_TEMP
       1 = 电机 2 用新电机(20 对极 / 1.45Ω)  —— 只为验证双电机能同时跑
       0 = 两台都用上面的基准(42BLH90)       —— 原状态
     测完把它改回 0 重新编译 = 完全恢复, 不用动任何别的文件。
     注意: 新电机 20 对极 + 3 霍尔 ⇒ 1 扇区 = 60/20 = 3° 机械(基准是 15.47°),
     POS_ACCEPT_BAND_DEG(8°) 这类按 15.47° 齿槽定的门槛对它不成立 —— 这一版只能
     验"能使能/能转/不报故障", 到位精度别当指标。 */
#define CFG_M2_NEW_MOTOR_TEMP     1

#define CFG_M1_POLE_PAIRS         CFG_MOTOR_POLE_PAIRS
#define CFG_M1_RS_OHM             CFG_MOTOR_RS_OHM
#define CFG_M1_HALL_DIR_REV       CFG_HALL_DIR_REV
/* 轨迹前馈/逼近段的"电机本体"参数 —— 基准机(42BLH90)的实测值, 与 foc_control.c
   里原来写死的那组逐位相同(改 per-motor 之前它们在 foc_control.c 顶部)。 */
#define CFG_M1_TM_K_DEG_S2_PER_A  10000.0f   /* 1A ≈ 10000 °/s² 机械 */
#define CFG_M1_TM_FRIC_STATIC_A   1.45f      /* 破黏(静摩擦)等效电流 */
#define CFG_M1_TM_FRIC_SLIDE_A    0.35f      /* 滑动摩擦等效电流 */
#define CFG_M1_TM_FF_LAG_DEG      2.0f       /* 逼近段前馈 lag 门限(机械°) */
#define CFG_M1_TM_VAPP_DEG_S      28.0f      /* 逼近段起始速度(机械°/s) */
/* ★★ 2026-12-28 (方案B 精调) 逼近段(creep)静摩擦前馈值(A)
   = 逼近段 feed-forward 的**上限**(min(FRIC_STATIC, 本值)), 只作用于 hw==0 的
     creep 段(见 foc_control.c 的 POS_TM_APPROACH_STATIC_FF)。
   为什么不能直接用 FRIC_STATIC(27y 实测): M1 的 1.45A > 逼近段限流
     s_appr_iq_max(1.30A) ⇒ 整个 creep 段一直顶在限流上(日志
     `[TM] approach cap: dem=1307mA -> 1300mA (verr=8439mdeg)`), 一破黏就带
     1.30A 滑过目标 ⇒ 落点从 0.01° 变成 **+3.53° 过冲**(brake 700mA @ -2.99°)。
   取值规则: 要**略低于/贴近**本机的破黏电流(否则"顶限流→窜一格"), 又要尽量高
     (前馈越高, 破黏越早, "停在齿槽里等"的时间越短)。
     · M1(42BLH90, 破黏实测 1.15~1.45A) ⇒ **1.05A**(28b 试过 1.15A, 已回退)
       · 1.05A 实测(28a, t0 反向): 落点 -0.007° / -0.067° 很准, 但转子在
         15.47°(1 齿槽)处"等"了整整 1.8s 才在轨迹结束的尾踢那一拍跳一格 −−
         因为 creep 段净电流只有 ff+trim+damp ≈ ff+0.05(damp 用 vobs≈-59°/s
         抵掉了 trim 0.03A/°, 见 foc_control.c ③): 1.05+0.05 够不到破黏。
       · 1.15A 实测(28b, t3600 正向): **退步** —— 一进 creep 段就顶到 1.30A
         限流(`approach cap dem=1300mA (verr=21157mdeg)`), 窜 30.6°、超前后
         被 trim 拉回 3583.33, 再顶 1.30A 窜到 3606.47:
         落点 **+6.47° 过冲**、max|Iqref| 2.15A(28a 是 1.63A)、max|tv| 43.9°
         (28a 17.8°), brake 700mA 也拦不住。
       · 1.30A 实测(27y, = 逼近段限流): +3.53° 过冲。
       ⇒ 结论: "让 M1 提前破黏"这条路不成立 —— 破黏后就带 1.3A 窜一整格
         齿槽, 精度立刻崩。**1.05A 是实测最优点, 保持**。
     · M2(新电机, 破黏 ~0.73~0.80A, 逼近段限流对它不生效) ⇒ 0.85A = 原值
       (27y 实测 tv 全程 ±0.6°, 落点 -0.68°/-0.067°)
   回退: 把本值改成和 CFG_Mx_TM_FRIC_STATIC_A 相同 = 27y 的"直接给静摩擦"。 */
#define CFG_M1_TM_APP_FF_A        1.05f
/* 到位容差(机械°)。原来是 foc_control.c 里写死的 8.0°(= 15.47° 齿槽的一半);
   20 对极的 M2 只有 3°/扇区, 8° 相当于 2.7 个扇区 ⇒ 差 6° 就判"到位"静音
   (实测落点 29994.06 / 目标 30000)。M2 取 2°(≈ 2/3 扇区)。
   ⚠ 这个值同时被 POS_ACCEPT_BAND_DEG / POS_HOLD_IN_DEG 夹取(取小者), 所以改它
     这些"无声接受带/静默死区"会跟着收。 */
#define CFG_M1_ARRIVE_TOL_DEG     8.0f
#if (CFG_M2_NEW_MOTOR_TEMP != 0)
/* ★ 2026-12-27 实测(不是 1 对极!): 当前 pp=1 时发 t3600(=10 个电周期)轴只转
   ~180° ⇒ 10/0.5 = 20 对极; 交叉验证: 'c' 手动盘轴一圈数到 114 个霍尔边沿
   = 19 个电周期(≈0.95 圈, 手转得不整) ⇒ 也是 ~20。 */
#define CFG_M2_POLE_PAIRS         20U
#define CFG_M2_RS_OHM             1.45f
/* ★ 2026-12-27(实测): 新电机 I-F 拖转(正向)时霍尔报 -106eRPM ⇒ 霍尔相序与驱动
   方向相反 ⇒ dir_rev 要 0。不改它的话闭环一接手就把矢量反着转, 转子被锁死:
   日志里 2.3A 连续 5s 一个霍尔边沿都没有, [TM] max|tv|=325°, DRIVE SATURATED。
   (现场也可以先按 'x' 选 M2 → 'D' → 'r' 验证, 这里就是把它固化下来。) */
#define CFG_M2_HALL_DIR_REV       0U
/* ★ 2026-12-27u: 轨迹前馈/逼近段的"电机本体"参数(每台一份, 见 foc_types.h 的
   tm_* 字段)。基准机 42BLH90 的值就是下面 M1 那组(与改前逐位相同);
   M2 这组是按 20 对极小电机的日志初标(还要上机微调):
     · 破黏: 实测 ff 爬到 ~0.73A 才动 ⇒ 静摩擦取 0.85, 滑动取 0.20;
     · K(1A ≈ ?°/s² 机械): 由 t360 的减速段反推 指令 a_ff=-5800°/s² 实测 -2270°/s²
       ⇒ ≈ 4000, 取 5000 起步;
     · FF_LAG_DEG: 旧 2.0° 是按 15.47° 齿槽定的, 这台 1 扇区只有 3° ⇒ 取 0.4°;
     · VAPP: 先与基准相同(28°/s), 这是"目标附近慢速"的直接旋钮。 */
#define CFG_M2_TM_K_DEG_S2_PER_A  5000.0f
#define CFG_M2_TM_FRIC_STATIC_A   0.85f
#define CFG_M2_TM_FRIC_SLIDE_A    0.20f
#define CFG_M2_TM_FF_LAG_DEG      0.4f
#define CFG_M2_TM_VAPP_DEG_S      28.0f
#define CFG_M2_TM_APP_FF_A        0.85f     /* = FRIC_STATIC(新电机破黏 ~0.73~0.80A) */
#define CFG_M2_ARRIVE_TOL_DEG     2.0f      /* 20 对极: 1 扇区 3°, 取 2°(约 2/3 扇区) */
#else
#define CFG_M2_POLE_PAIRS         CFG_MOTOR_POLE_PAIRS
#define CFG_M2_RS_OHM             CFG_MOTOR_RS_OHM
#define CFG_M2_HALL_DIR_REV       CFG_HALL_DIR_REV
#define CFG_M2_TM_K_DEG_S2_PER_A  CFG_M1_TM_K_DEG_S2_PER_A
#define CFG_M2_TM_FRIC_STATIC_A   CFG_M1_TM_FRIC_STATIC_A
#define CFG_M2_TM_FRIC_SLIDE_A    CFG_M1_TM_FRIC_SLIDE_A
#define CFG_M2_TM_FF_LAG_DEG      CFG_M1_TM_FF_LAG_DEG
#define CFG_M2_TM_VAPP_DEG_S      CFG_M1_TM_VAPP_DEG_S
#define CFG_M2_TM_APP_FF_A        CFG_M1_TM_APP_FF_A
#define CFG_M2_ARRIVE_TOL_DEG     CFG_M1_ARRIVE_TOL_DEG
#endif

/* ---- 霍尔扇区表来源 -------------------------------------------------------
   1 = 用 angle_observer.c 里的**实测标定表**(当前这台电机/这块霍尔板实测得到,
       扇区宽度 57.7°~64.3° 电角度, 不是理论 60° 均分);
   0 = 用**理想 60° 均分表**(理论扇区中心 30/90/150/210/270/330)。
       换电机/换霍尔板时先用这个起步跑通, 再用 'c' 键手动盘轴实测后再切回 1。
   ⚠ 扇区表是**电角度**的, 与极对数无关 —— 它只跟霍尔安装相位/接线顺序有关,
     所以换极对数不需要改它。 */
#define CFG_HALL_TABLE_MEASURED   1

/* ==========================================================================
 * 3) 相电流采样链路(运放 + ADC 标定)
 *    采样电阻 R_shunt = 10mΩ, 内部运放 PGA 增益 ×8 ⇒ 灵敏度 0.08 V/A。
 * ========================================================================== */
#define CFG_SHUNT_R_OHM           0.01f     /* 采样电阻 */
#define CFG_OPAMP_GAIN            8.0f      /* 运放(内部 PGA)增益 */
#define CFG_ADC_VREF              3.3f
#define CFG_ADC_RESOLUTION        4096
#define CFG_CURRENT_SIGN          (-1.0f)   /* 电流采样极性 */
#define CFG_VBUS_DIVIDER          16.5f     /* 母线分压比(万用表实测 24V 标定) */

/* ==========================================================================
 * 4) 保护 / 启动 / 控制默认参数
 * ========================================================================== */
#define CFG_OVER_CURRENT_A        6.0f      /* 过流门限(相电流峰值) */
#define CFG_ALIGN_CURRENT_A       2.0f
#define CFG_STARTUP_CURRENT_A     2.5f
#define CFG_STARTUP_HZ            6.0f
#define CFG_IQ_RAMP_A_S           2.0f      /* q 轴电流指令斜坡 */

/* ---- ★ 2026-12-27: 电流环 PI —— 由相电阻自动推导(原来是按 0.52Ω 手调的) ------
   改动历史: 这两个增益原先写死在 foc_control.c 的 CurrentLoop_Init(..., 0.010f,
   0.300f, ...) 里, 是按这台电机(0.52Ω)手工试出来的; 换电机时 CFG_MOTOR_RS_OHM
   改了也没用(那时候它只是个没人引用的“文档值”)。

   推导: kp 的量纲是 duty/A, 被控对象直流增益 K = Vbus/R (A/duty),
        环路增益 = kp·K。实测 0.8 稳定、4.8 严重过冲(见 foc_control.c 的历史注释),
        取 0.46。⇒ kp = 0.46 × R / Vbus_nominal。
        ki 取 kp × 30 (积分零点 30 rad/s, 远低于电流环带宽, 不会振)。
   实测核对(R=0.52, Vbus=24): kp=0.00997 ki=0.299 —— 与原来手调的 0.010/0.300 一致。 */
#define CFG_BUS_NOMINAL_V         24.0f
#define CFG_CURR_LOOP_GAIN        0.46f     /* kp·(Vbus/R) 的目标环路增益 */
/* ★ 2026-12-27p: 下面两个宏现在只是"基准电机"的参考值 —— 真正初始化时
   FOC_Control_Init() 会用**本台电机**的 config->rs_ohm 现算(两台可不同):
       kp = CFG_CURR_LOOP_GAIN * rs_ohm / CFG_BUS_NOMINAL_V;  ki = kp * 30 */
#define CFG_CURR_LOOP_KP          (CFG_CURR_LOOP_GAIN * CFG_MOTOR_RS_OHM / CFG_BUS_NOMINAL_V)
#define CFG_CURR_LOOP_KI          (CFG_CURR_LOOP_KP * 30.0f)

/* ⚠ 换电机时**仍需重新实测**的量(无法由参数推导, 都在 foc_control.c 顶部的 POS_* 区):
     · POS_TM_K_DEG_S2_PER_A   "1A ≈ ? 度/s²"  (惯性/转矩常数, 观测器模型的核心系数)
     · POS_TM_FRIC_STATIC_A / POS_TM_FRIC_SLIDE_A   破静摩擦 / 滑动摩擦等效电流
     · 位置环的门槛(单位是机械度): arrive_tol(8°)、POS_ACCEPT_BAND_DEG、
       POS_HOLD_IN/OUT_DEG、POS_SOFT_ZONE_DEG、POS_TM_APPROACH_GUARD_DEF_DEG …
       这些是按“1 个齿槽 = 15.47° 机械”的倍数定的, 换极对数后扇区宽度变了
       (pp=1 ⇒ 60°/扇区), 必须按新扇区宽重新推一遍(见 POS_SECTOR_DEG)。
     · CFG_OVER_CURRENT_A / CFG_ALIGN_CURRENT_A / CFG_STARTUP_CURRENT_A 按新电机的额定电流复核。
   位置/速度环的调参量属于“纯算法参数”, 统一放在 foc_control.c 顶部的 POS_* 宏里
   (包括数字键默认时长 FOC_POS_DEFAULT_TM_S), 本文件只管“电机/采样链路”。 */

/* ==========================================================================
 * 5) 自检快捷键用的测试参数
 * ========================================================================== */
#define CFG_OL_TEST_HZ            15.0f     /* 开环 V/f 测试电频率 */
#define CFG_OL_TEST_AMP_A         1.0f      /* 开环 V/f 合成电流 */
#define CFG_OL_TEST_MS            10000U    /* 自动停止时间 */

#endif /* __MOTOR_CONFIG_H__ */
