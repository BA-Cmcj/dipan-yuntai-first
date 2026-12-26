/**
 * gimbal_config.h — 云台（大 yaw）唯一调参入口
 *
 * 世界系 PD/PI 力矩控制：位置环 P/I + 摇杆前馈 + 关节摩擦前馈 -> DM4310 MIT t_ff；
 * DM4310 MIT kd 只做世界角速度阻尼；摇杆积分虚拟目标角（±180，逆时针为正）。
 * 底盘角速度由 陀螺 yaw 角速度 − SIGN×4310 相对角速度 估计；高精度陀螺由 imu 层上电自动配置。
 */
#ifndef __GIMBAL_CONFIG_H
#define __GIMBAL_CONFIG_H

/* ===== 电机层 ===== */
#define DM4310_CAN_ID               0x02U    /* 控制帧 ID；反馈按 DATA[0] 低 4 位识别 */
#define DM4310_FEEDBACK_TIMEOUT_MS  20U      /* 反馈超时（ms） */

/* MIT 编码量程 */
#define DM4310_P_MIN                (-3.14f)   /* 位置（rad） */
#define DM4310_P_MAX                ( 3.14f)
#define DM4310_V_MIN                (-30.0f)   /* 速度（rad/s） */
#define DM4310_V_MAX                ( 30.0f)
#define DM4310_KP_MIN               0.0f
#define DM4310_KP_MAX               500.0f
#define DM4310_KD_MIN               0.0f
#define DM4310_KD_MAX               5.0f
#define DM4310_T_MIN                (-10.0f)   /* 力矩（Nm） */
#define DM4310_T_MAX                ( 10.0f)

#define GIMBAL_MIT_KD               2.0f     /* MIT 速度增益 = 世界角速度阻尼 Kd（Nm/(rad/s)）；速度模式 v_des 做底盘补偿 */

/* ===== 陀螺仪与摇杆 ===== */
#define GIMBAL_IMU_INDEX            0U       /* 云台 yaw 用哪路 HI226：0 = USART2，1 = UART8 */
#define GIMBAL_AXIS_YAW             0        /* 左摇杆左右轴 */
#define GIMBAL_YAW_SIGN             (-1.0f)  /* 推右 = 顺时针（目标角减小）；转反了改 +1 */
#define GIMBAL_MOTOR_SIGN           1.0f     /* 正指令使陀螺 yaw 增大（逆时针）；反了改 -1 */
#define GIMBAL_DEADZONE             60       /* 摇杆死区（±1000 量程） */

/* ===== 虚拟目标 / 位置环 / 保护 =====
 * 误差 e = wrap(θt − 陀螺 yaw)；位置环输出力矩：τ_pos = KP_NM_PER_RAD×e(rad) + 积分(Nm)。
 * 死区内 P=0、积分冻结、目标保持；停杆不再叠加高增益刹车（阻尼由 MIT_KD 提供）。 */
#define GIMBAL_YAW_RATE_DPS         280.0f   /* 满杆目标积分速率（°/s） */
#define GIMBAL_VIRTUAL_DEADZONE_DEG 0.5f     /* 位置死区（°）：死区内 P=0、不积分 */
#define GIMBAL_POSITION_KP_NM_PER_RAD   30.0f /* 位置环 P（Nm/rad） */
#define GIMBAL_POSITION_KI_NM_PER_RAD_S 12.0f /* 位置环 I（Nm/(rad·s)） */
#define GIMBAL_INTEGRAL_MAX_NM      1.5f     /* 积分力矩上限（Nm）；到上限且基本不动判堵转 */
#define GIMBAL_LOCK_ANGLE_DEG       90.0f    /* 目标/实际真实差 ≥ 90° -> 保护（目标=实际、清积分） */
#define GIMBAL_LOCK_SPEED_DPS       2.0f     /* 停稳/基本不动阈值（°/s） */
#define GIMBAL_BLOCKED_CONFIRM_MS   500U     /* 积分到上限且基本不动持续该时间（ms）-> 判被挡住 */

/* ===== 4310 编码器归位 / 底盘跟随初始值 ===== */
#define GIMBAL_ENCODER_HOME_DEG      -150.0f /* 归位目标编码角（°，单圈相对底盘） */
#define GIMBAL_ENCODER_SIGN          (+1.0f) /* 编码角增大对应陀螺 yaw 增大（逆时针）；反了改 -1 */
#define GIMBAL_HOMING_STEP_MAX_DEG   2.0f    /* 归位目标相对实际的最大偏差（°），必须 < LOCK_ANGLE */
#define GIMBAL_HOMING_DONE_DEG       0.4f    /* 归位完成容差（°） */
#define GIMBAL_HOMING_KP_NM_PER_RAD  50.0f   /* 归位位置环 P（Nm/rad） */
#define GIMBAL_HOMING_KI_NM_PER_RAD_S 10.0f  /* 归位位置环 I（Nm/(rad·s)） */
#define GIMBAL_HOMING_BOOST_NM       0.4f    /* 归位近目标助推力矩（Nm） */
#define GIMBAL_HOMING_BOOST_RANGE_DEG 2.0f   /* 近目标助推范围：DONE < |误差| ≤ 此值（°） */
#define GIMBAL_HOMING_PROGRESS_DEG   0.5f    /* 无进展判据：编码差需缩小的量（°） */
#define GIMBAL_HOMING_STALL_IGNORE_DEG 2.0f  /* 近目标不计无进展的阈值（°）：|编码差| ≤ 此值交给超时 */
#define GIMBAL_HOMING_STALL_MS       1500U   /* 无进展早退（ms），仅 |编码差|>STALL_IGNORE_DEG */
#define GIMBAL_HOMING_TIMEOUT_MS     4000U   /* 归位超时（ms） */

/* ===== 速度/摩擦前馈 ===== */
#define GIMBAL_SPEED_CMD_MAX_DPS     500.0f  /* MIT v_des 指令上限（°/s；world 260 + 底盘转动余量） */
#define GIMBAL_FRICTION_FF_NM        0.28f   /* 关节库仑摩擦前馈（Nm，按期望关节速度方向；台架辨识后调） */
#define GIMBAL_FRICTION_FF_VISC_NM_PER_RAD_S 0.02f /* 关节粘滞摩擦前馈（Nm/(rad/s)） */
#define GIMBAL_FRICTION_FF_MIN_DPS   6.0f    /* 摩擦前馈开启阈值：|期望关节相对速度| 低于此值关闭，避免静止噪声误触发 */
#define GIMBAL_FRICTION_FF_SOFT_DPS  10.0f   /* 摩擦前馈 ramp 到满值速度（°/s）：MIN..SOFT 线性上升 */
#define GIMBAL_CTRL_DT_S             0.001f
#define GIMBAL_DEG_TO_RAD            0.017453292519943295f

/* ===== 模式滑块（与底盘 VEH_FOLLOW_SLIDER 共用）===== */
#define GIMBAL_MODE_SLIDER           1U      /* 通道 1（rc-tune “滑块 2”） */
#define GIMBAL_MODE_HOLD             0U      /* 0：跟随关闭，云台锁定当前绝对角、不吃遥控 */
#define GIMBAL_MODE_FOLLOW           1U      /* 1：跟随，云台吃遥控 */
#define GIMBAL_MODE_PREP             2U      /* 2：准备，云台吃遥控、底盘不启用 */

#endif /* __GIMBAL_CONFIG_H */
