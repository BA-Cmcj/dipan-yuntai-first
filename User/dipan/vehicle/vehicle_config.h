/**
 * vehicle_config.h — 本工程唯一调参入口
 *
 * 舵轮底盘：4 个模组，每个模组 = 1×M3508 驱动（速度环）+ 1×GM6020 转向（角度环）。
 * 模组顺序 / 电机 ID（两种电机相同，控制层和电机层共用这个下标）：
 *   下标 0 = 左上（左前/FL）ID1，1 = 左下（左后/RL）ID2，
 *   2 = 右后（RR）ID3，3 = 右前（FR）ID4
 * CAN：**8 颗电机全在 FDCAN1 一条总线**（2026-12-10 用户确认；FDCAN2 不用了）。
 *      转向控制 0x1FF、驱动控制 0x200，反馈 0x201..0x204（3508）/ 0x205..0x208（6020）。
 *      物理引脚在 Core/Src/fdcan.c 的 HAL_FDCAN_MspInit 里（PD0/PD1）。
 *
 * 分三段：
 *   1. 电机层参数（执行层用）
 *   2. 遥控 -> x/y/w（vehicle.c 的遥控段用）+ 模式滑块三档（0=跟随关闭/老方法旋转、1=跟随、2=准备/底盘不启用）
 *   3. 车体数学参数（vehicle_math.c 的逆解/限幅/斜坡用）
 */
#ifndef __VEHICLE_CONFIG_H
#define __VEHICLE_CONFIG_H

/* ==========================================================================
 *  1. 电机层参数（执行层用）
 * ========================================================================== */

/* 模组数量 = 每路电机数量；一帧最多 4 个槽位 */
#define VEH_MODULE_COUNT            4

/* ---------------- 驱动 M3508（速度环，输出电流）----------------
 * 输出 = KP*误差 + KI*∫误差 + KD*微分，误差单位是转子 rpm。
 *   KP：跟得快慢，大了抖；KI：消静差，大了过冲；KD 一般 0。
 *   I_BAND（积分分离带）：|误差| > I_BAND 时不积分，防堵转/大误差积分饱和。
 * 负载预调：轮子承重 + 减速箱摩擦，负载比空载大，速度环需要更大 KP/KI 才不
 *   掉速/不软；先按麦轮带载实测的 6/25 预调，实车再手调（抖降 KP、掉速升 KI）。 */
#define M3508_OUT_LIMIT             13000       /* ±13000 ≈ ±15.9A（协议上限 16384） */
#define M3508_SPEED_KP              16.0f
#define M3508_SPEED_KI              32.0f
#define M3508_SPEED_KD              0.0f
#define M3508_SPEED_I_BAND          2000.0f     /* 积分分离带（转子 rpm），要给宽 */

/* ---------------- 转向 GM6020（角度环，输出电压）----------------
 * 外环角度 PI（误差是编码器计数，输出是目标 rpm） + 内环速度 PI + 前馈。
 *   GM6020_ANGLE_*：角度环，误差 1 编码器计数（≈0.044°）给多少 rpm；
 *   GM6020_SPEED_*：速度环（单位 rpm）；
 *   FF_GAIN 前馈：1 rpm 直接给多少电压，减少 PI 压力；
 *   ANGLE_MAX_RPM：角度环输出给速度环的最大转速（转向快慢上限）；
 *   OUT_LIMIT：电压限幅。
 * 负载预调：转向轴上挂着轮子，地面摩擦/负载比空载大，角度环 KI 要能顶过静摩擦
 *   （0.05 -> 0.10），KP 略加硬一点；速度环 KI 也加大抗负载掉速。
 *   先预调，实车再手调（到位慢升 KP，抖/过冲降 KP/KI）。 */
#define GM6020_OUT_LIMIT            24000       /* ±24000 ≈ ±19.2V（协议上限 30000） */
#define GM6020_FF_GAIN              94.0f       /* 前馈：1 rpm 约需多少电压（30000/320） */
#define GM6020_SPEED_KP             100.0f
#define GM6020_SPEED_KI             360.0f
#define GM6020_SPEED_KD             0.0f
#define GM6020_SPEED_I_BAND         25.0f       /* 积分带（rpm） */
#define GM6020_ANGLE_KP             0.08f
#define GM6020_ANGLE_KI             0.20f
#define GM6020_ANGLE_KD             0.0f
#define GM6020_ANGLE_I_BAND         80.0f       /* 积分带（编码器计数） */
#define GM6020_ANGLE_MAX_RPM        200         /* 角度环输出的目标转速上限 */

/* ==========================================================================
 *  2. 遥控 -> x/y/w（vehicle.c 的遥控段用）
 * ========================================================================== */

/* 摇杆轴下标：g_rc.axes[0..3] = 左X / 左Y / 右X / 右Y（rc-tune 面板的四个轴） */
#define VEH_AXIS_VX                 3       /* 右摇杆 上/下：推上 = 前进 */
#define VEH_AXIS_VY                 2       /* 右摇杆 左/右：推右 = 右移 */
#define VEH_AXIS_W                  0       /* 左摇杆 左/右：推右 = 右转（顺时针） */

 /* 车动反了/遥控接反了就改对应符号。 */
#define VEH_VX_SIGN                 (+1.0f)
#define VEH_VY_SIGN                 (-1.0f)
#define VEH_W_SIGN                  (-1.0f)

//看拼音
#define siqu                        60

//使能判定相关
#define VEH_ARM_SLIDER              0
#define VEH_ARM_LEVEL               1

/* ---------------- 遥控模式滑块：三档 0/1/2（跟随开关 + 准备档；与云台共用同一滑块）----------------
 * 滑块 VEH_FOLLOW_SLIDER（= rc-tune“滑块 2”/通道 1；值 0/1/2；通道 0 是行驶开关 VEH_ARM_SLIDER）：
 *   0 = 跟随关闭：底盘旋转仍由遥控左摇杆 X 控制（老方法；此时云台在 gimbal 里锁定保持当前绝对角、不吃左摇杆，所以 X 只转底盘）；
 *                  底盘使能仍 = g_rc.enabled + 滑块 0；平移 x/y 照常。
 *   1 = 跟随    ：底盘旋转 w 由 4310 单圈绝对编码角相对初始值（gimbal_config.h 的 GIMBAL_ENCODER_HOME_DEG；
 *                  方向用 GIMBAL_ENCODER_SIGN）的偏差给：|偏差| <= VEH_FOLLOW_DEADZONE_DEG(2°) -> w=0（死区内停）；
 *                  >= VEH_FOLLOW_FULL_DEG(90°) -> 满档（同遥控满杆 w=±1）；中间线性 (|偏差|-DZ)/(FULL-DZ)；
 *                  云台照常吃左摇杆 X（转云台），底盘追编码角；上电/使能归位完成（g_gimbal_homed=1）后才生效，
 *                  未归位/失能/掉线/归位中 w=0（不退回老方法）。平移 x/y 始终遥控，不受影响。
 *   2 = 准备    ：只有云台受遥控（和档 1 一样吃左摇杆 X）；**底盘不启用**（arm 滑块 0 拨上也不动，平移/旋转都不动；
 *                  Remote 层直接把 enable 清 0 -> stop_all）。
 * 其它值（>2）：按准备处理（云台吃遥控、底盘不启用）。
 * 12-20 01:xx 用户要求：把跟随死区加回来，设 2°（此前 12-20 00:xx 曾去掉死区 + STOP 0.1° + 纯自转收尾线性；
 *   现恢复为死区 2° + 原逆解/300 rpm 下限：停稳残差在 2° 内（通常 0.5–2°），不再做 <300 rpm 低速收尾/0.1° 停稳）。
 * VEH_FOLLOW_SLIDER/LEVEL/PREP 必须与 gimbal_config.h 的 GIMBAL_MODE_SLIDER/HOLD/FOLLOW/PREP 一致（vehicle.c 有静态断言）。
 * 代码见 vehicle.c 的 follow_w() / remote_to_command()；旧仿真依据 tmp/chassis_follow_sim.md（F90/DZ3）与 tmp/follow_trim_sim.md（已废）。 */
#define VEH_FOLLOW_SLIDER           1       /* 模式滑块通道 = rc-tune“滑块 2”/通道 1（0=行驶开关）；与 GIMBAL_MODE_SLIDER 一致 */
#define VEH_FOLLOW_LEVEL            1       /* 档位 1 = 跟随（1 <= 档位 < VEH_PREP_LEVEL）；0 = 老方法；>=2 = 准备/底盘不启用 */
#define VEH_PREP_LEVEL              2       /* 档位 2 = 准备：只有云台受控，底盘不启用（arm 拨上也不动） */
#define VEH_FOLLOW_DEADZONE_DEG     2.0f    /* 初始编码角死区（°）：|偏差| <= 此值 w=0 停（用户 12-20 01:xx 要求加回，设 2°；原 3°） */
#define VEH_FOLLOW_FULL_DEG         45.0f   /* 偏差 >= 此值用满档（°）；死区..此值线性 (|偏差|-DZ)/(FULL-DZ)（逆解约 64° 已到 2000 rpm） */

/* ==========================================================================
 *  3. 车体数学参数（vehicle_math.c 用；参数名照控制草图）
 * ========================================================================== */

/* k：旋转权重（草图 k） */
#define VEH_K                       2.0f

/* 3508 轮速上下限（转子 rpm，同麦轮口径） */
#define VEH_RPM_MIN                 300
#define VEH_RPM_MAX                 2900

/* 上电/使能归位角度（度，0..3 = FL/RL/RR/FR）：每次使能四轮先转到各自这个角。
 * 用现在调好的值，别动。 */
#define VEH_6020_HOME_DEG           { +285.0f, +75.0f, +15.0f, +195.0f }   //上电角度

#define VEH_6020_THETA_ZERO_DEG     { +330.0f, +30.0f, +55.0f, +150.0f }   //四轮方向坐标零点判定角度

#define VEH_HOMING_DONE_DEG         2.0f   //归位最大偏差角度



/* 斜坡（rpm/s）：3508 目标每拍按这个步长逼近（正常加减速）；换向时直接给目标、不过斜坡。 */
#define VEH_RPM_ACCEL               3800.0f
#define VEH_RPM_DECEL               3300.0f

/* 控制周期（s）：1kHz */
#define VEH_CTRL_DT_S               0.001f

/* 模组装反了改 -1（顺序 0..3）：
 *   VEH_6020_SIGN：转向电机方向（正角度 = 俯视逆时针转到目标朝向）
 *   VEH_3508_SIGN：驱动轮方向（正 rpm = 轮子往车体 +x 方向滚）
 * 暂定全部正转（实车数据缺），装反了再改。 */
#define VEH_6020_SIGN               { +1.0f, +1.0f, +1.0f, +1.0f }
#define VEH_3508_SIGN               { +1.0f, +1.0f, +1.0f, +1.0f }

#endif /* __VEHICLE_CONFIG_H */
