# YAYA-duolun2 — 云台工程（双 HI226 + 大 yaw DM4310 + 四舵轮底盘）（这里写的一坨，AI还是不靠谱呃啊）

STM32H723VGT6。当前部分：**两路 HiPNUC HI226 陀螺仪**（USART2/UART8，DMA 接收，出 yaw + yaw 角速度）、
**云台大 yaw 达妙 DM4310**（FDCAN2，MIT 模式速度控制，陀螺仪闭环）、**遥控**（USART3 + TIM5）、
**四舵轮底盘**（FDCAN1，8 颗电机：4×GM6020 转向 + 4×M3508 驱动；12-19 晚**已启用**，旋转可切“底盘跟随”）。
> 换新对话/交接入口：`C:\dsheee\ssss\交接说明_云台工程.md`（**先看 §0 转接快照**；当前状态、板子/台架、待办、坑）；排查前看错题本技能 `cuotiben`。

> **2026-12-27 11:xx 最新：阶段一（控制律重构）+ 阶段二（HI226 400 Hz / 0x91 高精度）已实现；覆盖下文旧算法/旧参数/旧回归数**：
> - **恢复基线**：`gimbal_config.h`/`vehicle_config.h` 先是回滚到 12-26 上午版（`tmp/config_backup_20261226_evening/` 存傍晚版），随后按本轮阶段一/二改 `gimbal_config.h`；`vehicle_config.h` 仍为 12-26 11:24 上午版（`FULL45/RPM_MAX2200/M3508 KP16/KI32/...`）。
> - **阶段一控制律**（`gimbal.c`）：世界系 **PD/PI + 摩擦前馈 → MIT `t_ff`**；**MIT `kd=GIMBAL_MIT_KD=2.0` 只做世界角速度阻尼**；`v_des = 摇杆前馈 − 底盘角速度估计`（只做底盘补偿）；**删除 `RATE_KP`、`BRAKE_RATE_KP` 叠加**。位置环：`KP=30 Nm/rad`、`KI=12 Nm/(rad·s)`、积分限幅 `1.5 Nm`、死区 `0.5°`；摩擦前馈：`0.28 Nm` 库仑 + `0.02 Nm/(rad/s)` 粘滞，按期望关节相对速度 `rate_ff−底盘角速度`，`|v|≤6°/s` 关、`6..10°/s` ramp（静止附近不误触发；归位期间关闭）。满杆 `GIMBAL_YAW_RATE_DPS=260°/s`、`v_des` 限幅 `500°/s`；90°/积分上限堵转保护、归位逻辑保留（归位改用 `HOMING_KP=50 Nm/rad / KI=10 Nm/(rad·s) / BOOST=0.4 Nm / BOOST_RANGE=2°`，`DONE=0.4°`，`STALL_IGNORE=2°`）。
> - **阶段二 HI226**（`imu_config.h`/`imu_uart.c`/`imu.c`）：上电 MCU 自动通过两路 UART TX 给两颗 HI226 发两遍 AT（`AT+SETPTL=91`、`AT+BAUD=460800`、`AT+ODR=400`、`AT+RST`），再切两路 UART 到 460800、启动 DMA；不用 PC 串口/手动配置。支持 0x91 float yaw/gyro 高精度（模块不支持 SETPTL 时自动回退旧 0xB0/0xD0 400 Hz）。模块配置掉电保存；若回退 115200 旧固件需先把模块改回 115200/100 Hz。新增 Live Watch：`g_imu_frame_rate_hz[]`、`g_imu_0x91_frame_count[]`、`g_imu_legacy_frame_count[]`。
> - **DM4310 / 诊断**：MIT 帧 `kp=0, kd=2.0, v_des, t_ff`；`Dm4310_SetTorqueFF()`；新增 `g_dm4310_torque_nm`、`g_gimbal_torque_ff_nm`、`g_gimbal_integral_nm`、`g_gimbal_friction_ff_nm`、主循环 `g_main_loop_max_elapsed_ms / overrun_count / catchup_ticks`。**FDCAN1 中断优先级降为 1、FDCAN2 保持 0**（云台 4310 反馈/控制优先）；未加 FDCAN1 错误计数，仍待台架确认带宽（估算 8 反馈+2 控制/ms ≈1.1 Mbps 风险）；FDCAN1 IRQ 优先级已降为 1（FDCAN2 保持 0）。
> - **VSCode/clangd**：删除 `User/yuntai/tuoluoyi/imu/.clangd`（旧相对路径 `build/Debug` 在该子目录解析失败，导致 IMU 文件报错）；只保留根目录 `.clangd`（`CompilationDatabase: build/Debug`）；`clangd --check` 检查 `gimbal.c/dm4310.c/imu.c/main.c` 0 errors（`imu_uart.c` 仅 clangd tweak 提示，无编译错误）。
> - **验证**：云台 **276** 项（新增 260°/s、摩擦前馈/阈值、t_ff 限幅、归位关 FF、MIT 前馈帧等）、陀螺仪 29、本工程底盘 282+96、老工程 192+96 全过；Debug **66804 B / 6.37%**（DTCM 7688）、Release **36104 B / 3.44%**（DTCM 7744）、0 告警；**未烧录、未台架、未跑新仿真**（仅 `tmp/gimbal_clean_sim.py` 粗模型辅助选初值）。
> - **台架计划**：先确认 IMU `fps≈400`、`0x91` 计数增长、错误≈0；再做模式0静止/底盘旋转（50/100/150/200°/s）保持、260°/s 满杆停/启/急停/换向、模式1高速跟随；需要数据见交接 §0.0 本轮条目（CSV/波形 ≥200 Hz）。
>
> 历史（2026-12-20 01:xx 及更早；参数/回归数已被上面覆盖）：底盘启用 + 4310 精确归位 + **三档模式滑块**（0=跟随关/云台锁定、1=跟随、2=准备-仅云台）；以下为历史记录：
> - **用户 12-20 01:25 要求**：① 跟随关闭（档 0）时云台保持当前绝对角、不受遥控控制；② 跟随死区加回来，设 2°；③ 模式滑块 0/1 → 0/1/2，新增档 2“准备”：只有云台受控、底盘不启用；用户还没在 rc-tune 加档 → 固件已按 0/1/2 写好，并把 rc-tune 保存设置里“滑块 2”的档位值改为 `[0,1,2]`（备份 `tmp/state.vscdb.bak_20261220_before_slider3`；VSCode 当时未运行，下次打开/重开 rc-tune 面板生效）。**本轮不做仿真，只做编译/回归检查**。
> - **用户 12-20 00:18 调参（保留，别改回）**：`POSITION_KP 8.0→10.0`、`POSITION_KI 5.0→6.0`；此前 21:18 `KP 8.0 / DZ 2.0 / RATE_KP 1.06`、22:03 `CONFIRM 500`、23:49 `HOME=-150`、23:50 `STEP_MAX=3` 均保留。**正常云台控制 = KP10/KI6/2° 死区/RATE_KP1.06/CONFIRM500**。
> - **模式滑块（`VEH_FOLLOW_SLIDER=1` = rc-tune“滑块 2”/通道 1；值 0/1/2；通道 0 仍是行驶开关）**：
>   - **0 = 跟随关闭**：底盘旋转 = 遥控左摇杆 X（老方法；此时云台在 gimbal 里锁定保持当前绝对角、不吃左摇杆，所以左摇杆 X **只转底盘**）；底盘使能仍 = `g_rc.enabled` + 滑块 0；平移照常。
>   - **1 = 跟随**：底盘旋转 w 由 4310 编码角相对 HOME 的偏差给（**2° 死区**：`|偏差|≤2°` w=0；`≥90°` 满档 w=±1；中间 `(|e|−2)/(90−2)` 线性；方向 `sign(e)×SIGN`；归位完成前 w=0、不退回老方法）；云台照常吃左摇杆 X；平移照常。
>   - **2 = 准备**：只有云台吃遥控（与档 1 相同）；**底盘不启用**（arm 滑块拨上也不动，平移/旋转都 0；`remote_to_command` 把 enable 清 0 → `stop_all`）。
>   - gimbal 侧：档 0 → 保持当前绝对角（进入档 0 当拍目标锚到当前陀螺 yaw、清积分；之后位置环保持，被推 >2° 回位、≥90° 按保护重锚）；档 1/2 → 正常左摇杆控制。
>   - 12-20 00:xx 的“0.1° 停稳 + 纯自转收尾线性（<300 rpm）”已**撤掉**：恢复 2° 死区 + 原逆解/300 rpm 下限；停稳残差在 2° 内（通常 0.5–2.0°），不再做 <300 rpm 低速收尾；旧 `tmp/follow_trim_sim.md` 仅历史参考。
> - **底盘已启用**：main 里 `MotorCan_Init()` → `Vehicle_Init()` → `HAL_FDCAN_Start(&hfdcan1)`；1 ms 循环 `Imu → Gimbal → Dm4310 → Vehicle → MotorCan`。底盘总使能 = `g_rc.enabled` + 滑块 0（档 2 时强制不使能）；每次使能四轮先归位 `VEH_6020_HOME_DEG`。
> - **4310 编码器归位（12-20 精确版，H1/M4 修正后）**：上电/每次使能（含掉线恢复）先归位、不吃摇杆；`HOME=-150°`（用户 12-19 23:49）、`STEP_MAX=3°`（用户 23:50）；
>   目标 = 当前陀螺 yaw + `SIGN×clamp(HOME−E, ±3°)`；归位专用 `KP 40 / KI 15`、近目标 `(0.2°,2°]` 叠 `BOOST 12 dps`、`|编码差|≤0.2°` 且 `|陀螺|≤3°/s` 完成；**近目标 ≤2° 不计无进展**（交给 4 s 超时）、>2° 才 1.5 s 早退；进 DONE 清积分；4 s 超时/堵转/失能/掉线中止 `homed=0`、不自动重试；每次使能/恢复重归位。正常操作 `KP10/KI6/2°` 不变。
>   仿真 `tmp/homing_tight_sim.md`（摩擦 0.10–0.50 × 初差 0.22–179° 全完成、最慢 3.29 s、末 ≤0.2°、过冲 ≤1.16°；H1 修正前 f≥0.40 小初差会误中止）。
> - **云台控制**：位置环 PI（用户 12-20 00:18 `KP10/KI6`；`DZ2/RATE_KP1.06/CONFIRM500`，其余见 §3）；旧 `HOLD_GAIN`/锁当前位置早已删。
> - **当前参数**：用户调参（别改回）：`POSITION_KP 10.0`、`POSITION_KI 6.0`（12-20 00:18；此前 21:18 KP8/DZ2/RATE_KP1.06）、`VIRTUAL_DEADZONE_DEG 2.0`、`RATE_KP 1.06`、`BLOCKED_CONFIRM_MS 500`（22:03）；初始默认 `INTEGRAL_MAX_DPS 120`；沿用 `MIT_KD 0.5`、`CMD_MAX 250`、`LOCK_SPEED 3`、`YAW_RATE 180`、`LOCK_ANGLE 90`、`YAW_SIGN -1`、`MOTOR_SIGN +1`、`IMU_INDEX 0`、`DEADZONE 60`。
>   用户 12-19 23:49/23:50：`GIMBAL_ENCODER_HOME_DEG -150.0f`、`GIMBAL_HOMING_STEP_MAX_DEG 3.0f`。
>   12-20 01:xx 新增/改动：`GIMBAL_MODE_SLIDER 1`、`GIMBAL_MODE_HOLD 0`、`GIMBAL_MODE_FOLLOW 1`、`GIMBAL_MODE_PREP 2`（gimbal_config.h）；`VEH_FOLLOW_SLIDER 1`、`VEH_FOLLOW_LEVEL 1`、`VEH_PREP_LEVEL 2`、`VEH_FOLLOW_DEADZONE_DEG 2.0f`、`VEH_FOLLOW_FULL_DEG 90.0f`（vehicle_config.h）；**删 `VEH_FOLLOW_STOP_DEG`、`VEH_FOLLOW_TRIM_RPM_PER_DEG`、`follow_trim_rpm`**；`vehicle.c` 加 `_Static_assert` 保证两边滑块/档位一致。
> - **编译/回归（12-20 01:xx 编译）**：Debug **0 告警 63400 B / 6.05%**（DTCM 7688）；Release **0 告警 33920 B / 3.23%**（DTCM 7744）；RAM_D1 8 KB；
>   主机回归：陀螺仪 29、云台 **220**（110 + 归位 87 + 模式 23）、底盘本工程 **282**（192 + 跟随/模式 90）+ 车体数学 96、底盘老工程 192+96 全过；期望按宏推导（改 SIGN/HOME/STEP/DONE/BOOST/DZ/FULL/模式不用改测试；MIT 帧字节按 kd=0.5 写死）。
> - **仿真（不是实测）**：`tmp/homing_tight_sim.md`（12-20 归位，H1 修正后）；`tmp/follow_trim_sim.md`（12-20 00:xx 去死区/收尾——**已废，仅历史**）；`tmp/chassis_follow_sim.md`（F90/DZ3 旧依据）；`tmp/homing_sim.md`；云台保持/调参 `tmp/current_config_sim.md`（22:13，基于 KP8/KI5，**用户 00:18 改 KP10/KI6 后未重跑**）、`tmp/review_probe500_out.txt`、`tmp/review_gimbal_pi.md`。**本轮不做仿真**。
> - **板子/台架**：用户已烧 **12-19 23:50 构建**并反馈；用户 12-20 00:18 调 KP/KI（是否已烧待确认）；**12-20 01:xx 这版未烧录**；00:18:30 的 STM32 Debug 会话已结束；探针/板子当前状态未知。
> - **待用户确认/实测**：rc-tune 重开后“滑块 2”是否有 3 档（`[0,1,2]`）；档 0 云台锁定/左摇杆只转底盘；档 2 底盘完全不动；档 1 跟随 2° 死区停稳（残差 ≤2°）；`SIGN` 手转；`HOME=-150` 行程；H2 收尾时间（1–3.8 s）/±180 wrap/云台 2°；H3 R-H2/满杆>Ω；H4 左摇杆共用（档 0 现在 X 只转底盘）；三档模式下 arm 使能语义；详见 §8。

## 1. 硬件与接线

| 项 | 说明 |
|---|---|
| 主控 | STM32H723VGT6，HSI 64 MHz |
| 陀螺仪 ×2 | HiPNUC HI226（6 轴 VRU，3.3 V 供电，**不要接 5 V**） |
| 串口 1 | **USART2**：PD5 = TX、PD6 = RX（AF7），115200 8N1（板子实测接线） |
| 串口 2 | **UART8**：PE0 = RX、PE1 = TX（AF8），115200 8N1 |
| 串口 DMA | USART2_RX → `DMA1_Stream0`（DMAMUX 43）；UART8_RX → `DMA1_Stream1`（DMAMUX 81），Circular/Byte |
| 遥控 | **USART3**：PB10 = TX、PB11 = RX（AF7），115200 8N1；TIM5 1 ms 由驱动接管 |
| 云台电机 | 达妙 DM4310，**FDCAN2**（PB12=RX / PB13=TX，AF9），1 Mbit/s 经典 CAN |
| 烧录 | SWD CMSIS-DAP + openocd（`.vscode/flash.ps1` / VSCode 任务） |

接线注意：

- HI226 与 MCU **TX/RX 交叉**，GND 共地，建议 TX/RX 各串 120 Ω；上电后**静止约 1 s** 再动（陀螺零偏收敛）；
- 两路 IMU 各占一路串口（HI226 协议没有设备地址）；云台 yaw 用 **USART2（`g_imu_yaw_deg[0]`）**，
  对应 `gimbal_config.h` 的 `GIMBAL_IMU_INDEX = 0`（接反了改 1）；
- DM4310 接 FDCAN2 的 CANH/CANL（PB12/PB13），总线上只有它一颗（控制 ID 见 `gimbal_config.h`）；
- 遥控接收机 TX → **PB11**（USART3_RX），只用 RX 也行；GND 共地；接收机供电按模块要求（3.3/5 V 看接收机）。
- UART8/PE0/PE1 已经给 1 号 IMU，遥控不再占用。

> 引脚已按实机确认：USART2 = PD5/PD6、UART8 = PE0/PE1；H723 上 USART2 还有一组 PA2/PA3，
> 本板没接（实测悬空），不要按默认那组接。

遥控调试变量（Live Watch）：

| 变量 | 含义 |
|---|---|
| `g_rc_rx_bytes` | USART3 收到的原始字节数：**不涨 = 接收机没接线/没供电/没发数据**；涨但 `g_rc.valid_frames` 不动 = 协议或波特率不对 |
| `g_rc.enabled` | 面板/接收机使能位（看门狗 300 ms 后会清 0，测试时注意） |
| `g_rc.valid_frames` / `g_rc.crc_errors` | 有效帧数 / CRC 错帧数 |

## 2. 目录与数据流

```
User/yuntai/
├── tuoluoyi/
│   ├── hipnuc/                      HiPNUC 官方 SDK（5 个文件，原样，未改）
│   └── imu/                         两路 HI226：DMA 接收 + 解码（yaw/角速度/姿态）+ 监视变量
├── motor/
│   ├── dm4310_protocol.h            DM4310 MIT 协议编解码（纯计算，可主机测试）
│   └── dm4310.c / .h                执行层：FDCAN2 滤波/收发、使能/失能、MIT 速度帧、反馈解析
└── control/
    ├── gimbal_config.h              唯一调参入口（电机/陀螺仪/摇杆/虚拟目标/位置环 PI/保护/速度闭环/编码器归位）
    └── gimbal.c / .h                控制层：上电编码器归位 + 虚拟目标积分 + 位置环 PI + 陀螺仪角速度闭环 -> 4310 速度指令

User/dipan/                          四舵轮底盘（12-19 晚已启用）：
├── motor/                           m3508.c / .h（驱动速度环）、gm6020.c / .h（转向角度环+速度环+前馈）、
│                                    motor_can.c / .h（8 颗电机 + FDCAN1 收发/1ms 调度；CAN1 反馈分发 MotorCan_OnRxFifo0）
└── vehicle/                         vehicle.c（遥控 + 底盘跟随 w + 归位/逆解/斜坡；监视 g_chassis_follow_*）、
                                     vehicle_math.c、vehicle_config.h（底盘唯一调参入口 + 跟随滑块/死区/满档）
User/PID/                            通用 PID（底盘 6020/3508 用）
User/remote_control/                 遥控链路：USART3 + TIM5 -> g_rc（rc-tune 模拟 / 真接收机）
```

FDCAN 接收（全工程只有 main.c 里一个 `HAL_FDCAN_RxFifo0Callback`）：按实例分发——
**FDCAN1（底盘 8 电机，已启动）→ `MotorCan_OnRxFifo0`；FDCAN2（云台 DM4310）→ `Dm4310_OnRxFifo0`**。

1 ms 数据流（main 循环顺序：`Imu → Gimbal → Dm4310 → Vehicle → MotorCan`）：

```
USART3 中断 -> remote_control 组帧 -> g_rc；TIM5 1 ms -> 300 ms 掉线看门狗
[云台] 上电/使能归位（g_gimbal_homed=0 时不积分摇杆）：编码差 = wrap(GIMBAL_ENCODER_HOME_DEG − 4310 编码角)
    -> 目标相对实际偏 SIGN×clamp(编码差, ±STEP_MAX=3°) -> 归位专用位置环/速度环（KP40/KI15/近目标 BOOST12/死区 0.2°）-> 4310；
       |编码差|≤0.2° 且 |陀螺角速度|≤3°/s 完成（目标=当前陀螺 yaw）；无进展 1.5 s / 4 s 超时中止
    -> 归位完成后（模式滑块档 0=跟随关：左摇杆不参与，目标锚到当前陀螺 yaw 后保持；档 1 跟随 / 档 2 准备：吃左摇杆）：
       左摇杆 X --积分--> 虚拟目标绝对角 θt（±180°，逆时针为正；满杆 180°/s）；摇杆速率同时作前馈角速度
    -> 误差 e = wrap(θt − 陀螺 yaw)（单圈最短真实差）
    -> 位置环 PI：所需角速度 = 前馈 + POSITION_KP×e + 积分（±120 dps）；|e| > 2° 才积分，死区（2°）内 P=0、不积分、θt 保持
    -> 停杆（stick==0）进入死区后：速度指令再减 GIMBAL_BRAKE_RATE_KP × 陀螺角速度（等比刹车）；积分冻结保留辅助相持（打杆阶段原逻辑不变）
    -> 速度环：speed_cmd = 所需 − 底盘世界角速度 + GIMBAL_RATE_KP ×（所需 − 实际陀螺 yaw 角速度） − 死区刹车项，限幅 ±CMD_MAX
       （底盘世界角速度 = 陀螺角速度 − GIMBAL_ENCODER_SIGN × 4310 相对角速度；4310 控的是相对底盘关节速度）
    -> MIT v_des 速度帧（kp=0、kd=0.5、t_ff=0）-> DM4310
保护（θt := 当前实际角、积分/堵转计时清零、本拍 e=0）：|e| ≥ 90°（真实最短差）；或积分到 ±120 且 |陀螺角速度| ≤ 3°/s 连续 500 ms（基本不动/被按住）
过冲（e 与积分反号）-> 清积分（并清堵转计时）；摇杆归零 + 2° 死区内 + |陀螺角速度| ≤ 3°/s -> g_gimbal_locked=1（只作停稳标志，不改 θt）

[底盘] g_rc.enabled + 滑块 0（VEH_ARM_SLIDER）使能（档 2 准备强制不使能）；使能上升沿四轮先归 VEH_6020_HOME_DEG（3508 不动），到位后：
    x/y = 右摇杆（VEH_AXIS_VX/VY，始终遥控；档 2 时底盘不使能自然不动）
    模式滑块 VEH_FOLLOW_SLIDER（0/1/2）：
      档 0 跟随关闭：w = 左摇杆（老方法；云台在 gimbal 里锁定保持当前绝对角、不吃左摇杆 -> X 只转底盘）；arm 控制使能
      档 1 跟随    ：w = g_gimbal_homed ? follow_w(wrap(4310 编码角 − HOME)) : 0（不退回老方法）；云台吃左摇杆
      档 2 准备    ：底盘不启用（enable=0 -> stop_all；arm 拨上/平移/旋转都不动）；云台吃左摇杆
       follow_w：|err| ≤ DZ(2°) -> 0；|err| ≥ FULL(90°) -> ±1（满档）；中间 |w|=(|err|−2)/88；方向 sign(err)×GIMBAL_ENCODER_SIGN
    -> 四轮逆解（vehicle_math.c）-> 最短路径 -> 3508 斜坡（换向不过斜坡）-> g_6020_* / g_3508_* -> 8 电机 CAN1（0x1FF / 0x200）
```

> 当前值（12-26 最新，见顶部块）：死区 **3°**、`POSITION_KP 50.0`、`POSITION_KI 10.0`、`INTEGRAL_MAX_DPS 140.0`、`RATE_KP 1.0`、`BRAKE_RATE_KP 6.5`、`LOCK_SPEED_DPS 2.0`、`BLOCKED_CONFIRM_MS 500`、`STEP_MAX 2.0`、`HOMING_KP/KI/BOOST 50/25/15`、`DM4310_T ±10`、`MIT_KD 0.7`、`CMD_MAX 300`、`YAW_RATE 200`（保留）；旧默认基线 = KP5 / DZ3 / RATE_KP1.2 / CONFIRM20 ms（下同，标“旧默认基线”）；下文旧仿真数值基于旧参数，未重跑。控制按宏走，以宏值为准；归位/模式/跟随宏见 §5。

## 3. 大 yaw 控制（DM4310 MIT 速度，陀螺仪闭环）+ 编码器归位 + 底盘跟随

**CAN / 电机层**：

- 总线：FDCAN2（PB12=RX / PB13=TX），1 Mbit/s 经典 CAN，消息 RAM 偏移 512（与 FDCAN1 不重叠）；
- **H7 的 FDCAN 内核时钟经过 CCU（时钟标定单元）**：复位后 CCU 默认不输出有效时钟，
  必须先在 `MX_FDCAN1_Init()` 里调 `HAL_FDCAN_ConfigClockCalibration(&hfdcan1, ...)` 旁路标定
  （`BCC=1`、`CDIV=1`）。漏掉这步：`HAL_FDCAN_Start()` 返回 OK 但 `CCCR.INIT` 一直 1，一帧都发不出
  （2026-12-13 现场踩过，详见 `cuotiben` 错题本）；
- 电机 ID：控制帧 ID = `DM4310_CAN_ID`（默认 0x02）；反馈按 DATA[0] 低 4 位识别（不依赖 MasterID）；
- **MIT 速度控制**（达妙手册：kp=0、kd≠0 时给 v_des 即速度控制）：每 1 ms 发
  `Dm4310_BuildMitFrame(p=0, v=speed_cmd_rad_s, kp=0, kd=GIMBAL_MIT_KD, t_ff=0)`，`GIMBAL_MIT_KD = 0.5`
  （≈ 原速度环 0.008 Nm/(°/s) 的刚度）；
- 使能/失能帧：`FF..FC` / `FF..FD`；断使能发失能帧；请求使能但没反馈/驱动器还没报使能（反馈 state≠1）发使能帧重试；
- 反馈超时 20 ms：控制层速度指令清零、电机层发使能帧重试；每 100 ms 看 `CCCR.INIT`，bus-off 时 Stop/Start 拉起；
- 接收：`HAL_FDCAN_RxFifo0Callback` 在 main.c 统一按实例分发；FDCAN2 走 `Dm4310_OnRxFifo0`（FDCAN1 走底盘的 `MotorCan_OnRxFifo0`，已启动）；
- 遥控断使能：速度指令 0 + 电机失能；`g_gimbal_homed` 清 0、目标跟当前陀螺角；再次使能/掉线恢复会重新做编码器归位（编码角仍在设定角附近且停稳时很快完成），不跳变。
  归位期间 4310 反馈/陀螺在线才动作；失能/掉线/保护/4 s 超时都会中止归位（`g_gimbal_homed=0`，不自动重试，下次使能/恢复再来）。

**控制层**（`gimbal.c`）：

1. **虚拟目标绝对角 θt**：上电初值 = 当前陀螺仪 yaw；摇杆（±1000，死区 ±60）× `GIMBAL_YAW_SIGN` × 180°/s
   积分，范围 (−180°, 180°]，逆时针为正；推右 = 顺时针（目标角减小，`GIMBAL_YAW_SIGN = -1`）；
   摇杆速率同时作前馈角速度 `rate_ff = stick × 180`；
2. **位置环 PI**：`e = wrap(θt − 陀螺 yaw)`（单圈最短真实差）；
   - `|e| > 死区`：`所需角速度 = rate_ff + GIMBAL_POSITION_KP × e + 积分`；积分每拍 `+= KI×e×dt`，限幅 ±`INTEGRAL_MAX_DPS`；
     不做接近限速（打杆阶段与原来一致）；e 与积分反号清积分；
   - 死区 ±`GIMBAL_VIRTUAL_DEADZONE_DEG`（**当前 3°**）内：P 当 0、**目标角保持不动**、积分冻结保留（相持提供保持力矩；归位时清积分）、堵转确认计时清零；
3. **保护**（两种，处理相同：`θt := 当前实际角`、积分清零、**堵转确认计时清零**、本拍 e=0、按死区内处理）：
   - **90° 保护**：`|e| ≥ GIMBAL_LOCK_ANGLE_DEG`（90°，单圈最短真实差，不是 359°）；
   - **积分上限/堵转保护**：积分到 ±`GIMBAL_INTEGRAL_MAX_DPS`（120 dps）**且 `|陀螺 yaw 角速度| ≤ GIMBAL_LOCK_SPEED_DPS`（3°/s）连续 `GIMBAL_BLOCKED_CONFIRM_MS`（当前 500 ms；原 20 ms）**
     → 判被外力挡住（基本不动）→ 同 90° 保护；角速度 > 3°/s 或积分未到上限时确认计时清零
     （自由归位 / 被手推着走 / 慢拖 / 换向过零都不会误触发；被外力拖走 >3°/s 不算被挡住；≤3°/s 慢挪仍算基本不动）；
   - 保护后若摇杆还在推（如堵住推满杆），目标会重新积分、约 0.5 s 再次到 90° 触发；`g_gimbal_locked` 仍为 0；
     **半杆堵住时 90° 保护先触发（约 1.0 s；积分到上限 0.73 s + 500 ms 确认 = 1.23 s > 1.0 s）**，之后再约 1.0 s 再触发；
     推杆更小（约 ≤0.36 杆）才由积分保护先触发（0.3 杆约 1.44 s、77.9°；0.2 杆约 1.65 s、59.6°；临界约 0.37–0.38 杆）；
4. **陀螺仪角速度闭环**：`speed_cmd = 所需 − 底盘世界角速度 + GIMBAL_RATE_KP × (所需 − 陀螺 yaw 角速度)`；**停杆（`stick==0`）且在死区内（非归位）再减 `GIMBAL_BRAKE_RATE_KP × 陀螺 yaw 角速度`**（按角速度等比刹车）；限幅 ±`GIMBAL_SPEED_CMD_MAX_DPS`（300°/s）；再乘 `GIMBAL_MOTOR_SIGN` 发给 4310；
   **底盘世界角速度 = 陀螺 yaw 角速度 − `GIMBAL_ENCODER_SIGN` × `g_dm4310_speed_dps`**（4310 反馈是相对底盘的关节角速度；速度指令在世界系先扣掉它，
   否则底盘旋转会给云台叠加拖拽力矩 kd×ω_底盘）；
5. **最短路径**：目标/实际的所有角度差都折到 (−180°, 180°]，过 ±180 交界不会产生 359° 大误差；90° 保护也按真实最短差；
6. **停稳标志 `g_gimbal_locked` 与安全**：
   - `1` = 摇杆归零（摇杆在 ±60 死区内，stick == 0）、目标绝对角保持、云台在死区内（含保护后目标=实际）且 |陀螺 yaw 角速度| ≤ `GIMBAL_LOCK_SPEED_DPS`（2°/s）→ 已停稳保持；
   - `0` = 摇杆在动 / 归位中 / 穿死区未停稳 / 保护后仍在推杆 / 未使能或掉线；`LOCK_SPEED` 用于停稳标志和堵转速度阈值，**不再把 θt 改成实际角**；
   - **`locked=1` 只表示“2° 死区内停稳”，不代表 `target=实际`**（如目标 30°/实际 29° 静止也是 1，target 仍 30°；误差恰好 2.0° 边界也是 1）；不要用它判断是否触发过保护（看 `target` 是否跳回实际 / `speed_cmd`）；
   - 安全：未使能 / 首拍 / 电机或陀螺仪掉线 → θt 跟当前陀螺角、积分/堵转计时清零、速度指令 0；断使能后手转云台，重新使能首拍目标 = 当前角，不跳变。

**当前配置调参/行为速查（仿真，非实测；`tmp/current_config_sim.md` 22:13 / `tmp/review_probe500_out.txt` 22:10；**KP8/KI5**/DZ2/RATE_KP1.06/CONFIRM500；**用户 12-20 00:18 已改 KP10/KI6 未重跑，以下数值仅旧基线参考**；旧默认基线=KP5/DZ3/RATE_KP1.2/CONFIRM20）**：
- 自由归位 5/10/20/30/60/85/89° ≈ 0.26/0.29/0.32/0.65/0.43/0.50/0.52 s，过冲 ≤1.4°，末误差在 2° 内（5–20° 约 1.8–2.0°，30–89° ≤1.4°），无保护（89° peakI≈113）；5–10° 停在约 2° 死区边缘属精度；30° 在 0.31 s 进死区后以残余积分慢爬约 0.3 s 到 0.65 s 停稳（非故障；旧基线 20° 爬行 1.06 s 已随 KP8 消失）。
- 按住触发（500 ms）：5/10/20/30/60/85° ≈ **5.30/2.91/1.71/1.31/0.91/0.79 s**（旧 20 ms 基线 4.83/2.43/1.23/0.83/0.43/0.31 s）；2.5°/3° 按住约 10.1/8.5 s 也会重锚（4° 6.5 s；≤2° 永不触发）。
- 堵杆：满杆 90°@0.50 s、0.7 杆 90°@0.71 s、半杆 90°@1.00 s；临界约 0.37–0.38 杆（0.37 积分先 89.8°@1.35 s、0.38 90° 先 @1.32 s）；0.3 杆 77.9°@1.44 s、0.2 杆 59.6°@1.65 s；`I_MAX>22.5×KI` 仅适用短确认（≤~50 ms），500 ms 下不适用。
- 手推/外力：<90° 且按住 < 积分上限/(KI×|e|)+500 ms 才归位（60° <~0.90 s、85° <~0.79 s、30° <~1.30 s、20° <~1.71 s、10° <~2.90 s、5° <~5.30 s）；更久重锚；≥90° 走 90° 重锚（推 95° 停 95°；慢推 100°→target≈91.8/90.9/90.6°、停约 92.5–93.7°）；89.5° 仍归位；慢拖 60/85° 1 s 归位；堵满杆后同时松手+松杆 `target` 最多残留约 90°（旧方案同样；latch 未实现）。
- 底盘：稳态 60/120/180/200 ≈ **1.98/2.01/2.15/2.24°**；阶跃峰 5.1/8.4/11.8/12.9°@0.30 s、回 ≤2.5° 约 1.5/2.2/2.7/2.8 s；保持上限约 200–210°/s（200/205 稳、206 边缘、≥206.5 积分重锚；210 重锚 @2.31 s/≈14.5°、下次 4.65 s；240 90°@2.66 s；300 每 ~0.96 s 90°；240°/s 0.5 s 脉冲可恢复）。旧基线：稳态约 3°、峰 6.9/11.3/15.7/17.2°@0.4 s、回 3° 约 1.2/1.5/1.8/1.9 s、210 @1.45 s/18.5°。
- 调参边界（旧基线扫描）：180°/s 需 `KP≥4`、`RATE_KP≥1.0`、`CMD_MAX 250`、`I_MAX≥100`；`I_MAX=80`/`CMD_MAX=200`/`RATE_KP=0.8`/`KP=2` 会失步/触发保护；240°/s 需 `I_MAX≈160` + `CMD_MAX≈300–350`；`I_MAX<100` 时 180°/s 失步；**`RATE_KP 1.06` 已贴 1.0 边界**（旧扫描 1.0 仍保持但 I≈109、<1.0 失步）→ 别再降；当前 180°/s 仿真 peakI≈99、无保护。
- 零偏（500 ms）：约 ±2.5°/s 内稳定（0.91 s）；±2.8 多数 0.91–1.29 s；±2.9 很散（0.97–5.66 s；±2.95 多数漏）；±3.0+0.1 噪声基本漏（无噪声 ±3.0/±3.05 仍 0.91 s、±3.1 漏；旧 20 ms ±3.0 仍 0.43–0.45 s）；实际 HI226 静止约 0.1°/s 量级。
- 若用户把 `CONFIRM` 改回 20 ms：按住/被挡触发整体快约 0.48 s；半杆堵住改由积分先触发（约 0.75 s/67.5°）；`I_MAX>22.5×KI` 的“满杆 90° 先”条件才适用。

参数（`gimbal_config.h`，唯一调参入口；12-26 当前值见顶部块与下表）：用户当前值（保留，别改回）：`POSITION_KP 50.0`、`POSITION_KI 10.0`、`INTEGRAL_MAX_DPS 140.0`、`VIRTUAL_DEADZONE_DEG 3.0`、`RATE_KP 1.0`、`BRAKE_RATE_KP 6.5`、`LOCK_SPEED 2.0`、`BLOCKED_CONFIRM_MS 500`、`DM4310_T ±10`、`HOME -150.0`、`STEP_MAX 2.0`、`HOMING_KP/KI/BOOST 50/25/15`、`CMD_MAX 300`、`MIT_KD 0.7`、`YAW_RATE 200`；`GIMBAL_HOLD_GAIN` 已删。

| 宏 | 当前值 | 含义 / 来源 |
|---|---|---|
| `GIMBAL_IMU_INDEX` | 0 | 云台 yaw 用 USART2（0）/ UART8（1） |
| `GIMBAL_YAW_SIGN` | −1 | 推右 = 顺时针（目标角减小）；转反了改 +1 |
| `GIMBAL_MOTOR_SIGN` | +1 | 正速度指令使陀螺 yaw 增大（逆时针）；反了/飞车改 −1 |
| `GIMBAL_YAW_RATE_DPS` | 180 | 满杆积分速率 = 摇杆前馈角速度（°/s）；沿用 |
| `GIMBAL_VIRTUAL_DEADZONE_DEG` | **4.0** | 位置死区 ±4°：死区内 P=0、清积分、θt 保持；死区内只靠阻尼刹车 |
| `GIMBAL_POSITION_KP` | **50.0** | 位置环 P（1/s） |
| `GIMBAL_POSITION_KI` | **10.0** | 位置环 I（1/s²） |
| `GIMBAL_INTEGRAL_MAX_DPS` | **140.0** | 积分贡献上限（°/s）；到上限且基本不动（角速度 ≤ `LOCK_SPEED` 连续 500 ms）→ 同 90° 保护 |
| `GIMBAL_LOCK_ANGLE_DEG` | 90 | 目标/实际真实最短差 ≥ 90° → 保护（θt := 实际、清积分、清堵转计时） |
| `GIMBAL_LOCK_SPEED_DPS` | **2.0** | 停稳/基本不动阈值（°/s）：死区停稳标志、归位完成判据、堵转速度阈值 |
| `GIMBAL_BLOCKED_CONFIRM_MS` | **500** | 堵转确认（ms）：积分到上限且角速度绝对值 ≤ `LOCK_SPEED` 连续该时间才判被挡住 |
| `GIMBAL_MIT_KD` | 0.5 | MIT 速度增益（电机内部 力矩 = kd×(v_des−转速)） |
| `GIMBAL_RATE_KP` | **1.0** | 速度环增益（打杆/跟踪阶段）：指令 = 所需 + KP×(所需−陀螺) − 底盘角速度 |
| `GIMBAL_BRAKE_RATE_KP` | **6.5** | 停杆进死区后的等比刹车系数：速度指令 −= 该值×陀螺角速度；越大刹得越硬，过大易在 100 Hz 陀螺下抖动 |
| `GIMBAL_SPEED_CMD_MAX_DPS` | 250 | 速度指令限幅（°/s；原 200，12-19 台架实测） |
| `GIMBAL_DEADZONE` | 60 | 摇杆死区 ±60；沿用 |
| `GIMBAL_ENCODER_HOME_DEG` | **-150.0**（用户 12-19 23:49） | 上电/使能归位的 4310 编码角（°，单圈 ±180，相对电机/底盘；也是底盘跟随的初始值）；用户按机械中位/走线设 |
| `GIMBAL_ENCODER_SIGN` | **+1.0**（12-19 新） | 4310 编码角方向：+1 = 编码角增大 = 陀螺 yaw 增大（逆时针）；反了改 −1（归位与跟随一起反）；**建议手转确认** |
| `GIMBAL_HOMING_STEP_MAX_DEG` | **2.0** | 归位单步目标最大偏差（°）；必须 < 90° 保护阈值；用户 12-21 3→2（保留） |
| `GIMBAL_HOMING_DONE_DEG` | **0.2** | 归位完成容差（°）/归位期间死区：\|编码差\| ≤ 0.2° 且停稳才完成；不是正常工作死区（正常用 `VIRTUAL_DEADZONE_DEG`） |
| `GIMBAL_HOMING_KP` / `GIMBAL_HOMING_KI` | **50.0 / 25.0** | 归位专用位置环 P/I（仅归位期间；正常用 POSITION_KP/KI） |
| `GIMBAL_HOMING_BOOST_DPS` | **15.0** | 归位近目标助推（°/s）：`DONE<\|编码差\|≤VIRTUAL_DEADZONE` 时叠加到所需角速度 |
| `GIMBAL_HOMING_PROGRESS_DEG` / `GIMBAL_HOMING_STALL_MS` | **0.5 / 1500**（12-20 新） | 无进展早退：**\|编码差\| > 2° 时** 1.5 s 内没比历史最好再小 0.5° → 中止归位（符号反/卡死/顶住 ~1.5 s）；**≤2° 近目标不计停滞，交给 4 s 超时**（评审 H1：小初差×高摩擦不误中止） |
| `GIMBAL_HOMING_TIMEOUT_MS` | **4000**（12-19 新） | 归位硬超时（ms）：已在容差内却一直转、近目标（≤2°）卡住/小初差 等兜底；正常 ~0.1–1.5 s；摩擦 0.42–0.50 时 2.4–3.3 s（接近 4 s） |

底盘跟随参数（`vehicle_config.h`，唯一调参入口；详见 §3.2）：

| 宏 | 当前值 | 含义 |
|---|---|---|
| `VEH_FOLLOW_SLIDER` | **1** | 模式滑块通道 = rc-tune“滑块 2”/通道 1（`g_rc.sliders[1]`；0 是行驶开关 `VEH_ARM_SLIDER`）；**= `GIMBAL_MODE_SLIDER`**（`vehicle.c` 静态断言一致） |
| `VEH_FOLLOW_LEVEL` | **1** | 档位 1 = 跟随（`1 ≤ 档位 < VEH_PREP_LEVEL`）；0 = 跟随关闭/老方法；`= GIMBAL_MODE_FOLLOW` |
| `VEH_PREP_LEVEL` | **2** | 档位 2 = 准备：只有云台受控、**底盘不启用**（arm 拨上/平移/旋转都不动）；≥2 都按准备；`= GIMBAL_MODE_PREP` |
| `VEH_FOLLOW_DEADZONE_DEG` | **2.0**（12-20 01:25 加回） | 跟随死区（°）：\|偏差\| ≤ 2° → w=0 停；用户 12-20 01:25 要求“死区加回来，设 2°”（原 3°；00:xx 曾删） |
| `VEH_FOLLOW_FULL_DEG` | **90.0** | 偏差 ≥ 此值用满档（w=±1，同遥控满杆；逆解约 64° 已到 2000 rpm）；死区..90° 线性 `(|e|−2)/(90−2)` |
| ~~`VEH_FOLLOW_STOP_DEG`~~ / ~~`VEH_FOLLOW_TRIM_RPM_PER_DEG`~~ | **已删除**（12-20 01:25） | 12-20 00:xx 的 0.1° 停稳 + 纯自转收尾线性（<300 rpm）随死区恢复撤掉；恢复原逆解/300 rpm 下限；停稳残差 ≤2°（通常 0.5–2.0°） |
| `GIMBAL_MODE_SLIDER` / `HOLD` / `FOLLOW` / `PREP`（gimbal_config.h） | **1 / 0 / 1 / 2** | 云台侧：档 0 保持当前绝对角、不吃遥控；档 1/2 吃遥控；与 `VEH_FOLLOW_*` 对应 |

云台调试变量（Live Watch，1 ms 更新）：

| 变量 | 含义 |
|---|---|
| `g_gimbal_target_deg` | 虚拟目标绝对角 θt（°，±180，逆时针为正）；正常死区/归位完成时保持不动，保护/未使能/掉线/首拍时 = 当前实际角；**归位期间 = gyro + SIGN×clamp(编码差, ±STEP_MAX=3°)**（随陀螺走，不是固定 home） |
| `g_gimbal_speed_cmd_dps` | 发给 4310 的速度指令（°/s，已乘 `GIMBAL_MOTOR_SIGN`） |
| `g_gimbal_locked` | 1 = 摇杆归零（±60 死区内）、云台在 **2°** 工作死区内（含保护后目标=实际；归位期间按 0.2° 容差）且陀螺角速度绝对值 ≤ 3°/s（已停稳保持，**不代表 target=实际**）；0 = 摇杆在动 / 归位中未完成 / 穿死区未停稳 / 保护后仍在推杆 / 未使能或掉线。**归位被无进展/超时/堵转中止后 `homed=0`、目标=实际、停稳时 `locked` 也可为 1**——别用 `locked` 判断“已归位”，看 `g_gimbal_homed` |
| `g_gimbal_homed` | 1 = 本次使能已完成 4310 编码器归位（编码角在设定角 **±0.2°** 且停稳）；0 = 归位中 / 未使能 / 4310 或陀螺掉线 / 归位被无进展早退/超时/堵转中止，**底盘跟随只在 1 时接管 w** |
| `g_dm4310_angle_deg` / `g_dm4310_speed_dps` | 电机编码器反馈角度（°）/ 角速度（°/s） |
| `g_dm4310_online` | 1 = 20 ms 内收到反馈（CAN/供电正常） |
| `g_dm4310_can_ready` | 1 = FDCAN 已退出初始化（有内核时钟）；0 = 卡在 INIT，一帧都发不出 |
| `g_chassis_follow_angle_deg` | 底盘跟随用的 4310 编码角（°，单圈 ±180；= 本拍 `g_dm4310_angle_deg`，Vehicle 1 ms 刷新；**观察 4310 角度/方向用**） |
| `g_chassis_follow_error_deg` | 相对初始值的误差：`wrap(编码角 − GIMBAL_ENCODER_HOME_DEG)`（°）；正 = 编码角在初始值上方；底盘跟随方向 = `sign(误差) × GIMBAL_ENCODER_SIGN`；档 1 停稳后应在 **±2° 死区内**（通常 0.5–2.0°；对齐看这个） |
| `g_6020_angle_deg[0..3]` / `g_3508_target_rpm[0..3]` | 转向实测角（°）/ 3508 目标 rpm（底盘层已有监视；可看跟随输出；档 1/0 走原逆解、300 rpm 下限；档 2 全 0） |

### 3.1 上电/使能编码器归位（`gimbal.c` `homing_step()`；12-19 新增，12-20 精确版）

**目的**：上电/每次使能时把 4310 相对底盘的编码角转到设定角 `GIMBAL_ENCODER_HOME_DEG` 并精确锁定（“初始值”），供底盘跟随做参考；之后云台照常由陀螺仪闭环控制。
**用户设定**：`GIMBAL_ENCODER_HOME_DEG=-150.0°`（12-19 23:49）、`GIMBAL_HOMING_STEP_MAX_DEG=2.0°`（12-21 由 3° 改；保留）。

- **触发**：`Gimbal_Init` 后第一次使能；之后**每次 `g_rc.enabled` 0→1、或 4310/陀螺掉线后恢复**都会重新归位（`g_gimbal_homed=0` 期间不吃摇杆、跟随不放行）。失能/掉线时 `target=实际`、指令 0、`g_gimbal_homed=0`。
- **每拍**：`编码差 = wrap(HOME − g_dm4310_angle_deg)`（单圈 ±180，跨 ±180 自动折回）；`|编码差| ≤ GIMBAL_HOMING_DONE_DEG(0.2°)` **且** `|陀螺角速度| ≤ GIMBAL_LOCK_SPEED_DPS(2°/s)` → **完成**：`target=当前陀螺 yaw`、清积分/堵转计时、`g_gimbal_homed=1`、`g_gimbal_locked=1`（若摇杆回中）。
  否则 `target = wrap(陀螺 yaw + SIGN × clamp(编码差, ±STEP_MAX))`，走位置环/速度环；**归位专用**：死区/积分阈值用 `DONE(0.2°)`、`KP 60`、`KI 25`、近目标 `DONE<|编码差|≤2°` 叠加 `BOOST 20 dps`（克服静摩擦）；归位期间摇杆不积分、无前馈；`angle_error = SIGN×clamp` ≤2° 不会触发 90° 保护。
- **中止**：**无进展早退**（`|编码差|` 在 `GIMBAL_HOMING_STALL_MS=1500 ms` 内没比历史最好再小 `PROGRESS 0.5°`；已在容差内等停稳不算）→ 中止（符号反/编码卡死/被挡住 ~1.5 s 内停，不等 4 s）；`4 s` 超时（`GIMBAL_HOMING_TIMEOUT_MS`，如已在容差内却一直转）、90°、积分堵转保护 → 同保护 `target=实际`、清积分，`g_gimbal_homed=0`、不自动重试（下次使能/恢复再来）。失能/掉线也会中止并清 `homed`。
- **为什么 12-20 改**：旧版结束容差 = 2° 工作死区；2° 内 P=0、积分冻结 → 小初差停在 1.67–1.98° 外（“归位不准”）；且大初差会 4 s 超时（homed=0）。现归位容差 0.2° + 归位高增益/助推；**正常工作仍用 POSITION_KP/KI(50/10) + 3° 死区，停杆死区等比刹车 + 积分相持**。
- **单步限幅**：用户 12-19 设 3°、12-21 改 **2°**（保留）；归位高增益下仍快，且过冲更小。`_Static_assert(STEP_MAX < 90°)` 保留。
- **为什么结束要判 gyro rate**：只判编码差会在陀螺还在转时结束（locked=0、target 滞后）；容差 0.2° 时若陀螺仍在转，编码差可能短暂进容差，故必须停稳。
- **仿真（`tmp/homing_tight_sim.md`，12-20；100 Hz 陀螺 + J=0.02 假设模型，非实测；评审 H1 修正后）**：摩擦 0.10/0.18/0.28/0.34/0.38/0.40/0.42/0.45/0.50 Nm × 初差 0.22–179° 全部完成；最慢（按摩擦）= **1.38/1.41/1.45/1.48/1.50/1.55/2.41/2.76/3.29 s**；末 |编码差| ≤0.2°；过冲 ≤1.16°（大初差/轻摩擦）。符号反 @ ~1.5 s（峰值 ~150°/s）；被挡 wall>2°（2.1/5.0）@ ~1.6 s，wall≤2°（1.0/0.5）→ 4 s 超时；小初差卡住（≤2° 不计停滞）→ 4 s 超时。旧配置（2° 容差+STEP_MAX=3，f=0.28）：初差 2.5/5/10/20° 停 1.997/1.975/1.907/1.672°；30–100° 落 0.03–0.28°；150/179° 4 s 超时。**H1 修正前**（BOOST 8、近目标也计 stall）：f≥0.40 时初差 0.22–1.5° 大面积 1.5 s 误中止。
- **待台架确认**：① 归位末 `g_dm4310_angle_deg` 是否稳定落在 -150±0.2°、有无末端抖动/过冲（抖就降 `HOMING_KP`/`BOOST`、放大 `DONE` 到 0.3°）；② 符号 `GIMBAL_ENCODER_SIGN=+1` 仍建议手转确认（反了 ~1.5 s 早退，不会 4 s 一直转）；③ `HOME=-150°` 是否机械中位/走线余量；④ 重摩擦/小初差归位时间（仿真 f=0.42/0.45/0.50 最慢 2.4/2.8/3.3 s，接近 4 s 超时；H1 已修）；⑤ 归位结束后跟随（档 1）把底盘再修到 E=HOME±2° 内；⑥ 停在 HOME 附近（0.2–1.5°）再上电应 ≤~1 s 完成（旧 H1 风险点）。

### 3.2 模式滑块三档 + 底盘跟随（`vehicle.c` `follow_w()`/`remote_to_command()`；`gimbal.c` 模式锁定；12-20 01:xx 三档 + 2° 死区）

**模式滑块**：`VEH_FOLLOW_SLIDER=1`（= rc-tune“滑块 2”/通道 1；值 **0/1/2**；通道 0 仍是行驶开关 `VEH_ARM_SLIDER`）；与云台 `GIMBAL_MODE_SLIDER` 同一滑块（`vehicle.c` `_Static_assert` 保证一致）。

| 档位 | 云台（`gimbal.c`） | 底盘（`vehicle.c`） |
|---|---|---|
| **0 跟随关闭** | **保持当前绝对角、不吃遥控**：进入档 0 当拍目标锚到当前陀螺 yaw、清积分；之后位置环保持（被推 >2° 回位、≥90° 按保护重锚）；左摇杆 X 不参与 | 旋转 w = 左摇杆 X（老方法，满杆 w=±1）；使能 = `g_rc.enabled` + 滑块 0；平移照常 |
| **1 跟随** | 正常吃左摇杆 X（虚拟目标积分） | 旋转 w 由编码角误差给（见下）；使能 = `g_rc.enabled` + 滑块 0；平移照常 |
| **2 准备** | 正常吃左摇杆 X（同档 1） | **不启用**：`remote_to_command` 清 `enable` → `stop_all`；arm 拨上/平移/旋转都不动 |
| ≥3 | 同档 2（吃遥控） | 同档 2（不启用） |

**档 1 跟随律**：`err = wrap(4310 编码角 − GIMBAL_ENCODER_HOME_DEG)`（`g_chassis_follow_error_deg`）；`follow_w(err)`：
- `|err| ≤ VEH_FOLLOW_DEADZONE_DEG`(2°) → `w=0`（**死区内停；用户 12-20 01:25 要求加回，设 2°**）；
- `|err| ≥ VEH_FOLLOW_FULL_DEG`(90°) → `|w|=1`（满档，同遥控满杆；逆解约 64° 已到 2000 rpm）；
- 中间线性 `|w| = (|err| − 2) / (90 − 2)`；
- 方向 `w = sign(err) × |w| × GIMBAL_ENCODER_SIGN`；默认 +1：err>0 → w>0（底盘逆时针）→ 把编码角拉回初始值；**符号反了是正反馈，先架起底盘小误差确认**。
- 归位完成（`g_gimbal_homed=1`）后才生效；`homed=0`（归位中/失能/掉线）→ w=0，**不退回老方法**。
- 平移 x/y 始终来自遥控（右摇杆），不受模式/跟随影响（档 2 底盘不使能自然不动）；平移+跟随同时时逆解自动合成；有平移时不改映射（原逆解）。
- **不再有** 0.1° STOP / 纯自转收尾线性 / TRIM：12-20 00:xx 的“去死区 + <300 rpm 收尾”已按用户 12-20 01:25 要求撤掉；恢复 2° 死区 + 原逆解/300 rpm 下限。停稳残差在 2° 内（通常 0.5–2.0°；进死区前沿逆解最小 300 rpm≈16°/s + 斜坡 0.1 s 滑行，会滑进死区停住）。
- 底盘总使能 = `g_rc.enabled` + 滑块 0；档 2 强制不使能；每次使能四轮先归位 HOME（含从档 2 切回档 0/1 时，`stop_all` 清了 `s_enabled_last` → 重新归位）；归位期间不跟随。
- 方向推导：`E = G − C + const`（E 编码角、G 云台空间 yaw、C 底盘角）；`w>0` = 底盘逆时针（`VEH_W_SIGN` 已定）；G 不动时 `ΔE = −ΔC`，故 `w = SIGN(err)` 让 E 回初始值。
- **为什么不是全程满档**：旧 `tmp/chassis_follow_sim.md`（M1/M2 假设）：全程满档（`FULL ≤ DZ`）→ 3.5–4.5 Hz、3.4–7.4° 极限环、峰值 ~15.9 A；比例律 + `FULL=90`（旧 DZ=3 仿真；现 DZ=2 更紧 1°、停稳残差 ≤2°）是 12-19 推荐方向；旧 `tmp/follow_trim_sim.md` 的 0.1° 收尾为 12-20 00:xx 方案，**已废**。
- **云台世界角与底盘解耦（12-21 修复）**：云台速度环原先拿陀螺世界角速度当 4310 相对速度、速度指令未扣底盘角速度 → 底盘跟随转动时电机速度环给云台叠加拖拽力矩 `kd×ω_底盘`，停摇杆时仍在减速的底盘把云台拖过积分目标（“云台跟随底盘”）。现 `gimbal.c` 用 `底盘角速度 = 陀螺角速度 − SIGN×g_dm4310_speed_dps` 从速度指令中扣除；跟随律本身（`vehicle.c` follow_w/死区/满档/方向）未改。耦合仿真 `tmp/follow_couple_sim.py`（非实测）；主机回归加 5 项底盘转动补偿。
- **风险/待定**（评审 H2/H3/H4，未改）：收尾/追赶要时间（旧 M2：base 3/10/30/180° 1.13/1.51/2.11/3.79 s；slow 180° 6.9 s；DZ=2 略快于 DZ=3——若“对不上”指追得慢，去死区不解决，需实测 Ω 后考虑降 FULL/限云台速率）；云台持续转速 > Ω_full → err 累积到 ±180 翻向；云台工作死区（当前 3°；E 对齐到 2° 内；云台 vs 摇杆目标可差 ≤3°）；**R-H2 跟随无进展兜底未加**（编码冻结/硬限位/4310 state≠1 仍会持续转）；FDCAN1 带宽；带平移 6020 转向瞬态未建模；`E_home` 远离 ±180°；符号反是正反馈。云台位置死区内 P=0、积分冻结保留（相持消抖），停摇杆残差在死区内（不处理）；停杆死区等比刹车（12-26）。
- **为什么档 0 云台锁定**：用户 12-20 01:25：跟随关闭后云台保持当前绝对角、不受遥控控制；这样左摇杆 X 只用于底盘老方法旋转；要单独调云台或云台+跟随用档 1/2（档 2 底盘完全不动）。
- **模式实现要点**：gimbal 读 `g_rc.sliders[GIMBAL_MODE_SLIDER]`：`== GIMBAL_MODE_HOLD(0)` → hold；否则吃遥控（档 1/2 及 >2）；`s_hold_last` 检测进入档 0 当拍（目标锚到当前 gyro、清积分/堵转计时）；仅非归位路径处理（归位优先；归位完成后进入档 0 会锚当前角）；失能/掉线/Init 清 `s_hold_last`。`vehicle.c` 读同一滑块：`1 ≤ mode < 2` → follow；`mode ≥ 2` → prep（enable=0）；`mode == 0` → 老方法。
- 监视/调试：`g_chassis_follow_angle_deg`（4310 编码角）、`g_chassis_follow_error_deg`（相对初始值误差；档 1 停稳应在 ±2° 内）、`g_gimbal_homed`、`g_gimbal_target_deg`（档 0 应固定，除非 90° 保护重锚）、`g_gimbal_locked`、`g_6020_angle_deg[]` / `g_3508_target_rpm[]`；看 `g_rc.sliders[1]` 当前档位。

## 4. 陀螺仪（HI226）

| 格式 | 谁解析 | yaw 角速度来源 |
|---|---|---|
| 出厂默认旧格式（`90,A0,B0,C0,D0,F0`，41 B/帧） | `imu_hi226_legacy.c` 兜底 | 0xB0 的 Z 轴（int16 × 0.1°/s） |
| 0x91 IMUSOL（82 B，官方推荐，需 `AT+SETPTL=91`） | 官方 SDK `hipnuc_decoder.c` | `gyr[2]`（deg/s，SDK 转 rad/s） |

两路都按 115200 8N1、100 Hz；yaw 是相对航向（上电为零位附近、±180°、会漂移，逆时针为正）。
旧格式默认帧同时带 0xB0 和 0xD0；若用 `AT+SETPTL` 去掉 0xB0，`g_imu_yaw_rate_dps` 就不会更新。

监视变量（Live Watch）：

| 变量 | 含义 |
|---|---|
| `g_imu_yaw_deg[0..1]` | 偏航角（度，逆时针为正）：0 = USART2，1 = UART8 |
| `g_imu_yaw_rate_dps[0..1]` | 偏航角速度（度/秒，逆时针为正） |
| `g_imu_pitch_deg` / `roll_deg[0..1]` | 俯仰/横滚（度） |
| `g_imu_byte_count[0..1]` | 串口累计字节数（不涨 = 没收到数据） |
| `g_imu_frame_count[0..1]` | 解出的帧数 |
| `g_imu_error_count[0..1]` | 串口 ORE + CRC 错误 |
| `g_imu_online[0..1]` | 1 = 最近 100 ms 内收到帧 |

## 5. 参数入口

- 云台：`User/yuntai/control/gimbal_config.h`（电机量程/ID、MIT kd、遥控映射、虚拟目标/位置环 PI/保护、速度闭环；当前用户参数 `POSITION_KP 25.0`/`KI 7.0`/`I_MAX 140`/`LOCK_SPEED 2`/`RATE_KP 10`/`T ±8`/`HOME -150`/`STEP_MAX 2`/`HOMING 60/25/20`/`CONFIRM 500`/`DZ 2`（12-20/21 调参，保留）；
  12-19 新增 `GIMBAL_ENCODER_HOME_DEG`/`SIGN`、`GIMBAL_HOMING_STEP_MAX_DEG`、`GIMBAL_HOMING_TIMEOUT_MS`；
  12-20 新增 `GIMBAL_HOMING_DONE_DEG`、`GIMBAL_HOMING_KP`、`GIMBAL_HOMING_KI`、`GIMBAL_HOMING_BOOST_DPS`、`GIMBAL_HOMING_PROGRESS_DEG`、`GIMBAL_HOMING_STALL_MS`；
  12-20 01:xx 新增模式档：`GIMBAL_MODE_SLIDER 1`、`GIMBAL_MODE_HOLD 0`、`GIMBAL_MODE_FOLLOW 1`、`GIMBAL_MODE_PREP 2`；
  12-21 速度环扣底盘世界角速度（`gimbal.c` 用 `g_dm4310_speed_dps`）；`dm4310_protocol.h` 力矩量程按 `DM4310_T_MIN/MAX=±8`）；
- 底盘：`User/dipan/vehicle/vehicle_config.h`（电机层/遥控/车体数学；12-19 新增 `VEH_FOLLOW_SLIDER`、`VEH_FOLLOW_LEVEL`、`VEH_FOLLOW_FULL_DEG`；**12-20 01:xx 新增 `VEH_PREP_LEVEL 2`、恢复 `VEH_FOLLOW_DEADZONE_DEG 2.0f`，删除 `VEH_FOLLOW_STOP_DEG`、`VEH_FOLLOW_TRIM_RPM_PER_DEG`**；`VEH_FOLLOW_SLIDER=1`/`LEVEL=1` 与 `GIMBAL_MODE_*` 一致，`vehicle.c` 静态断言）；
- 陀螺仪：`User/yuntai/tuoluoyi/imu/imu_config.h`；串口参数在 `Core/Src/usart.c` + `.ioc`；
- DMA 缓冲：链接脚本 `.dma_buffer` 段（RAM_D1，DTCM 不能被 DMA1 访问）。

## 6. 编译 / 烧录 / 回归

```bat
cd /d F:\RM\YAYA-duolun2
cmake --preset Debug   && cmake --build build/Debug
cmake --preset Release && cmake --build build/Release
powershell -ExecutionPolicy Bypass -File .vscode\flash.ps1
```

已开 `-Wextra -Wshadow`，当前 0 告警。主机回归（不接板子，工作区里）：

```bash
bash C:/dsheee/ssss/checks/imu_hi226/build_and_run.sh     # 陀螺仪 29 项
bash C:/dsheee/ssss/checks/yuntai_motor/build_and_run.sh  # 云台 230 项（原 110 + 归位 87 + 模式 23 + 底盘转动补偿 5 + 停杆主动刹 5）
bash C:/dsheee/ssss/checks/duolun_base/build_and_run.sh   # 底盘 192 项 + 车体数学 96 项（默认 PROJECT=F:/RM/YAYA-duolun 老工程）
PROJECT=F:/RM/YAYA-duolun2 bash C:/dsheee/ssss/checks/duolun_base/build_and_run.sh  # 本工程底盘 282 项（192 + 跟随/模式 90）+ 车体数学 96 项
```

`duolun_base` 会自动识别底盘目录（`User/motor` 或本工程的 `User/dipan/motor`），两个工程都能跑；云台工程的跟随测试读 4310 编码角/归位标志，
主机回归在 `sim_main.c` 里打桩（`g_dm4310_angle_deg`、`g_gimbal_homed`），不编云台源码。改 `VEH_FOLLOW_*`/`GIMBAL_ENCODER_*` 宏不用改测试（期望按宏推导）。
云台回归（`checks/yuntai_motor`）的期望值按 `gimbal_config.h` 的宏推导，**改控制参数不用改测试**；
`reset_case`/`set_gyro_rate` 默认按“静止底盘”打桩（`g_dm4310_speed_dps = ENCODER_SIGN×陀螺角速度`）；底盘转动补偿用 `expected_cmd_motor()` 显式给相对角速度验证；
MIT 帧字节期望仍按 `GIMBAL_MIT_KD=0.5` 写死（改 kd 时同步），力矩满量程测试按 `DM4310_T_MIN/MAX` 宏推导（12-21 改 ±8 后同步）。
云台回归覆盖：MIT 协议/反馈解码、摇杆积分/前馈、速度环、位置环 PI（P + 积分 + 限幅）、2° 死区（当前；原默认 3°；目标保持、不跟实际）、
过冲反号清积分、90° 真实差保护、积分上限/堵转保护（短暂低速不足确认时间不触发、重新朝目标转清零计时、≤停稳阈值慢挪仍判被挡住、
被拖走 >阈值 不触发且拖停后连续确认触发、零偏/慢挪=停稳阈值一半且朝目标仍判基本不动、确认窗口第 confirm-1 拍不触发/第 confirm 拍触发）、
跨 ±180、堵住推满杆、使能/掉线安全；底盘转动补偿 5 项（云台静止/底盘转 ±50°/s 指令扣补偿、静止底盘不变、位置环+底盘 20°/s 综合；12-21 增）；
**当前参数（KP50/KI10/DZ3/RATE_KP1/BRAKE_RATE_KP6.5/LOCK_SPEED2/CONFIRM500/MIT_KD0.7）下 230 项全过**（`ticks_to_blocked_trip` 跟随 `BLOCKED_CONFIRM_MS`）。
归位 87 项（12-19 的 69 项 + 12-20 增 18 项）：已到位首拍完成、编码角偏 20° 按编码差限幅给目标且归位中不吃摇杆、编码差按 STEP_MAX 限幅不触发 90° 保护（±100/±170）、跨 ±180、
**归位容差（0.5×DONE 完成 / 1.5×DONE 未完成 / DONE+0.5° 继续）**、**近目标 (DONE,2°] 助推（输出=PI+BOOST，按宏推导）**、归位高增益输出、完成当拍 target=陀螺 yaw/I 清 0/locked=1、归位后摇杆恢复、
陀螺还在转不结束（先刹车）、4310 离线不归位/上线自动开始、**无进展 1.5 s 早退（|编码差|>2°；目标=实际、locked=1、输出 0、不自动重试）**、**小初差卡住（≤2° 不计停滞）1.5 s 后仍在归位、4 s 超时中止**、失能清 homed/重新使能重新归位、
掉线清 homed/恢复重新归位、**4 s 超时（已在容差内但一直转）中止且重新使能可完成**。
模式 23 项（12-20 01:xx 增）：档 0 从使能起目标=当前绝对角/推左摇杆 200 拍不积分/停稳锁定；档 0 手转 +5° 目标仍保持 30°、位置环按 −5° 拉回、locked=0；档 1 运动中切档 0 目标锚到当前角 23°、清积分、下一拍保持、输出 0；档 0→1 左摇杆从保持角恢复积分、homed 保持；档 2 云台照常吃左摇杆/松杆保持/homed 保持；档 0 下编码角偏 20° 仍先归位（模式不影响归位）、完成后保持当前角不吃遥控。
跟随/模式 90 项（12-19 的 49 项 + 12-20 增 41 项）：**规则**（±179°/±100° 满档方向=SIGN/−SIGN、编码角=HOME 停、0.5×DZ 死区内停、DZ+0.05° 小 w、DZ+20° 线性 `(e−DZ)/(FULL−DZ)`）；
**档 1 跟随**：HOME 不转、±100° 满档、死区内 w=0、刚出死区小 w、线性段、死区内+前进平移照常、+100°+前进同时给、线性段+前进、跨 ±180；**档 0 老方法**：左摇杆满杆 w=−1（满档）、老方法旋转+平移同时、编码角偏 +100° 但左杆 0 → 不跟随（w=0）、arm=0 不使能；**档 1 未归位**：w=0 不退老方法；**档 2 准备**：arm=1+左杆满+右杆前进+编码角偏 100° → 四轮目标全 0，arm=0 也 0；**档 1 arm=0** 不使能；监视变量数值。
当前配置仿真/旧基线：`tmp/current_config_sim.md`（22:13）/ `tmp/review_probe500_out.txt`（22:10）；旧默认基线 `tmp/review_gimbal_pi.md`（`tmp/review_probe_out.txt` 22:05 是 20 ms 旧版，勿当当前）；
12-20 新增：`tmp/homing_tight_sim.md` / `tmp/homing_tight_sim.py`、`tmp/follow_trim_sim.md` / `tmp/follow_trim_sim.py`（仿真，非实测）；
12-19 旧仿真：`tmp/homing_sim.md`、`tmp/chassis_follow_sim.md`。

## 7. 验证记录与已知限制（2026-12-19 晚 – 12-20）

| 项 | 结果 |
|---|---|
| Debug 编译 | 0 告警，FLASH **63564 B / 6.06%**（12-20 00:xx 重编；12-19 23:0x 版 62820/5.99% 已烧台架；旧 22:13 未启用底盘 55232/5.27%） |
| Release 编译 | 0 告警，FLASH **33984 B / 3.24%**（12-20 00:xx 重编；旧 33540/3.20%、28928/2.76%） |
| RAM | DTCM 7688 B（Debug）/ 7744 B（Release）（含遥控向量表副本 + 底盘电机状态）、RAM_D1 8 KB（DMA 缓冲） |
| 主机回归 | 陀螺仪 29 项 + 云台 **197 项**（110 + 归位 87）+ 本工程底盘 **285 项**（192 + 跟随 93）+ 车体数学 96 项 + 老工程底盘 192+96 项全过（12-20 00:5x 复核；期望按 config 宏推导；`duolun_base` 两工程都跑） |
| 底盘启用 + 跟随（12-19/12-20） | main 启用 `MotorCan_Init`/`Vehicle_Init`/`HAL_FDCAN_Start(&hfdcan1)`/`Vehicle_Task1ms`/`MotorCan_Task1ms`；12-20 00:xx 跟随去死区 + 纯自转收尾（STOP 0.1°/FULL 90°/TRIM 66.67）、滑块=1（rc-tune“滑块 2”/通道 1）；主机回归 285 项 + `tmp/follow_trim_sim.md`（**该方案已于 12-20 01:25 撤掉，见最后一行**）；**用户已烧 12-19 23:50 版台架；12-20 版未烧录** |
| 4310 编码器归位（12-20 精确版） | 归位容差 0.2° + 归位高增益 KP40/KI15 + 近目标助推 8→12 dps（H1 修正）+ 无进展 1.5 s 早退（>2°）+ 4 s 超时；HOME=-150°/STEP_MAX=3°（用户 23:49/23:50）；正常 KP10/KI6/2° 死区（用户 00:18 调参）；主机回归 87 项归位 + `tmp/homing_tight_sim.md`；**12-20 版未烧录** |
| 12-20 评审（`tmp/review2_deadzone_fix.md`，独立 reviewer） | **无新 Blocker**；回归复核（H1 修正前 00:13 构建）云台 191/191、本工程底盘 286/286 全过、状态机/复位/当拍切换/失能掉线/90°/超时/重归位通过、滑块证据基本充分；**H1（高）** 小初差（0.22–1.5°）×高摩擦（≥0.38–0.40）旧 BOOST8/近目标计 stall 会 1.5 s 误中止 → 已修：BOOST 12 + 近目标 ≤2° 不计停滞 + 进 DONE 清积分；**H2（高）** 收尾 1–3.8 s（slow 6.9 s）、>180° wrap、云台 2° 工作死区保留；**H3** R-H2 无进展兜底/满杆>Ω 未改；**H4** 左摇杆共用待定；M1（gimbal.c include）、M2（TRIM 门/STOP=0）、M3（测试宏推导）、M4（进 DONE 清积分）已改；M5/M6 风险与文档已同步；**注：M2 涉及的 STOP/TRIM 已在 12-20 01:25 按用户要求随死区恢复而删除，见下条** |
| 12-20 01:25 用户新要求 | 跟随关闭（档 0）云台保持当前绝对角、不受遥控；跟随死区加回 **2°**；模式滑块 0/1→**0/1/2**，新增档 2“准备”（只有云台受控、底盘不启用）；rc-tune 保存设置“滑块 2”值已改 `[0,1,2]`；用户 00:18 调 `KP 10/KI 6` 保留；**本轮不做仿真，重点编译/回归**（Debug 63400 B/6.05%、Release 33920 B/3.23% 0 告警；陀螺仪 29、云台 220、本工程底盘 282+96、老工程 192+96 全过）；**01:xx 这版未烧录** |
| 12-26 停杆死区等比刹车 + 积分相持 + clangd 修复 | 用户反馈：只底盘旋转/云台保持绝对角时抖动（纯 P/积分被清后果），持续相持差；停杆进死区后应按陀螺角速度等比刹车，并恢复积分辅助相持；VSCode 仍报头文件错误。`gimbal.c`：速度环恢复固定 `GIMBAL_RATE_KP=1`；仅 `stick==0 && in_deadzone && !homing` 时 `speed_command -= GIMBAL_BRAKE_RATE_KP×gyro_dps`（按角速度等比刹车）；死区内积分恢复冻结保留（不再清；归位仍清）；打杆阶段完全原逻辑。测试更新期望 helper（`expected_cmd_brake_deadzone`、死区积分冻结）、MIT 帧按当前 `KD=0.7` 字节、follow 测试 clamp 兼容 `FULL=20`；云台 230 项、本工程底盘 282+96、老工程 192+96、陀螺仪 29 全过；构建 Debug 63448 B/6.05%、Release 33956 B/3.24%、0 告警。VSCode 真因：用 clangd（cpptools 被禁用），clangd 找不到 `build/Debug/compile_commands.json`；新增根目录 `.clangd`（`CompilationDatabase: build/Debug`），`clangd --check` 0 errors。**未烧录、未台架、未仿真** |
| 12-23 停杆主动刹 + VSCode 头文件修复 | 用户反馈“提前减速会影响跟手，去掉；打杆阶段不能影响，停杆主动刹做好；残差不用管；VSCode 打开报头文件找不到”。`gimbal.c`：去掉接近限速；打杆阶段恢复原逻辑（正常 `RATE_KP`、死区内同号积分冻结）；摇杆归零（`stick==0`，非归位）时主动刹：死区内清积分/P=0，速度环增益切 `GIMBAL_BRAKE_RATE_KP=3.0`（死区外位置环 PI 不变、速度环同样用该增益）；归位路径不变。新增 `.vscode/c_cpp_properties.json`（includePath 全列 + `compileCommands=build/Debug/compile_commands.json` + 工具链 compilerPath）。参数：`KP50/KI10/DZ4/RATE_KP1/BRAKE_RATE_KP3/T±15/HOMING50/25/15`（保留；删 `APPROACH_GAIN`/`DEADZONE_RATE_KP`，合并为 `BRAKE_RATE_KP`）；测试 231→**230**（`test_active_braking` 验证停杆刹/打杆不受影响）；构建 Debug **63484 B/6.05%**（DTCM 7688）、Release **33952 B/3.24%**（DTCM 7744）、0 告警；陀螺仪 29、云台 230、本工程底盘 282+96、老工程 192+96 全过；**未烧录、未台架、未仿真** |
| 12-21 底盘跟随逻辑修复 | 用户台架反馈：跟随档 1 停摇杆云台过冲、像“云台跟随底盘”，档 0 底盘转动时云台稳。**根因**：4310 MIT 速度环控相对底盘关节角速度，`gimbal.c` 速度环却用陀螺世界角速度且指令未扣底盘角速度 → 底盘转动给云台叠加拖拽力矩 `kd×ω_底盘`；停摇杆后底盘还在减速回 E=HOME，把云台拖过积分目标（死区外/边界），看起来是底盘停等云台。**修复**：`gimbal.c` 计算 `底盘角速度 = 陀螺角速度 − GIMBAL_ENCODER_SIGN×g_dm4310_speed_dps` 并从速度指令扣除（静止底盘与原公式一致）；跟随律未改。测试：`checks/yuntai_motor` +5 项（220→**225**），期望按宏推导；T 满量程测试改按 `DM4310_T_MIN/MAX`（用户 12-21 把 T 改 ±8 导致旧硬编码 ±7 失败）。**构建/回归**：Debug 63428 B/6.05%（DTCM 7688）、Release 33948 B/3.24%（DTCM 7744）、0 告警；陀螺仪 29、云台 225、本工程底盘 282+96、老工程 192+96 全过。**仿真**：`tmp/follow_couple_sim.py`（耦合模型，非实测）：当前参数修复前后过冲/终值见交接 §0.0；**12-21 版未烧录** |
| 12-20 台架反馈（用户） | 用户 12-20 00:00 左右：滑块已加；**编码归位不准确**（旧 2° 容差小初差停 1.67–1.98°，+STEP_MAX=3 大初差 4 s 超时）；**底盘与云台转动快了停止时对不上**（旧跟随死区 3° → 停稳差 2–3° + 归位残差；旧慢转时还抖）；要求去掉死区 → 本轮改（见上）；用户已烧 12-19 23:50 构建（HOME=-150、STEP_MAX=3）；**12-20 版待烧录验证** |
| 跟随/归位仿真（不是实测） | `tmp/chassis_follow_sim.md`（22:56；FULL=90/DZ=3 推荐；全程满档→3.5–4.5 Hz、3.4–7.4° 极限环、峰值 ~15.9 A；满档 Ω 54–177°/s、基线 106°/s；满档滑行 35.5°；转云台 60°/s 滞后 F90≈29°/F60≈21.5°；云台持续 >Ω 时 err 到 ±180 翻向；带平移 6020 转向未建模）；`tmp/homing_sim.md`（22:53；±2..180° 归位 0.001–0.949 s、过冲 ≤1.54°、末 |e| ≤2°、无保护误触发；符号反/编码冻结/2.1° 障碍靠 4 s 超时；重载过冲 3.5–5.4°） |
| 陀螺仪实机 | 两路都收到数据（1 号 UART8；2 号 USART2/PD5/PD6，100 Hz 旧格式 0xB0/D0，yaw + yaw 角速度都有；12-19 复测两路 online）；yaw 角速度解析由主机回归覆盖；12-17 晚 U8 无数据排查见错题本错题 8（信号没进 MCU，非固件问题） |
| FDCAN2 / 电机 | 实机验证：FDCAN2 能发帧、DM4310 反馈持续在线（`g_dm4310_online=1`）；12-19 复测在线 |
| 新云台控制 | **12-19 傍晚台架试转/调参 = 旧归位方案**（`HOLD_GAIN 2.0 / RATE_KP 1.2 / CMD_MAX 250 / LOCK_SPEED 3`，17:35 Debug 构建，旧机制）；**12-19 晚改成位置环 PI**；**用户 21:18 调参 KP 5→8 / DZ 3→2 / RATE_KP 1.2→1.06、22:03 调参 CONFIRM 20→500（有意，延长堵转确认；台架依据待用户补充）**，22:13:39 重编 Debug/Release（22:13:36 同步 gimbal.c 2° 注释；55232/5.27%、28928/2.76%）；**已烧 PI 新构建并台架调过（用户 22:10 确认）**；具体台架现象/调参依据/是否已烧 500 ms 版本待用户补充；22:00 只读探板因探针/板子未连失败（`unable to find a matching CMSIS-DAP device`）；17:35 旧构建/17:40 快照为历史 |
| 新 PI 仿真（当前配置，不是实测） | `tmp/current_config_sim.md`（22:13）/ `tmp/review_probe500_out.txt`（22:10；100 Hz 基准对象；**KP8/DZ2/RATE_KP1.06/CONFIRM500**；`tmp/gimbal_pi_sim.py` 已同步参数）：自由归位 5/10/20/30/60/85/89° ≈ 0.26/0.29/0.32/0.65/0.43/0.50/0.52 s、过冲 ≤1.4°、末误差在 2° 内（5–20° 约 1.8–2.0°、30–89° ≤1.4°）、无保护；**按住 5/10/20/30/60/85° ≈ 5.30/2.91/1.71/1.31/0.91/0.79 s** 触发积分上限保护（CONFIRM 500 ms；旧 20 ms 基线 4.83/2.43/1.23/0.83/0.43/0.31 s）；手推 60° 按 0.2/0.5 s→归位、0.9 s→重锚；85° 0.25/0.6 s→归位、0.9 s→重锚；30° 1.0 s→归位、1.5 s→重锚；89.5°→归位；90°/95°→90° 重锚；慢拖 60/85° 1 s→归位；慢推 100°→90°（target≈91.8/90.9/90.6°）；2.5°/3° 按住约 10.1/8.5 s 也会重锚（≤2° 永不触发）；堵杆：满杆 90°@0.50 s、0.7 杆 90°@0.71 s、半杆 90°@1.00 s、临界约 0.37–0.38 杆（0.37 积分先 89.8°@1.35 s、0.38 90° 先 @1.32 s）、0.3 杆 77.9°@1.44 s、0.2 杆 59.6°@1.65 s；底盘稳态 60/120/180/200 ≈ 1.98/2.01/2.15/2.24°、阶跃峰 5.1/8.4/11.8/12.9°@0.30 s、回 ≤2.5° 约 1.5/2.2/2.7/2.8 s；保持上限约 200–210°/s（200/205 稳、206 边缘、≥206.5 积分重锚；210 重锚 @2.31 s/≈14.5°、下次 4.65 s；240 90°@2.66 s；300 每 ~0.96 s 90°；240°/s 0.5 s 脉冲停后 0.16 s 回 ≤2.5°）；零偏约 ±2.5°/s 内稳（0.91 s）、±2.8 多数 0.91–1.29 s、±2.9 很散（0.97–5.66 s；±2.95 多数漏）、±3.0+0.1 噪声基本漏（无噪声 ±3.0/±3.05 仍 0.91 s、±3.1 漏）；±0.15 Nm 归位 ≤0.7°。**仿真结论，台架结果待用户补充** |
| 评审仿真（旧默认基线，不是实测） | `tmp/review_gimbal_pi.md`（独立评审，100 Hz 基准对象；**旧默认基线 KP5/DZ3/RATE_KP1.2/CONFIRM20**；脚本 `tmp/review_suite1..8.py`；结论：判据无 blocker）：旧基线底盘阶跃 60/120/180/200°/s 峰 6.9/11.3/15.7/17.2°@0.4 s、回 3° 约 1.2/1.5/1.8/1.9 s、稳态约 3°、210 积分重锚 @1.45 s/18.5°、240 90°@2.59 s；旧基线按住 60/30/20/10/5° ≈ 0.42–0.43/0.82–0.83/1.22/2.42–2.43/4.8 s；旧基线堵杆：满杆 90° 先 0.50 s、半杆积分先 0.75 s/67.5°、**`I_MAX > 22.5×KI` 只适用短确认（≤~50 ms）**；旧基线行为边界：60° <~0.42 s、85° <~0.30 s、30° <~0.82 s 才归位（**当前 500 ms 下按住时间已变长，见上/交接 §5**）；调参扫描（旧基线）：180°/s 需 `KP≥4`、`RATE_KP≥1.0`、`CMD_MAX 250`、`I_MAX≥100`；`I_MAX=80`/`CMD_MAX=200`/`RATE_KP=0.8`/`KP=2` 失步；240°/s 需 `I_MAX≈160` + `CMD_MAX≈300–350`；`RATE_KP 1.06` 已贴 1.0 边界（旧扫描 1.0 仍保持但 I≈109、<1.0 失步）；KP=8 在旧基线 180° 仍保持（I≈95–99）；行为边界（≥90° 重锚、堵满杆松手残留目标、89.5° 归位）仍成立；详见交接 §5/§8/§9。**仿真结论，台架结果待用户补充** |
| 底盘实机 | 底盘基线在 `F:\RM\YAYA-duolun` 上验证过（转向/驱动/归位/遥控）；**本工程启用后没实机跑过**（12-19 晚只做主机回归+仿真，未烧录）；启用后先架起底盘确认转向/驱动方向、Ω_full、跟随方向符号，再落地 |

> 2026-12-13 现场诊断结论（已修）：固件在跑但 FDCAN1/FDCAN2 的 `CCCR.INIT` 永远是 1、`PSR` 停在复位值 0x707、
> `TXBTO=0`，一帧 CAN 都发不出。原因是 H7 的 FDCAN 内核时钟经过 CCU、代码漏了 `HAL_FDCAN_ConfigClockCalibration`
> 旁路；补在 `MX_FDCAN1_Init()`，恢复逻辑改为看 `CCCR.INIT`。详见错题本技能 `cuotiben`。

已知限制 / 要上电确认的点：

1. **方向/符号**（首次上电或换电机/换 IMU 安装后先确认，手扶/空载）：
   - 先看陀螺仪符号：手转云台逆时针 → `g_imu_yaw_deg[0]` 增大、`g_imu_yaw_rate_dps[0]` 为正；
     两者符号不一致/反了，先查 HI226 安装方向或配置；
   - 推左摇杆 X：`g_gimbal_target_deg` 应在 ±180 内按杆量变化（推右 = 顺时针、目标角减小）；
   - 云台实际转向要和目标一致、不能越转越快（正反馈）：若反了/飞车 → `GIMBAL_MOTOR_SIGN` 改 `-1`；
   - 摇杆左右反了 → `GIMBAL_YAW_SIGN` 改 `+1`；
2. **当前增益**（`gimbal_config.h`，22:09:46）：
   - **用户调参（别改回）**：21:18 `POSITION_KP 5.0→8.0`、`VIRTUAL_DEADZONE_DEG 3.0→2.0`、`RATE_KP 1.2→1.06`；22:03 `BLOCKED_CONFIRM_MS 20→500`；**12-20 00:18 `POSITION_KP 8.0→10.0`、`POSITION_KI 5.0→6.0`**（用户台架再调；台架依据待补充）。
   - **初始默认（未台架调参）**：`INTEGRAL_MAX_DPS 120`。
   - **12-19 沿用/实测**：`MIT_KD 0.5`、`CMD_MAX 250`、`LOCK_SPEED 3`（现同时作停稳/基本不动阈值）、`YAW_RATE 180`、`LOCK_ANGLE 90`、方向符号、`DEADZONE 60`。
   调参直觉：回位慢/发软 → 加 KP、KI 或积分上限；抖/过冲 → 降 KP、KI 或 kd/RATE_KP；堵转保护太慢 → 减积分上限/确认时间或加 KI
   （堵转触发时间 ≈ 积分上限 /（KI × 角度误差）+ CONFIRM）；太小顶不动摩擦/负载，太大堵转保护失去意义；
   `BLOCKED_CONFIRM_MS` 太短易被换向/噪声误触发、太长按住重锚变慢且贴阈值零偏更敏感；`LOCK_SPEED` 太大易把慢挪/被拖误判成基本不动、太小零偏/噪声会延后触发；`CMD_MAX` 跟不上/加速慢可加（上限自己权衡）。
   - **RATE_KP 1.06 贴 1.0 边界**：旧扫描 RATE_KP=1.0 时 180°/s 仍保持但 I≈109（余量更小），<1.0 会失步；KP8/DZ2/RATE_KP1.06 旧仿真 180°/s 稳态 2.15°、peakI 99、无保护（用户 00:18 已改 KP10/KI6，未重跑） → **别再降 RATE_KP**；要余量优先加 KP/I_MAX。
   - **调参边界（旧默认基线扫描；详见 `tmp/review_gimbal_pi.md`）**：180°/s 保持需 `KP≥4`、`RATE_KP≥1.0`、`CMD_MAX 250`、`I_MAX≥100`；`I_MAX=80`/`CMD_MAX=200`/`RATE_KP=0.8`/`KP=2` 会失步/触发保护；240°/s 需 `I_MAX≈160` + `CMD_MAX≈300–350`；`I_MAX<100` 时 180°/s 失步；KP=8 在旧基线 180° 仍保持（I≈95–99）；`KI` 5→8/10 可缩底盘收敛（旧基线 1.8→1.2/1.0 s）但保护更快/过冲更大；`I_MAX>22.5×KI` 只在短确认（≤~50 ms）保证满杆 90° 先，500 ms 下不适用。
   - **底盘瞬态（当前配置，仿真）**：稳态 60/120/180/200° ≈ 1.98/2.01/2.15/2.24°；阶跃峰 5.1/8.4/11.8/12.9°@0.30 s、回 ≤2.5° 约 1.5/2.2/2.7/2.8 s；保持上限约 200–210°/s（200/205 稳、206 边缘、≥206.5 积分重锚；210 重锚 @2.31 s/≈14.5°、下次 4.65 s；240 90°@2.66 s；300 每 ~0.96 s 90°；240°/s 0.5 s 脉冲可恢复）；旧默认基线：稳态约 3°、峰 6.9/11.3/15.7/17.2°@0.4 s、回 3° 约 1.2/1.5/1.8/1.9 s、210 @1.45 s/18.5°。台架以实测为准。
   - **行为边界（当前 CONFIRM=500，仿真，需向用户确认；详见交接 §5/§9 与 `tmp/current_config_sim.md`）**：手推/外力 <90° 且按住 < 积分上限/(KI×误差绝对值)+500 ms 才归位（60° 约 <0.90 s、85° 约 <0.79 s、30° 约 <1.30 s、20° 约 <1.71 s、10° 约 <2.90 s、5° 约 <5.30 s）；按住更久/≥90° 重锚（60° 按 0.9 s 留在 60°；推 95° 停 95°；慢推 100° target≈90.6–91.8°、停约 92.5–93.7°），不回原目标；89.5° 仍归位；2.5°/3° 按住约 10.1/8.5 s 也会重锚（≤2° 永不触发）；堵满杆后同时松手+松杆 `target` 最多残留约 90°（旧方案同样；可选 latch 未实现，待用户定）；`g_gimbal_locked=1` 只表示 2° 死区内停稳，**不代表 target=实际**（目标 30/实际 29 静止也是 1）。
   - 堵转判据是“积分到上限 + 基本不动（速度阈值 + 确认时间）”，**不是 `e×gyro` 符号**（旧判据零偏同向会漏触发、慢拖会中途放弃归位，见错题 11）；零偏（500 ms）：约 ±2.5°/s 内稳定（0.91 s）、±2.8 多数 0.91–1.29 s、±2.9 很散（0.97–5.66 s；±2.95 多数漏）、±3.0+0.1 噪声基本漏（无噪声 ±3.0/±3.05 仍 0.91 s、±3.1 漏；旧 20 ms ±3.0 仍 0.43–0.45 s）；实际 HI226 静止约 0.1°/s 量级（台架先看静止 `g_imu_yaw_rate_dps[0]`）。
   - 若用户把 CONFIRM 改回 20 ms：按住/被挡触发整体快约 0.48 s；半杆堵住改由积分先触发（约 0.75 s/67.5°）；`I_MAX>22.5×KI` 才适用。
3. **陀螺仪安装**：`g_imu_yaw_rate_dps` 取陀螺 Z 轴（逆时针为正），要求 HI226 平放、Z 朝上；装反了 yaw/角速度符号会反；
4. **IMU 路号**：`GIMBAL_IMU_INDEX = 0`（USART2），接在 UART8 就改 1；
5. **FDCAN2 接线**：DM4310 接 PB12(RX)/PB13(TX) 的 CANH/CANL，1 Mbit/s、120 Ω 终端；上电先看 `g_dm4310_can_ready`；
6. **电机 ID/量程**：默认控制 ID 0x02、反馈按低 4 位识别；MIT 量程 ±3.14 rad / ±30 rad/s / `DM4310_T_MIN/MAX`（当前 ±8 Nm，12-21 用户改；原 ±7）要和电机上位机一致；
7. **遥控**：接收机 TX → PB11，115200、20 字节 A5 5A 模拟帧；真 DR16（100 kbps、反相、18 字节）要改解析层；
   没接收机用 rc-tune 模拟（写 g_rc）；USART3 + TIM5 由驱动接管，不要加进 CubeMX/ioc；
8. **底盘已启用**（12-19 晚）：`User/dipan/motor/` + `User/dipan/vehicle/` + `User/PID` 在构建里；
   main 调 `MotorCan_Init` → `Vehicle_Init` → `HAL_FDCAN_Start(&hfdcan1)`，循环里 `Vehicle_Task1ms` → `MotorCan_Task1ms`；
   底盘总使能 = `g_rc.enabled` + 滑块 0 ≥1；FDCAN1 已启动、反馈经 main.c 分发到 `MotorCan_OnRxFifo0`；
9. **左摇杆 X 共用（12-20 01:25 起按模式分离）**：云台 yaw（`GIMBAL_AXIS_YAW = 0`）与底盘旋转（`VEH_AXIS_W = 0`）仍映射同一根左摇杆 X，但按模式滑块分工：
   - **档 0 跟随关闭**：云台在 gimbal 里锁定保持当前绝对角、**不吃左摇杆**；左摇杆 X 只给底盘老方法 w；右摇杆平移照常；
   - **档 1 跟随**：左摇杆 X 转云台；底盘 w 由 4310 编码角接管（底盘追）；左摇杆 X 不直接给底盘；
   - **档 2 准备**：左摇杆 X 转云台；底盘不启用（左/右摇杆都不动底盘）；
   即同一根轴不会同时转云台+底盘；若档 0 想让云台也吃左摇杆/或加解锁条件，告诉用户（见 §8 待确认）；
10. **FDCAN1 带宽**：8 颗电机全在 1 Mbit/s FDCAN1（8×1 kHz 反馈 + 2 帧/ms 控制，旧工程文档估算约 1.1 Mbps，接近/超过上限）→
   实车可能出现丢帧/bus-off；先按现状跑，出问题再考虑分 CAN2（但 FDCAN2 已被 4310 占用，需重新规划）；
11. **跟随方向/边界**：`GIMBAL_ENCODER_SIGN` 反了是正反馈（满档乱转/±180 翻向）；`E_home` 建议远离 ±180°；云台持续转速 > 底盘满档时
   err 会累积到 ±180 后 wrap 翻向（底盘来回摆）；跟随模式下不要长时间满杆转云台，是否限制云台最大转速待用户定；
   **12-20 01:25 起**：跟随死区加回 **2°**（`VEH_FOLLOW_DEADZONE_DEG`）；`|e|≤2°` w=0、`≥90°` 满档、中间 `(|e|−2)/88`；
   停稳残差在 2° 内（通常 0.5–2.0°；进死区前原逆解最低 300 rpm≈16°/s 会滑入死区）；**已删 STOP 0.1°/纯自转收尾/TRIM**；有平移时仍原逆解（300 rpm 下限）；
   旧 `tmp/follow_trim_sim.md`（0.1° 收尾/<300 rpm）仅历史参考；
12. **4310 编码器归位（12-20 精确版）**：`GIMBAL_ENCODER_SIGN` 仍建议手转验证（反了/被挡/卡死 ~1.5 s 无进展早退，不再 4 s 一直转）；
   `HOME=-150°`、`STEP_MAX=3°` 为用户 12-19 23:49/23:50 设定；归位期间不吃摇杆、跟随不放行；正常归位 ~0.1–1.5 s（摩擦 0.42–0.50 仿真 2.4–3.3 s，接近 4 s 超时）；
   归位用独立 KP60/KI25/BOOST20/DONE0.2°、STEP_MAX 2°（用户 12-20/21 调参），**正常工作仍 KP25/KI7/2° 死区/LOCK_SPEED2°/s**；归位末端若抖/过冲可降 KP/BOOST 或放大 DONE；
   归位期间底盘必须不动（>LOCK_SPEED 转动时归位不结束，停转后才结束/超时）；编码反馈冻结/小障碍靠 1.5 s 早退；4 s 超时兜底“已在容差内却一直转”等；
13. **跟随与云台闭环耦合（12-21 修）**：4310 MIT 速度反馈/指令是相对底盘关节角速度，陀螺仪是世界角速度，两者差底盘角速度；原速度环直接拿陀螺世界角速度、指令不扣底盘角速度 → 底盘转动的拖拽力矩 `kd×ω_底盘` 把云台拖着走（跟随档停摇杆过冲、“云台跟随底盘”）；现 `gimbal.c` 用 `g_dm4310_speed_dps` 算底盘角速度并从速度指令扣除（见 §3 第 4 条）；静止底盘原公式不变；档 0 锁定也不受底盘转速影响。剩余注意：位置 2° 死区内 P=0，停摇杆残差/过冲天然在死区边界（100 Hz 采样下可略超 2°），要更小需改死区/停机策略（待用户定）；带平移时 6020 转向瞬态（40–79°）未建模，仍是主要台架风险；
16. **12-20 01:xx 台架待验证**：三档模式（档 0 云台锁定/左摇杆只转底盘；档 2 底盘完全不动；档 1 跟随 2° 死区停稳 ≤2°）；rc-tune 滑块 2 是否出现 3 档；归位高增益/助推在真实摩擦下是否抖/过冲/误早退；用户 00:18 改 KP10/KI6 后的手感/过冲/保护边界；
14. 没开 D-Cache；以后开要注意 DMA 缓冲和遥控向量表副本的 cache 维护；
15. 底盘工程 `F:\RM\YAYA-duolun` 的 `fdcan.c` 也缺 CCU 旁路（其他工程不动；本工程已在 `MX_FDCAN1_Init` 补好，
    底盘恢复后的 `recover_bus_off` 也按错题本同时看 `PSR.BO` / `CCCR.INIT`）。

## 8. 下一步 / 待用户确认（2026-12-21 22:xx 更新）

> **12-21 版（速度环底盘角速度补偿）已编译/回归、未烧录**；当前用户参数为 KP25/KI7/I_MAX140/RATE_KP10/LOCK_SPEED2/STEP_MAX2/HOMING 60/25/20/T ±8（12-20/21 调参，别改回）。
> 下一步：烧录后先验证跟随档 1 停摇杆过冲/档 0 稳定性；底盘拖拽已从控制律上去掉，`RATE_KP 10/KP25` 是之前为对抗拖动调的，若修复后过冲/发硬可再按台架手感回调（先问用户）。**未明确指令不烧录、不改回用户参数**。
> **本轮不做仿真**（用户 01:25 指示）；旧 `tmp/follow_trim_sim.md` 仅历史；归位依据 `tmp/homing_tight_sim.md`（H1 修正后）。

### 8.1 本轮（12-20 01:25）已改（等编译/台架）

1. **模式滑块三档 0/1/2**（`VEH_FOLLOW_SLIDER=1` = rc-tune“滑块 2”/通道 1；已把 rc-tune 保存设置档位值改为 `[0,1,2]`，备份 `tmp/state.vscdb.bak_20261220_before_slider3`；VSCode 重开/重开 rc-tune 面板生效）：
   - **0 跟随关闭**：底盘旋转 = 左摇杆 X（老方法）；**云台保持当前绝对角、不吃遥控**（进档当拍锚当前 gyro、清积分；之后位置环保持；被推 >2° 回位、≥90° 保护重锚）。
   - **1 跟随**：云台吃遥控；底盘跟随 4310 编码角（**2° 死区**）；归位完成前 w=0 不退老方法。
   - **2 准备**：只有云台吃遥控；**底盘不启用**（arm 拨上/平移/旋转都不动；enable=0 → stop_all）。
   - 其它 >2 按准备；`1 ≤ 档位 < 2` 跟随；0 老方法；gimbal 侧仅档 0 锁定、其它吃遥控；`vehicle.c` 静态断言与 `gimbal_config.h` 一致。
2. **跟随死区恢复 2°**：`VEH_FOLLOW_DEADZONE_DEG 2.0f`；`|e|≤2°` w=0、`≥90°` 满档、中间 `(|e|−2)/(90−2)`；**删除** `VEH_FOLLOW_STOP_DEG`/`VEH_FOLLOW_TRIM_RPM_PER_DEG`/`follow_trim_rpm`/纯自转收尾（恢复 12-19 的死区律 + 原逆解/300 rpm 下限）；停稳残差 ≤2°（通常 0.5–2.0°）。
3. **保留**：用户 12-20 00:18 `KP10/KI6`、21:18 `DZ2/RATE_KP1.06`、22:03 `CONFIRM500`、23:49 `HOME=-150`、23:50 `STEP_MAX=3`；归位 0.2°/BOOST12/近目标豁免/进 DONE 清积分；正常 2° 工作死区；底盘参数/符号。
4. 编译/回归：Debug **63400 B / 6.05%**（DTCM 7688）、Release **33920 B / 3.23%**（DTCM 7744）、0 告警；陀螺仪 29、云台 **220**（110+归位87+模式23）、本工程底盘 **282**（192+跟随90）+96、老工程 192+96 全过。**本轮未仿真**。

### 8.2 待用户确认/实测（按优先级）

1. **rc-tune 三档**：重开 VSCode / rc-tune 面板看“滑块 2”是否有 3 档（0/1/2）；若面板仍显示 2 档，可在设置里把档位值填 `0,1,2`（已改保存设置；扩展缓存可能需重开窗口）；若新滑块实际不是通道 1 告诉我。
2. **档 0（先架起底盘、arm=0/1）**：滑块=0、rc-tune 使能；推左摇杆 X：云台应**不动**（`g_gimbal_target_deg` 固定=进入档 0 时角度；手推云台 >2° 会回位）；arm=1 时左摇杆 X 只转底盘（老方法）、右摇杆平移照常；手转云台（编码角变化）底盘不跟随。
3. **档 2 准备**：滑块=2、arm=1；推左/右摇杆：**云台正常转**、底盘四轮不动（`g_3508_target_rpm=0`、`g_6020` 不动）；从档 2 切回档 1/0 时四轮会重新归位 HOME 再动（正常，`stop_all` 清了使能上升沿）。
4. **档 1 跟随（2° 死区）**：小误差 3/10° → 大误差 30/60/100/179°：看 `g_chassis_follow_error_deg` 停稳是否在 **±2° 内**（通常 0.5–2.0°；进死区前沿 300 rpm 滑入）、有无过冲/反向/二次修正；不再看 0.1°/低速收尾；若停稳残差偏大（>2°）/冲过头 → 检查机械/反馈或减 DZ（如 1.5°，但会回到更紧的收尾）；若“对不上”是追得慢 → 实测 Ω 后考虑降 FULL/限云台速率（H2）。
5. **归位**（同上一版，未改）：停在 HOME 附近 0.2–1.5° 再上电应 ≤~1 s 完成；大初差 30/60/100/170°；末值 -150±0.2°；抖/过冲→降 KP/BOOST/加 DONE；慢/超时→加 TIMEOUT/KP；被挡 >2° ~1.5 s、≤2° 4 s 超时。
6. **H2/H3/H4 待定**：收尾时间（旧 M2 1–3.8 s，slow 6.9 s）；云台满杆 180°/s > Ω → ±180 wrap；**R-H2 跟随无进展兜底未加**（编码冻结/硬限位/4310 state≠1 仍会持续转）；云台 2° 工作死区保留；`SIGN` 手转；`HOME=-150` 行程；每次使能/恢复重归位；中止 homed=0 不放行；`g_gimbal_integral_dps`/latch；FDCAN1 带宽；底盘高转速；手推语义；切换平滑。
7. **既有云台行为边界**（KP10/KI6/DZ2/RATE_KP1.06/CONFIRM500；用户 00:18 改 KP/KI 后**未重跑仿真**，旧边界数值见 §7/交接，以台架为准）：手推 <90° 且按住 < 上限/(KI×|e|)+500 ms 才归位；≥90° 重锚；堵满杆松手残留目标；`g_gimbal_locked` 只表示 2° 死区内停稳。

### 8.2 台架验收清单（12-20 01:xx 版，烧录后按顺序；先架起底盘/空载）

- **烧录前**：确认 `gimbal_config.h`：`HOME=-150`、`STEP_MAX=3`、`SIGN=+1`、`KP=10`、`KI=6`、`BOOST=12`；`vehicle_config.h`：`VEH_FOLLOW_SLIDER=1`、`LEVEL=1`、`PREP=2`、`DZ=2.0`、`FULL=90.0`；重编 Debug 0 告警（当前 `63400 B / 6.05%`，ELF 12-20 01:xx）。
- **① 归位**（档 0 也可以归位，归位不受档位影响；先不接底盘/arm=0）：同 12-20 00:xx 清单（HOME 附近 ≤1 s；大初差；-150±0.2°；抖/过冲/超时调参）。
- **② 模式三档**（架起底盘）：
  - 档 0：云台保持不动（目标固定）；arm=1 左摇杆 X 只转底盘；右摇杆平移照常；E 偏着也不跟随；
  - 档 2：arm=1，左/右摇杆 → 云台动、底盘全不动；arm=0 也全不动；
  - 档 1：云台转 + 底盘跟随 2° 死区；小/大误差停稳 ≤2°；平移+跟随正常；切回档 0 云台停在当前绝对角、底盘回左摇杆；再切档 1 底盘重新对齐；
  - 档 2→档 1/0：四轮重新归位 HOME 后再动（正常）。
- **③ 跟随**：同旧清单的小/大误差、Ω_full、长时转云台 wrap、平移+跟随、云台闭环联调；判据改为停稳 ≤2°（不再 0.1°/<300 rpm）。
- **④ 异常**：4310/IMU 掉线 → homed=0、w=0、底盘停；恢复重归位；失能/急停→停；归位中摇杆忽略；被挡 >2° ~1.5 s / ≤2° 4 s；档 2 强制停底盘。
- **⑤ 调参**：`GIMBAL_HOMING_*`、`VEH_FOLLOW_DEADZONE_DEG`、`VEH_FOLLOW_FULL_DEG`、`GIMBAL_MODE_*`/`VEH_PREP_LEVEL`、`GIMBAL_ENCODER_HOME_DEG/SIGN`；改完重跑 `checks/duolun_base`（本工程 282）、`checks/yuntai_motor`（220）并重编 Debug/Release；实测值回写 §7 / 交接 §2.4（注明“实测”）。
- **⑥ 既有云台项**（KP10/KI6/DZ2/RATE_KP1.06/CONFIRM500）：方向符号、2° 死区保持、手推归位/按住触发/90° 保护、转底盘保持、松杆响应；KP/KI 00:18 调大后若过冲/抖可回 8/5 或降 KI（问用户）；RATE_KP 别再降、CONFIRM 500 改回 20 快约 0.48 s。

### 8.3 后续（非本轮）

- 12-20 01:xx 台架结果回来后定：档 0/1/2 手感、2° 死区停稳残差/时间、是否需要过渡（如档 0 云台松手/回中语义）、`HOMING_*`、FULL 是否改 60°、限云台速率、R-H2 兜底、`g_gimbal_integral_dps`/latch；
- 上负载/整机前补：小 yaw/俯仰轴、IMU 融合/零漂、真接收机 DR16、IMU 0x91 配置验证；
- FDCAN1 8 电机 1 Mbps 带宽风险；
- 左摇杆 X 共用（档 0 现在 X 只转底盘；档 1/2 转云台）；底盘高转速（240°/s）等按用户后续指令。
