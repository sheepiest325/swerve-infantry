# motor_task

电机控制执行任务, 1 kHz FreeRTOS 任务。

## 总览

`motor_task` 是所有电机的统一控制入口, 按板型条件编译包含不同子系统:

| 板型 | 子系统 |
|---|---|
| `CHASSIS_BOARD` | ChassisMotors + BigYawMotors |
| `GIMBAL_BOARD` | GimbalMotors (小 Yaw + 两级 Pitch) + ShootMotors |
| `ONE_BOARD` | ChassisMotors + BigYawMotors + GimbalMotors (无云台时架空调试用; 发射与舵向 GM6020 在 CAN2 上 ID 冲突, 不运行) |

## 工作流程

### 初始化

1. **Pre-scheduler 阶段** (在 `MotorTaskStart()` 中, `TaskManager` 构造前): 调用各子系统 `Init()`, 创建电机实例并订阅 Topic
2. **Task init_func**: 预热 DWT 计时器

### 循环 (1 kHz)

1. `DwtGetDeltaT()` 获取精确 dt
2. 调用各子系统 `Tick(dt)` (全部 1 kHz); `BigYawMotors` 先于 `ChassisMotors`, 底盘本拍用它的夹角与闭环状态
3. 统一 `FlushAll()` 发送所有驱动类型的控制帧

所有套 `Motor` 的电机都由 `Motor` 负责上线保持 (连续在线满 20 拍才出力) 和开始出力那一拍清 PID 状态, 子系统只决定 `Enable` / `Disable` 和目标值。

## 代码结构

| 文件 | 说明 |
|---|---|
| `motor_task.hpp` | `MotorTaskStart()` 声明 |
| `motor_task.cpp` | TaskManager + 板级条件编译调度 |
| `chassis_motors.hpp/cpp` | 底盘 4×M3508 驱动 + 4×GM6020 舵向, 舵轮解算 |
| `big_yaw_motors.hpp/cpp` | 大 Yaw DM4310 (MIT 力矩), 编码器跟随小 Yaw |
| `gimbal_motors.hpp/cpp` | 小 Yaw + 二级 Pitch DM4310 (MIT 力矩, IMU 串级) + 一级 Pitch DM4310 (位置速度模式) |
| `shoot_motors.hpp/cpp` | 发射 2×M3508 摩擦轮 + 1×DM4310 拨弹盘 |

## 子系统

### ChassisMotors (底盘板)

- 4×M3508 驱动 (CAN1, 速度环) + 4×GM6020 舵向 (CAN2, 电流模式, 角度+速度串级)
- 读 `chassis_cmd_topic` (底盘板由 comm_task 发布, 双板通信断开时为 ZERO_FORCE), 不读遥控器
- 模式: ZERO_FORCE 失能; NO_FOLLOW 车头系平移, wz = 0; FOLLOW_GIMBAL_YAW 云台系平移, wz 由夹角闭环;
  ROTATE (小陀螺) 云台系平移, wz = CHASSIS_SPIN_WZ. 跟随 / 小陀螺要求大 Yaw 闭环, 否则退化为 NO_FOLLOW
- 云台相对车头夹角 = 大 Yaw 相对车头 (`BigYawMotors::RelDeg`) + 小 Yaw 相对大 Yaw (`cmd.small_yaw_rel`)
- wz 全模式按 CHASSIS_WZ_ACCEL 斜坡; chassis_feed.wz 为等比限幅后的实际指令 (调试观测)
- 舵轮解算见 `Core/module/algorithm/swerve_kinematics.hpp`: 逆解 → 四轮等比限幅 → 劣弧/反转 + cos³ 补偿; 轮速过低时锁舵
- 首次上电前需在 `robot_def.hpp` 标定 `STEER_xx_OFFSET_ECD`、`STEER_ANGLE_DIR`、`DRIVE_xx_DIR`

### BigYawMotors (底盘板)

- DM4310 (CAN2, MIT 纯力矩): 角度→速度串级, 反馈用电机多圈角度/速度, 输出 N·m
  - 达妙上位机 PMAX/VMAX/TMAX 须与 `robot_def.hpp` 的 `YAW_DM_P/V/T_MAX` 一致
- 每收到一帧新命令, 目标 = 当前编码器角 + `YAW_ENCODER_DIR × small_yaw_rel`, 把小 Yaw 拉回中位
- 速度环前馈 `YAW_CHASSIS_WZ_FF × YAW_ENCODER_DIR × (−wz)`: 底盘转动时大 Yaw 反向转, 小陀螺 / 跟随时云台不被带走
- 卸力: 命令 ZERO_FORCE、`small_yaw_online` 为 false (含通信断开)、未满上线保持期.
  卸力时保持 DM 使能并下发零力矩

### GimbalMotors (云台板)

- 小 Yaw DM4310 (CAN2 0x01/0x11, MIT 纯力矩): 角度环反馈 IMU `yaw_total`, 速度环反馈 `gyro[2]`;
  输出乘 `SMALL_YAW_MOTOR_DIR`
- 二级 Pitch DM4310 (CAN2 0x02/0x12, MIT 纯力矩): 角度环反馈 `euler[1]`, 速度环反馈低通 `gyro[0]`,
  前馈 `PITCH_GRAVITY_FF × cos(pitch)`; 输出乘 `PITCH_MOTOR_DIR`
- 一级 Pitch DM4310 (CAN2 0x103/0x13, 位置速度模式): 按 `cmd.pitch1` 给 `PITCH1_*_RAD` 绝对位置,
  限速 `PITCH1_SPEED`; 位置由 robot_task 决定, 本层不另做判断. `Pitch1Pos::OFF` 时发一次失能且不发位置帧, 离开时重新使能. `PITCH1_CALIBRATED` 为 false 时构造后立即失能, 不发位置帧
- IMU 轴向由 ins_task 按 `IMU_AXIS_MAP / IMU_AXIS_SIGN` 转到云台系后再解算
- 发布 `GimbalFeedData`: IMU yaw / pitch, 小 Yaw 编码器相对角 `small_yaw_rel`, `yaw_online` (小 Yaw 闭环中)
- 小 Yaw / 二级 Pitch 掉线时该轴零力矩, 重新在线满保持期后清积分接管

### ShootMotors

- 2×M3508 摩擦轮 + 1×DM4310 拨弹盘 (CAN2, 速度模式)
- 通过 `TopicReader<ShootCmdData>` 接收发射命令
- 支持模式: STOP / REVERSE / SINGLE / TRIPLE / BURST
- 根据模式自动切换 `loop_mode` (SPEED / ANGLE_SPEED)

## PID 调参 (Ozone / STLink)

### 内存布局

电机实例为 `static` 全局变量, debugger 可直接访问:

```
chassis (ChassisMotors)                gimbal (GimbalMotors)              shoot (ShootMotors)
├─ modules_[0..3] (LF, RF, LB, RB)    ├─ small_yaw_ (Motor*, DM4310 MIT) ├─ friction_l_ (Motor*)
│    ├─ drive (Motor*, M3508)         ├─ pitch_     (Motor*, DM4310 MIT) ├─ friction_r_ (Motor*)
│    ├─ steer (Motor*, GM6020)        └─ pitch1_    (DmDriver*, 位置速度) └─ loader_     (Motor*)
│    └─ heading_deg / target_speed / drive_scale  ← 解算观测
├─ vx_ / vy_ / wz_                     ← 机体速度指令
└─ gimbal_rel_deg_                     ← 云台相对车头夹角

big_yaw (BigYawMotors)
├─ yaw_ (Motor*, DM4310 MIT)
└─ ref_deg_ / rel_deg_                 ← 目标 / 相对车头夹角

Motor<DjiDriver, CascadePid>
├─ driver_      (DjiDriver)
│    └─ measure_  (MotorMeasure)   ← 反馈数据
├─ controller_  (CascadePid)
│    ├─ speed_pid_ (PidController) ← 速度环参数
│    └─ angle_pid_ (PidController) ← 角度环参数
├─ ref_                            ← 当前设定值
├─ enabled_                        ← 子系统要求出力
├─ active_                         ← 实际在出力 (使能且在线满保持期)
└─ online_ticks_                   ← 连续在线拍数
```

### Watch 变量 (以左前驱动为例, GDB 中 std::array 元素路径为 `modules_._M_elems[0]`)

| 变量路径 | 含义 |
|---|---|
| `chassis.modules_[0].drive->ref_` | 速度设定值 |
| `chassis.modules_[0].drive->driver_.measure_.speed_aps` | 编码器反馈速度 (deg/s) |
| `chassis.modules_[0].drive->controller_.speed_pid_.err_` | 当前误差 |
| `chassis.modules_[0].drive->controller_.speed_pid_.pout_` | P 项输出 |
| `chassis.modules_[0].drive->controller_.speed_pid_.iout_` | I 项输出 |
| `chassis.modules_[0].drive->controller_.speed_pid_.dout_` | D 项输出 |
| `chassis.modules_[0].drive->controller_.speed_pid_.output_` | PID 总输出 |

### 在线改参

PID 参数均为普通成员变量 (非 const), debugger 写入即时生效:

| 变量路径 | 说明 |
|---|---|
| `...speed_pid_.kp_` | 比例增益 |
| `...speed_pid_.ki_` | 积分增益 |
| `...speed_pid_.kd_` | 微分增益 |
| `...speed_pid_.max_out_` | 输出上限 |
| `...speed_pid_.integral_limit_` | 积分限幅 |

云台串级 PID 同理, 将 `chassis.modules_[0].drive` 替换为 `gimbal.small_yaw_`、`gimbal.pitch_` 或 `big_yaw.yaw_`, 分别调 `angle_pid_` (外环) 和 `speed_pid_` (内环)。

### 固化参数

调参满意后将数值抄回 `robot_def.hpp` 对应的 `inline constexpr` 常量 (如 `CHASSIS_SPEED_KP`), 重新编译即固化。

## 数据流

```
云台板:
gimbal_cmd_topic  ──→ GimbalMotors::Tick() ──→ DmDriver CAN 缓冲 ──→ gimbal_feed_topic ──→ robot_task
ins_topic ─────────→ GimbalMotors (反馈覆盖)
shoot_cmd_topic   ──→ ShootMotors::Tick()  ──→ DjiDriver / DmDriver CAN 缓冲
robot_task ──→ chassis_cmd_topic ──→ comm_task ──CAN1──┐
                                                       │
底盘板:                                                 ▼
comm_task ──→ chassis_cmd_topic ──→ BigYawMotors::Tick() ──→ DmDriver CAN 缓冲
                                └─→ ChassisMotors::Tick(大 Yaw 夹角, 闭环) ──→ DjiDriver CAN 缓冲
                                                *Driver::FlushAll() ← 统一发送
```
