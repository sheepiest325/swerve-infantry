# motor_task

电机控制执行任务, 1 kHz FreeRTOS 任务。

## 总览

`motor_task` 是所有电机的统一控制入口, 按板型条件编译包含不同子系统:

| 板型 | 子系统 |
|---|---|
| `ONE_BOARD` | ChassisMotors + GimbalMotors (发射与舵向 GM6020 在 CAN2 上 ID 冲突, 不运行) |
| `GIMBAL_BOARD` | GimbalMotors + ShootMotors |
| `CHASSIS_BOARD` | ChassisMotors |

## 工作流程

### 初始化

1. **Pre-scheduler 阶段** (在 `MotorTaskStart()` 中, `TaskManager` 构造前): 调用各子系统 `Init()`, 创建电机实例并订阅 Topic
2. **Task init_func**: 预热 DWT 计时器

### 循环 (1 kHz)

1. `DwtGetDeltaT()` 获取精确 dt
2. 调用各子系统 `Tick(dt)` (全部 1 kHz)
3. 统一 `FlushAll()` 发送所有驱动类型的控制帧

## 代码结构

| 文件 | 说明 |
|---|---|
| `motor_task.hpp` | `MotorTaskStart()` 声明 |
| `motor_task.cpp` | TaskManager + 板级条件编译调度 |
| `chassis_motors.hpp/cpp` | 底盘 4×M3508 驱动 + 4×GM6020 舵向, 舵轮解算 |
| `gimbal_motors.hpp/cpp` | 云台 大 Yaw DM4310 (MIT 力矩) + Pitch GM6020, 串级 PID |
| `shoot_motors.hpp/cpp` | 发射 2×M3508 摩擦轮 + 1×DM4310 拨弹盘 |

## 子系统

### ChassisMotors

- 4×M3508 驱动 (CAN1, 速度环) + 4×GM6020 舵向 (CAN2, 电流模式, 角度+速度串级)
- 目前直接读遥控器 (架空调试): 左摇杆平移, 右摇杆左右旋转, 右拨杆下位失能
- 舵轮解算见 `Core/module/algorithm/swerve_kinematics.hpp`: 逆解 → 四轮等比限幅 → 劣弧/反转 + cos³ 补偿; 轮速过低时锁舵
- 首次上电前需在 `robot_def.hpp` 标定 `STEER_xx_OFFSET_ECD`、`STEER_ANGLE_DIR`、`DRIVE_xx_DIR`

### GimbalMotors

- 大 Yaw DM4310 (CAN2, MIT 纯力矩): 主控跑角度→速度串级, 反馈用电机多圈角度/速度, 输出 N·m
  - 达妙上位机 PMAX/VMAX/TMAX 须与 `robot_def.hpp` 的 `YAW_DM_P/V/T_MAX` 一致
  - 失能时保持 DM 使能并下发零力矩; 上力边沿清积分
- Pitch GM6020 (CAN1), 角度→速度串级, 通过 `TopicReader<InsData>` 用 IMU 覆盖反馈
- 通过 `TopicReader<GimbalCmdData>` 接收云台命令
- 发布 `GimbalFeedData` 到 `gimbal_feed_topic` (`yaw_total` 为大 Yaw 电机多圈角度)
- 右摇杆左右控制大 Yaw; 右拨杆中 = 不跟随 (wz = 0), 上 = 底盘跟随
  (夹角 = 大 Yaw 编码器 − YAW_ZERO_DEG, wz = CHASSIS_FOLLOW_* PID; 平移换到云台系;
  ONE_BOARD 下 robot_task 用 C 板 (装在底盘) 陀螺仪 z 轴扣除底盘实际转角, 云台保持世界朝向)
- 左拨杆上 = 小陀螺 (优先于跟随): wz = CHASSIS_SPIN_WZ, 平移在云台系;
  wz 全模式按 CHASSIS_WZ_ACCEL 斜坡; chassis_feed.wz 为等比限幅后的实际指令 (调试观测)

### ShootMotors

- 2×M3508 摩擦轮 + 1×DM4310 拨弹盘 (CAN2, 速度模式)
- 通过 `TopicReader<ShootCmdData>` 接收发射命令
- 支持模式: STOP / REVERSE / SINGLE / TRIPLE / BURST
- 根据模式自动切换 `loop_mode` (SPEED / ANGLE_SPEED)

## PID 调参 (Ozone / STLink)

### 内存布局

电机实例为 `static` 全局变量, debugger 可直接访问:

```
chassis (ChassisMotors)                gimbal (GimbalMotors)         shoot (ShootMotors)
├─ modules_[0..3] (LF, RF, LB, RB)    ├─ yaw_   (Motor*, GM6020)    ├─ friction_l_ (Motor*)
│    ├─ drive (Motor*, M3508)         └─ pitch_ (Motor*, GM6020)    ├─ friction_r_ (Motor*)
│    ├─ steer (Motor*, GM6020)                                      └─ loader_     (Motor*)
│    └─ heading_deg / target_speed / drive_scale  ← 解算观测
└─ vx_ / vy_ / wz_                     ← 机体速度指令

Motor<DjiDriver, CascadePid>
├─ driver_      (DjiDriver)
│    └─ measure_  (MotorMeasure)   ← 反馈数据
├─ controller_  (CascadePid)
│    ├─ speed_pid_ (PidController) ← 速度环参数
│    └─ angle_pid_ (PidController) ← 角度环参数
├─ ref_                            ← 当前设定值
└─ enabled_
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

云台串级 PID 同理, 将 `chassis.modules_[0].drive` 替换为 `gimbal.yaw_` 或 `gimbal.pitch_`, 分别调 `angle_pid_` (外环) 和 `speed_pid_` (内环)。

### 固化参数

调参满意后将数值抄回 `robot_def.hpp` 对应的 `inline constexpr` 常量 (如 `CHASSIS_SPEED_KP`), 重新编译即固化。

## 数据流

```
chassis_cmd_topic ──→ ChassisMotors::Tick() ──→ DjiDriver CAN 缓冲
gimbal_cmd_topic  ──→ GimbalMotors::Tick() ──→ DjiDriver CAN 缓冲 ──→ gimbal_feed_topic
shoot_cmd_topic   ──→ ShootMotors::Tick()  ──→ DjiDriver CAN 缓冲
ins_topic ─────────→ GimbalMotors (反馈覆盖)
                                                DjiDriver::FlushAll() ← 统一发送
```
