#pragma once

// ======================== 板型 (三选一) ========================
// 默认 CHASSIS_BOARD; 构建系统可用 -DONE_BOARD / -DGIMBAL_BOARD 注入覆盖 (CI 矩阵用)

#if !defined(ONE_BOARD) && !defined(CHASSIS_BOARD) && !defined(GIMBAL_BOARD)
#define CHASSIS_BOARD
#endif

#if !defined(ONE_BOARD) && !defined(CHASSIS_BOARD) && !defined(GIMBAL_BOARD)
#error "No board type defined! Define exactly one: ONE_BOARD, CHASSIS_BOARD, or GIMBAL_BOARD."
#endif

#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD))  || \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error "Board type conflict! Define exactly one."
#endif

// ======================== IMU 硬件映射 ========================

// SPI 总线 (main.h / spi.h 中的 extern 声明)
#define IMU_SPI_HANDLE      hspi1

// 加速度计 CS: PA4
#define IMU_ACC_CS_PORT     CS1_ACCEL_GPIO_Port
#define IMU_ACC_CS_PIN      CS1_ACCEL_Pin

// 陀螺仪 CS: PB0
#define IMU_GYRO_CS_PORT    CS1_GYRO_GPIO_Port
#define IMU_GYRO_CS_PIN     CS1_GYRO_Pin

// 加热器 PWM: TIM10 CH1, PF6
#define IMU_HEAT_TIM        htim10
#define IMU_HEAT_CHANNEL    TIM_CHANNEL_1

// 加热器 PID: 输入 IMU 温度 (°C) → 输出 TIM10 比较值 (周期 5000, 2000 = 40% 占空比)
// 增益单位约定见下方"底盘驱动电机 PID"
#include <cstdint>
inline constexpr float IMU_HEAT_KP             = 1000.0f;
inline constexpr float IMU_HEAT_KI             = 20.0f;
inline constexpr float IMU_HEAT_KD             = 0.0f;
inline constexpr float IMU_HEAT_MAX_OUT        = 2000.0f;   // 比较值
inline constexpr float IMU_HEAT_INTEGRAL_LIMIT = 300.0f;    // 比较值
inline constexpr float IMU_HEAT_TARGET_TEMP    = 40.0f;     // °C

// IMU 预校准值 (PRE_CALIBRATED 模式直接使用, ONLINE 模式超时回退)
inline constexpr float IMU_PRE_GYRO_OFFSET[3]  = {0.003501f, -0.000147f, -0.001736f};  // rad/s, 零偏
inline constexpr float IMU_PRE_G_NORM           = 9.7438f;  // m/s², 静止时加速度模长

// ======================== 遥控器 ========================

#define RC_UART_HANDLE      huart3

// ======================== 裁判系统 ========================

#define REFEREE_UART_HANDLE      huart6  // 常规链路 (底盘板, 115200)
// 图传链路 (单板 / 云台板, 921600, huart1). 默认关: 解出的数据目前没有使用方
// #define VIDEO_LINK_ENABLED
#define VIDEO_LINK_UART_HANDLE   huart1

// ======================== 视觉通信 ========================

// 传输方式 (二选一, 默认 UART)
// #define VISION_USE_UART
#define VISION_USE_VCP

#ifdef VISION_USE_UART
#define VISION_UART_HANDLE  huart1
#endif

// ======================== 云台 ========================
// 双板: 云台板 C 板装在小 Yaw 上 (IMU + 遥控接收机), 跑小 Yaw + 两级 Pitch + 发射;
//       底盘板跑底盘 + 大 Yaw, 大 Yaw 用编码器跟随小 Yaw 相对角

// 二级 Pitch 目标限位 (deg, IMU pitch), 初值取自 Steer-Omni 云台工程 Pitch_limit() 的 ±45°
// TODO: 新云台实测机械限位后修改
inline constexpr float    PITCH_MAX_ANGLE            = 35.0f;
inline constexpr float    PITCH_MIN_ANGLE            = -35.0f;

// ======================== 底盘 ========================

// 正方形布置: 边长 362.13 mm, 对角线 512.13 mm
inline constexpr float WHEEL_BASE              = 362.13f; // mm, 前后轮距
inline constexpr float TRACK_WIDTH             = 362.13f; // mm, 左右轮距
inline constexpr float RADIUS_WHEEL            = 60.0f;   // mm
inline constexpr float REDUCTION_RATIO_WHEEL   = 19.0f;   // 电机转子转数 : 轮转数

// 遥控器满杆对应的机体速度 (架空调试用, 偏保守)
inline constexpr float CHASSIS_RC_MAX_V        = 1.5f;    // m/s
inline constexpr int16_t CHASSIS_RC_DEADBAND   = 10;      // 摇杆死区 (通道值)

// 单轮线速度上限, 超过时四轮等比缩小 (M3508 19:1 + 60 mm 轮空载约 3 m/s)
inline constexpr float CHASSIS_MAX_WHEEL_SPEED = 2.5f;    // m/s

// 轮速低于此值时保持舵向不动 (静止锁舵, 防舵向抖动)
inline constexpr float STEER_HOLD_SPEED        = 0.02f;   // m/s
// 舵向误差小于此值时 cos³ 补偿取 1 (约 0.05 rad)
inline constexpr float STEER_ALIGN_DEADBAND    = 3.0f;    // deg

// 舵向编码器增大方向: +1 = 俯视逆时针, -1 = 俯视顺时针
// 2026-12-09 实测: 前进反向且左右正确 → 舵向与驱动同时反向, 取 -1
inline constexpr float STEER_ANGLE_DIR         = -1.0f;

// 舵向零位: 轮子朝正前方、驱动正转推车前进时的 GM6020 编码器值 (0~8191)
// 2026-12-09 实测标定 (调试器读 ecd); 驱动正转方向待验证, 若某轮反向用 DRIVE_xx_DIR 修正
inline constexpr uint16_t STEER_LF_OFFSET_ECD  = 1663;
inline constexpr uint16_t STEER_RF_OFFSET_ECD  = 7870;
inline constexpr uint16_t STEER_LB_OFFSET_ECD  = 7839;
inline constexpr uint16_t STEER_RB_OFFSET_ECD  = 297;

// 驱动电机方向: 舵向在零位时, 正转使轮子向前滚为 +1, 否则 -1
// 2026-12-09 实测: 四轮均反向
inline constexpr float DRIVE_LF_DIR            = -1.0f;
inline constexpr float DRIVE_RF_DIR            = -1.0f;
inline constexpr float DRIVE_LB_DIR            = -1.0f;
inline constexpr float DRIVE_RB_DIR            = -1.0f;

// ======================== 发射 ========================

inline constexpr float ONE_BULLET_DELTA_ANGLE  = 36.0f;   // deg, 拨盘每发转角
inline constexpr float REDUCTION_RATIO_LOADER  = 1.0f;    // 电机反馈转角 : 拨盘转角 (DM4310 反馈即输出轴)
inline constexpr float FRICTION_DEFAULT_SPEED  = 5000.0f; // deg/s, 摩擦轮 M3508 转子目标转速
inline constexpr float LOADER_BURST_SPEED      = 720.0f;  // deg/s, 拨盘连发 / 退弹转速 (36°/发 → 20 发/s)

// ======================== 电机 CAN 句柄 ========================

#define CHASSIS_CAN_HANDLE  hcan1
#define STEER_CAN_HANDLE    hcan2
#define YAW_CAN_HANDLE      hcan2   // 大 Yaw DM4310 (底盘板)
#define SMALL_YAW_CAN_HANDLE hcan2  // 小 Yaw DM4310 (云台板)
#define PITCH_CAN_HANDLE    hcan2   // 一级 / 二级 Pitch DM4310 (云台板)
#define FRICTION_CAN_HANDLE hcan2
#define LOADER_CAN_HANDLE   hcan2

// ======================== 底盘驱动电机 PID ========================

// PID 增益单位约定 (PidController 的积分乘 dt、微分除 dt):
//   KP = 输出/输入, KI = 输出/(输入·s), KD = 输出·s/输入; 各环只写输入、输出单位
//   MAX_OUT 与 INTEGRAL_LIMIT 的单位同输出

// M3508 速度环: 输入转子转速 (deg/s) → 输出电流 (A)
inline constexpr float CHASSIS_SPEED_KP          = 0.001f;
inline constexpr float CHASSIS_SPEED_KI          = 0.002f;
inline constexpr float CHASSIS_SPEED_KD          = 0.0f;
// TODO: 未做功率控制, 放开电流后上场前须按裁判 power_limit / buffer_energy 限功率
inline constexpr float CHASSIS_SPEED_MAX_OUT     = 10.0f;   // A, M3508 额定约 10 A (C620 最大 20 A)
inline constexpr float CHASSIS_SPEED_INTEGRAL_LIMIT = 3.0f; // A

// 驱动电机 M3508 CAN ID (#1-#4, 命令帧 0x200)
inline constexpr uint8_t DRIVE_LF_MOTOR_ID = 1;
inline constexpr uint8_t DRIVE_RF_MOTOR_ID = 2;
inline constexpr uint8_t DRIVE_LB_MOTOR_ID = 3;
inline constexpr uint8_t DRIVE_RB_MOTOR_ID = 4;

// ======================== 底盘舵向电机 PID ========================

// GM6020 角度环 (外环): 输入舵向角 (deg) → 输出速度参考 (deg/s)
// 由参考项目换算: kp=5.3*6=31.8, kd=0.06*0.001*6=0.00036, max=2000*6=12000
inline constexpr float STEER_ANGLE_KP             = 31.8f;
inline constexpr float STEER_ANGLE_KI             = 0.0f;
inline constexpr float STEER_ANGLE_KD             = 0.00036f;
inline constexpr float STEER_ANGLE_MAX_OUT        = 12000.0f;  // deg/s

// GM6020 速度环 (内环, 电流模式): 输入转速 (deg/s) → 输出电流 (A)
// 由参考项目换算: kp=60/5461.3/6=0.00183, ki=0.36/0.001/5461.3/6=0.01099, max=16000/5461.3=2.93
inline constexpr float STEER_SPEED_KP             = 0.00183f;
inline constexpr float STEER_SPEED_KI             = 0.011f;
inline constexpr float STEER_SPEED_KD             = 0.0f;
inline constexpr float STEER_SPEED_MAX_OUT        = 2.93f;   // A
inline constexpr float STEER_SPEED_INTEGRAL_LIMIT = 0.366f;  // A, 2000/5461.3

// 舵向电机 GM6020 CAN ID (#1-#4, 电流模式命令帧 0x1FE, 反馈 0x205~0x208)
inline constexpr uint8_t STEER_LF_MOTOR_ID = 1;
inline constexpr uint8_t STEER_RF_MOTOR_ID = 2;
inline constexpr uint8_t STEER_LB_MOTOR_ID = 3;
inline constexpr uint8_t STEER_RB_MOTOR_ID = 4;

// ======================== 云台电机 PID ========================

// 大 Yaw DM4310 (底盘板) — MIT 纯力矩: 主控跑角度→速度串级, 输出力矩 (N·m)
// 反馈用电机自身多圈角度 / 速度 (不用 IMU); 目标 = 当前角 + 小 Yaw 相对角 (把小 Yaw 拉回中位)
// 初值与小 Yaw 相同 (同一来源换算, 见下方 SMALL_YAW_*)
// TODO: 原工程反馈是 IMU, 换编码器跟随小 Yaw 后需重新整定
// 角度环: 输入电机多圈角 (deg) → 输出速度参考 (deg/s); 速度环: 输入 deg/s → 输出力矩 (N·m)
inline constexpr float YAW_ANGLE_KP              = 34.38f;
inline constexpr float YAW_ANGLE_KI              = 0.0f;
inline constexpr float YAW_ANGLE_KD              = 0.00573f;
inline constexpr float YAW_ANGLE_MAX_OUT         = 229.2f;   // deg/s

inline constexpr float YAW_SPEED_KP              = 0.01396f;
inline constexpr float YAW_SPEED_KI              = 0.005236f;
inline constexpr float YAW_SPEED_KD              = 0.0f;
inline constexpr float YAW_SPEED_MAX_OUT         = 4.0f;     // N·m
inline constexpr float YAW_SPEED_INTEGRAL_LIMIT  = 0.5f;     // N·m
// 底盘 wz → 大 Yaw 速度环前馈系数 (1 = 完全抵消底盘转动; 小陀螺 / 跟随时云台被带着转就靠它)
inline constexpr float YAW_CHASSIS_WZ_FF         = 1.0f;

// 大 Yaw 机械零位: 云台正对车头时的电机角 total_angle (deg), 4310 双编码器上电绝对
inline constexpr float YAW_ZERO_DEG              = -156.29f;
// 大 Yaw 编码器增大方向: +1 = 俯视逆时针, -1 = 俯视顺时针
// 2026-12-09 实测: 手动逆时针转 ~90°, total_angle -109.8 → -199.6, 故 -1
inline constexpr float YAW_ENCODER_DIR           = -1.0f;

// 小 Yaw DM4310 (云台板) — MIT 纯力矩, 角度→速度串级, 反馈用 IMU (yaw_total / gyro[2], 俯视逆时针正)
// 初值由 Steer-Omni 云台工程 GIMBAL_TASK.h 的 YAW_4310_* (1 kHz, 角度 deg, 速度 rad/s)
// 换算到本框架 (deg, deg/s, PID 含 dt):
//   角度 kp 0.6 rad/s/deg → ×57.3; kd 0.1/tick → ×0.001×57.3; 限幅 4 rad/s → 229 deg/s
//   速度 kp 0.8 N·m/(rad/s) → ÷57.3; ki 0.0003/tick → ÷0.001÷57.3; 限幅 4 N·m, 积分 0.5 N·m
// 角度环: 输入 IMU yaw (deg) → 输出速度参考 (deg/s); 速度环: 输入 deg/s → 输出力矩 (N·m)
inline constexpr float SMALL_YAW_ANGLE_KP        = 34.38f;
inline constexpr float SMALL_YAW_ANGLE_KI        = 0.0f;
inline constexpr float SMALL_YAW_ANGLE_KD        = 0.00573f;
inline constexpr float SMALL_YAW_ANGLE_MAX_OUT   = 229.2f;   // deg/s

inline constexpr float SMALL_YAW_SPEED_KP        = 0.0095f;
inline constexpr float SMALL_YAW_SPEED_KI        = 0.003f;
inline constexpr float SMALL_YAW_SPEED_KD        = 0.0f;
inline constexpr float SMALL_YAW_SPEED_MAX_OUT   = 4.0f;     // N·m
inline constexpr float SMALL_YAW_SPEED_INTEGRAL_LIMIT = 0.5f; // N·m

// 小 Yaw MIT 力矩方向: 正力矩使小 Yaw 俯视逆时针转为 +1, 否则 -1
inline constexpr float SMALL_YAW_MOTOR_DIR       = 1.0f;
// 小 Yaw 中位: 小 Yaw 正对大 Yaw 前方时的电机角 total_angle (deg), 4310 双编码器上电绝对
inline constexpr float SMALL_YAW_ZERO_DEG        = -168.04f;
// 小 Yaw 编码器增大方向: +1 = 俯视逆时针, -1 = 俯视顺时针
inline constexpr float SMALL_YAW_ENCODER_DIR     = 1.0f;

// 二级 Pitch DM4310 (云台板) — MIT 纯力矩, 角度→速度串级, 反馈用 IMU (euler[1] / gyro[0], 抬头正)
// 初值由 Steer-Omni 云台工程 PITCH_4310P_* 换算 (方法同小 Yaw):
//   角度 kp 0.7 → ×57.3; kd 0.01/tick → ×0.001×57.3; 限幅 5 rad/s → 286.5 deg/s
//   速度 kp 1.1 → ÷57.3; ki 0.001/tick → ÷0.001÷57.3; 限幅 5 N·m, 积分 0.5 N·m
// 角度环: 输入 IMU pitch (deg) → 输出速度参考 (deg/s); 速度环: 输入 deg/s → 输出力矩 (N·m)
inline constexpr float PITCH_ANGLE_KP            = 40.11f;
inline constexpr float PITCH_ANGLE_KI            = 0.0f;
inline constexpr float PITCH_ANGLE_KD            = 0.000573f;
inline constexpr float PITCH_ANGLE_MAX_OUT       = 286.5f;   // deg/s

inline constexpr float PITCH_SPEED_KP            = 0.012f;
inline constexpr float PITCH_SPEED_KI            = 0.0022f;
inline constexpr float PITCH_SPEED_KD            = 0.0f;
inline constexpr float PITCH_SPEED_MAX_OUT       = 5.0f;     // N·m
inline constexpr float PITCH_SPEED_INTEGRAL_LIMIT = 0.5f;    // N·m

// 速度环反馈 (gyro[0]) 一阶低通, 新样本权重 (math::LowPassFilter 的 coef);
// 原工程 alpha=0.03 为旧值权重 → coef = 1 - 0.03
inline constexpr float PITCH_GYRO_LPF_COEF       = 0.97f;
// 重力前馈幅值 (N·m), 前馈 = PITCH_GRAVITY_FF × cos(pitch), 正值 = 抬头方向
// 原工程 0.3 N·m (重心在转轴前, 需抬头力矩); TODO: 新云台实测符号与大小
//   (闭环稳定后看水平时速度环积分输出)
inline constexpr float PITCH_GRAVITY_FF          = 0.3f;
// 二级 Pitch MIT 力矩方向: 正力矩使枪口抬头 (IMU pitch 增大) 为 +1, 否则 -1
inline constexpr float PITCH_MOTOR_DIR           = 1.0f;
// 趴下时二级 Pitch 改用电机编码器 MIT 位置保持 (不看 IMU, 磕碰陀螺仪不会震)
// PITCH_STOW_HOLD_CALIBRATED = false: 保持进入趴下那一刻的编码器位置;
// true: 保持 PITCH_STOW_HOLD_RAD (调试器读 gimbal.pitch_->driver_.dm_fb_.position)
inline constexpr bool  PITCH_STOW_HOLD_CALIBRATED = true;
inline constexpr float PITCH_STOW_HOLD_RAD       = 0.9878f;  // rad, 电机反馈 position (一级趴下, 二级水平)
inline constexpr float PITCH_STOW_HOLD_KP        = 8.0f;     // N·m/rad, MIT Kp
inline constexpr float PITCH_STOW_HOLD_KD        = 0.3f;     // N·m·s/rad, MIT Kd
// 切到保持后目标从当前位置移到 PITCH_STOW_HOLD_RAD 的限速
inline constexpr float PITCH_STOW_HOLD_SPEED     = 2.0f;     // rad/s

// 一级 Pitch DM4310 (云台板) — 位置速度模式, 电机内部闭环, 主控只给绝对位置 + 限速
// 位置为电机反馈 position (rad, 输出轴单圈绝对, 调试器读 DmMeasure().position)
// false: 构造后立即失能且不发位置帧, 防止转到占位值撞机构
inline constexpr bool  PITCH1_CALIBRATED         = true;
inline constexpr float PITCH1_STOW_RAD           = -2.0159f; // 趴下 (过隧道)
inline constexpr float PITCH1_RAISED_RAD         = -0.4705f; // 抬起 (上电起一直保持)
// 梯形加减速匀速段速度 (rad/s), 原工程 Pitch_4340_Spd = 3.0
inline constexpr float PITCH1_SPEED              = 3.0f;

// ======================== 底盘跟随 (右拨杆上位) ========================
// PID: 输入云台相对车头夹角 (deg, 逆时针正) → 输出底盘 wz (rad/s, 逆时针正)
// 夹角 = 大 Yaw 相对车头 (大 Yaw 编码器) + 小 Yaw 相对大 Yaw (小 Yaw 编码器, 双板通信传来)
inline constexpr float CHASSIS_FOLLOW_KP         = 0.06f;    // rad/s / deg  TODO: 实测整定
inline constexpr float CHASSIS_FOLLOW_KI         = 0.0f;
inline constexpr float CHASSIS_FOLLOW_KD         = 0.0f;
inline constexpr float CHASSIS_FOLLOW_MAX_WZ     = 3.0f;     // rad/s
inline constexpr float CHASSIS_FOLLOW_DEADBAND   = 1.0f;     // deg

// ======================== 小陀螺 (左拨杆上位) ========================
inline constexpr float CHASSIS_SPIN_WZ           = 4.0f;     // rad/s, 逆时针
// wz 斜坡 (所有模式): 0 → 3 rad/s 约 0.4 s
inline constexpr float CHASSIS_WZ_ACCEL          = 8.0f;     // rad/s²

// ======================== 操作手输入 (robot_task) ========================

// 左摇杆满杆时云台目标的转动速度 (deg/s)
// yaw 须低于 SMALL_YAW_ANGLE_MAX_OUT, 否则目标跑在电机前面, 松杆后继续追
inline constexpr float YAW_SENSITIVITY           = 200.0f;   // deg/s
static_assert(YAW_SENSITIVITY < SMALL_YAW_ANGLE_MAX_OUT, "yaw 摇杆速度超过角度环限幅, 电机追不上");
// 取自 Steer-Omni 云台工程: ch[3] × 0.0002 deg/tick @ 1 kHz, 满杆 660 → 132 deg/s
inline constexpr float PITCH_SENSITIVITY         = 132.0f;   // deg/s
static_assert(PITCH_SENSITIVITY < PITCH_ANGLE_MAX_OUT, "pitch 摇杆速度超过角度环限幅, 电机追不上");

// 拨轮超过此值触发连发 (下压) / 退弹 (上抬), 单位为通道值 (满量程 ±660), 取一半
inline constexpr int16_t DIAL_THRESHOLD          = 330;

// 发给视觉做弹道解算的弹速 (m/s). 裁判数据有效且已有实测弹速时用实测值;
// 从未拿到过实测值 (台架没接裁判系统, 或上线后还没发过弹) 时用这个值, 来源未记录
inline constexpr float VISION_BULLET_SPEED       = 15.0f;    // m/s

// ======================== 发射电机 PID ========================

// 摩擦轮 M3508 速度环: 输入转子转速 (deg/s) → 输出电流 (A)
inline constexpr float FRICTION_SPEED_KP         = 0.0122f;
inline constexpr float FRICTION_SPEED_KI         = 0.00122f;
inline constexpr float FRICTION_SPEED_KD         = 0.0f;
inline constexpr float FRICTION_SPEED_MAX_OUT    = 14.65f;  // A
inline constexpr float FRICTION_SPEED_INTEGRAL_LIMIT = 3.66f; // A

// 拨弹盘 DM4310 — 速度模式: 电机内部跑速度环, 主控只做角度外环
// 角度环: 输入拨盘转角 (deg) → 输出速度设定值 (deg/s, 直接下发给电机速度模式)
inline constexpr float LOADER_ANGLE_KP           = 8.0f;
inline constexpr float LOADER_ANGLE_KI           = 0.0f;
inline constexpr float LOADER_ANGLE_KD           = 0.0f;
inline constexpr float LOADER_ANGLE_MAX_OUT      = 500.0f;  // deg/s, 单发/三连逼近速度上限

// 摩擦轮 motor_id (CAN2, 避开底盘 ID 1-4)
inline constexpr uint8_t FRICTION_L_MOTOR_ID     = 5;
inline constexpr uint8_t FRICTION_R_MOTOR_ID     = 6;

// 拨弹盘 DM4310 CAN 配置 (达妙上位机设定值, CAN2 总线, 速度模式)
//   帧 ID 由 DmDriver 按模式推出 (DmFrameId): 速度模式控制帧与使能帧 = 0x200 + CAN_ID = 0x207
//   已避开 CAN2 上 DJI 占用: 命令 0x200/0x1FF, 反馈 0x201~0x206
inline constexpr uint32_t LOADER_DM_CAN_ID       = 0x07;  // 电机 CAN_ID (SlaveID)
inline constexpr uint32_t LOADER_DM_MST_ID       = 0x17;  // 反馈 Master ID

// ======================== 大 Yaw DM4310 (CAN2, MIT 模式) ========================
//   达妙上位机需设置: 控制模式 MIT, CAN_ID = 0x0A, MST_ID = 0x1A,
//   PMAX = 3.14159, VMAX = 30, TMAX = 10 (改动时与下方常量同步)
//   MIT 模式控制帧与使能帧都发到 CAN_ID (DmFrameId)
//   避开 CAN2 上 DJI 占用: 命令 0x1FE/0x1FF/0x200/0x2FE/0x2FF, 反馈 0x205~0x208
inline constexpr uint32_t YAW_DM_CAN_ID        = 0x0A;
inline constexpr uint32_t YAW_DM_MST_ID        = 0x1A;
inline constexpr float    YAW_DM_P_MAX         = 3.14159f;  // rad
inline constexpr float    YAW_DM_V_MAX         = 30.0f;     // rad/s
inline constexpr float    YAW_DM_T_MAX         = 10.0f;     // N·m

// ======================== 小 Yaw / 两级 Pitch DM4310 (云台板 CAN2) ========================
// ID 为本框架分配, 达妙上位机需按下表设置 (改动时与下方常量同步):
//   小 Yaw:    MIT 模式,      CAN_ID 0x01, MST_ID 0x11, PMAX 3.14159, VMAX 30, TMAX 10
//   二级 Pitch: MIT 模式,      CAN_ID 0x02, MST_ID 0x12, PMAX 3.14159, VMAX 30, TMAX 10
//   一级 Pitch: 位置速度模式, CAN_ID 0x03, MST_ID 0x13, PMAX 3.14159, VMAX 30, TMAX 10,
//              阻尼因子设为非 0 正数 (DM-J4310-2EC 手册 P6)
// 发送帧 ID 由 DmDriver 按模式推出 (DmFrameId): 小 Yaw 0x01, 二级 Pitch 0x02, 一级 Pitch 0x103; 反馈帧 = MST_ID
// 云台板 CAN2 已占用: 摩擦轮 0x1FF / 0x205 / 0x206, 拨盘 0x207 / 0x17
// 单板 (ONE_BOARD) 时还有舵向 0x1FE / 0x205~0x208 与大 Yaw 0x0A / 0x1A, 均不冲突
inline constexpr uint32_t SMALL_YAW_DM_CAN_ID  = 0x01;
inline constexpr uint32_t SMALL_YAW_DM_MST_ID  = 0x11;
inline constexpr float    SMALL_YAW_DM_P_MAX   = 3.14159f;  // rad
inline constexpr float    SMALL_YAW_DM_V_MAX   = 30.0f;     // rad/s
inline constexpr float    SMALL_YAW_DM_T_MAX   = 10.0f;     // N·m

inline constexpr uint32_t PITCH_DM_CAN_ID      = 0x02;      // 二级 Pitch
inline constexpr uint32_t PITCH_DM_MST_ID      = 0x12;
inline constexpr float    PITCH_DM_P_MAX       = 3.14159f;  // rad
inline constexpr float    PITCH_DM_V_MAX       = 30.0f;     // rad/s
inline constexpr float    PITCH_DM_T_MAX       = 10.0f;     // N·m

inline constexpr uint32_t PITCH1_DM_CAN_ID     = 0x03;      // 一级 Pitch
inline constexpr uint32_t PITCH1_DM_MST_ID     = 0x13;
inline constexpr float    PITCH1_DM_P_MAX      = 3.14159f;  // rad, 仅用于解码反馈
inline constexpr float    PITCH1_DM_V_MAX      = 30.0f;     // rad/s
inline constexpr float    PITCH1_DM_T_MAX      = 10.0f;     // N·m

// ======================== 双板通信 ========================

#define COMM_CAN_HANDLE  hcan1
// 物理 ID 段: 云台→底盘 0x100~, 底盘→云台 0x110~
inline constexpr uint16_t COMM_GIMBAL2CHASSIS_BASE_ID = 0x100;
inline constexpr uint16_t COMM_CHASSIS2GIMBAL_BASE_ID = 0x110;

// 板级自动切换 Tx/Rx ID, 改 define 即全切
#if defined(GIMBAL_BOARD)
inline constexpr uint16_t COMM_BASE_TX_ID = COMM_GIMBAL2CHASSIS_BASE_ID;
inline constexpr uint16_t COMM_BASE_RX_ID = COMM_CHASSIS2GIMBAL_BASE_ID;
#elif defined(CHASSIS_BOARD)
inline constexpr uint16_t COMM_BASE_TX_ID = COMM_CHASSIS2GIMBAL_BASE_ID;
inline constexpr uint16_t COMM_BASE_RX_ID = COMM_GIMBAL2CHASSIS_BASE_ID;
#else // ONE_BOARD — 不使用, 保留定义供编译通过
inline constexpr uint16_t COMM_BASE_TX_ID = COMM_GIMBAL2CHASSIS_BASE_ID;
inline constexpr uint16_t COMM_BASE_RX_ID = COMM_CHASSIS2GIMBAL_BASE_ID;
#endif

// ======================== 掉线检测 ========================
// 各数据源 DaemonInstance 的超时, 单位是 daemon_task 周期 (10 ms).
// 最后一次收到数据后, daemon 跑满 (超时值 + 1) 拍才判离线; 从未上线转上线、离线后恢复,
// 都要在数据到达后再等 daemon 跑一拍 (见 DaemonInstance::Tick)
inline constexpr uint16_t REMOTE_TIMEOUT_TICKS     = 10;  // 遥控 DBUS; 离线后整车卸力
// 双板通信 (100 Hz); 底盘板靠它判断控制输入丢失并卸力, 与遥控同量级
inline constexpr uint16_t COMM_TIMEOUT_TICKS       = 10;
inline constexpr uint16_t REFEREE_TIMEOUT_TICKS    = 30;  // 裁判常规链路; 0x0201 / 0x0202 是 10 Hz
inline constexpr uint16_t VIDEO_LINK_TIMEOUT_TICKS = 30;  // 图传链路, 来源未记录
inline constexpr uint16_t VISION_TIMEOUT_TICKS     = 50;  // 视觉上位机; 离线后不再接管云台, 来源未记录

// ======================== VOFA 调试绘图 ========================
// #define VOFA_ENABLED
// #define VOFA_UART_HANDLE    huart1

// huart1 冲突检查: 日志走 SEGGER RTT 不占串口; 图传、串口视觉、VOFA 若共用 huart1 只能开一个
#if (defined(ONE_BOARD) || defined(GIMBAL_BOARD)) && \
    ((defined(VIDEO_LINK_ENABLED) && defined(VISION_USE_UART)) || \
     (defined(VIDEO_LINK_ENABLED) && defined(VOFA_ENABLED))    || \
     (defined(VISION_USE_UART)    && defined(VOFA_ENABLED)))
#error "huart1 conflict: VIDEO_LINK_ENABLED, VISION_USE_UART, and VOFA_ENABLED cannot be enabled together."
#endif

// ======================== IMU 安装方向 ========================
// ins_task 在姿态解算前把 BMI088 的 gyro / acc 转到云台系 (x 右, y 前, z 上, 右手系):
//   云台第 i 轴 = IMU_AXIS_SIGN[i] × BMI088 第 IMU_AXIS_MAP[i] 轴 (0=x, 1=y, 2=z)
// 选 x 为 Pitch 转轴, 是因为 QuaternionEkf::ExtractEuler 的 euler[1] 是绕 x 的转角,
// 奇异点 (euler[2] = ±90°) 落在不动的横滚轴上
// 转换后: Yaw   = yaw_total / euler[0], 角速度 gyro[2] (俯视逆时针正)
//         Pitch = euler[1], 角速度 gyro[0] (抬头正)
// 标定方法: 手动绕小 Yaw 轴俯视逆时针转 → 读数变正的轴及符号填 z (MAP[2] / SIGN[2]);
//           手动让枪口抬头 → 读数变正的轴及符号填 x (MAP[0] / SIGN[0]);
//           y 取剩下那根轴, 符号由下方右手系 static_assert 定 (编译不过就把 SIGN[1] 取反)
inline constexpr uint8_t IMU_AXIS_MAP[3]  = {0, 1, 2};
inline constexpr float   IMU_AXIS_SIGN[3] = {1.0f, -1.0f, -1.0f};

static_assert(IMU_AXIS_MAP[0] < 3 && IMU_AXIS_MAP[1] < 3 && IMU_AXIS_MAP[2] < 3 &&
              IMU_AXIS_MAP[0] != IMU_AXIS_MAP[1] && IMU_AXIS_MAP[0] != IMU_AXIS_MAP[2] &&
              IMU_AXIS_MAP[1] != IMU_AXIS_MAP[2],
              "IMU_AXIS_MAP 必须是 0/1/2 的一个排列");
// 映射必须是旋转 (行列式 +1): 偶排列 ×(符号积 +1) 或奇排列 ×(符号积 -1); 镜像会让姿态解算发散
static_assert(((IMU_AXIS_MAP[1] - IMU_AXIS_MAP[0] + 3) % 3 == 1 ? 1.0f : -1.0f) *
                  IMU_AXIS_SIGN[0] * IMU_AXIS_SIGN[1] * IMU_AXIS_SIGN[2] > 0.0f,
              "IMU 轴映射是镜像 (左手系), 检查 IMU_AXIS_SIGN");

// ======================== 看门狗 ========================
// IWDG 由 daemon_task 启动, 每 10 ms 喂一次; 超过这个时间没喂就整片复位.
// 单位 ms, 是任何一片芯片上都能保证的最短超时: sal::Iwdg 按 LSI 上限 47 kHz 算重载值,
// 实际超时 = 100 ms (LSI 47 kHz) / 147 ms (标称 32 kHz) / 276 ms (下限 17 kHz).
// 取值依据: daemon_task 周期 10 ms; 喂狗会被推迟的来源有
//   - 优先级更高的 ins_task (1 kHz)、vision_task、robot_task 的执行时间, 运行期没有忙等, 执行时间未实测
//     (上板可读各 TaskManager 的 dbg_info.ex_time_mx);
//   - 同优先级的 motor_task、comm_task 按 1 ms 时间片轮转.
// 日志走 SEGGER RTT 写内存环形缓冲, 不阻塞. 取 10 个 daemon 周期留足余量, 上板实测后可再收紧.
inline constexpr uint32_t IWDG_MIN_TIMEOUT_MS = 100;
