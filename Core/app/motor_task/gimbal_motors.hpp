#pragma once

#include "motor.hpp"
#include "dm_driver.hpp"
#include "cascade_pid.hpp"
#include "topic.hpp"
#include "robot_topics.hpp"
#include "ins_data.hpp"

/// 云台电机执行层 (云台板, motor_task 独占, 外部通过 gimbal_cmd_topic 下发命令)
///
/// 小 Yaw:    DM4310 MIT 纯力矩, 角度→速度串级, 反馈用 IMU (yaw_total / gyro[2])
/// 二级 Pitch: DM4310 MIT 纯力矩, 角度→速度串级 + cos 重力前馈, 反馈用 IMU (euler[1] / 低通 gyro[0])
/// 一级 Pitch: DM4310 位置速度模式, 按 cmd.pitch1 给绝对位置 (电机内部闭环)
///
/// 数据流: gimbal_cmd_topic + ins_topic → Tick() → CAN 缓冲
///         Tick() → gimbal_feed_topic (IMU 姿态 + 小 Yaw 编码器相对角, 供 robot_task 与大 Yaw 跟随)
///
/// 断线行为:
///   小 Yaw / 二级 Pitch 掉线 → 该轴零力矩; 重新在线满保持期后清积分接管 (见 Motor)
///   命令 ZERO_FORCE → 两个 MIT 轴零力矩; 一级 Pitch 照常执行 cmd.pitch1
///   PITCH1_CALIBRATED 为 false → 一级 Pitch 构造后立即失能, 不发位置帧
class GimbalMotors {
public:
    void Init();
    void Tick(float dt);

private:
    using DmM = Motor<DmDriver, CascadePid>;
    DmM*      small_yaw_ = nullptr;
    DmM*      pitch_     = nullptr;  // 二级 Pitch
    DmDriver* pitch1_    = nullptr;  // 一级 Pitch, 位置速度模式不经 Controller
    bool      pitch1_off_ = false;   // 上一拍一级 Pitch 处于失能 (Pitch1Pos::OFF)
    bool      pitch_hold_valid_ = false;  // 二级 Pitch 趴下编码器保持中, 且已锁存保持位置
    float     pitch_hold_rad_ = 0;   // 二级 Pitch 保持的电机 position (rad)

    TopicReader<GimbalCmdData>* cmd_reader_ = nullptr;
    TopicReader<InsData>* ins_reader_       = nullptr;
    GimbalCmdData cmd_cache_{};
    InsData ins_cache_{};

    // IMU 角速度换算到 PID 单位 (deg/s); feedback_override 指向这两个成员
    float yaw_rate_dps_   = 0;
    float pitch_rate_dps_ = 0;  // 低通后
};
