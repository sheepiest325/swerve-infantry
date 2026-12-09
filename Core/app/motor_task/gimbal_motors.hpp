#pragma once

#include "motor.hpp"
#include "dji_driver.hpp"
#include "dm_driver.hpp"
#include "cascade_pid.hpp"
#include "topic.hpp"
#include "robot_topics.hpp"
#include "ins_data.hpp"

/// 云台电机执行层（motor_task 独占，外部通过 gimbal_cmd_topic 下发命令）
///
/// 大 Yaw: DM4310 MIT 纯力矩, 角度→速度串级, 反馈用电机多圈角度/速度
/// Pitch:  GM6020, 角度→速度串级, 反馈用 IMU
///
/// 数据流: gimbal_cmd_topic + ins_topic → Tick() → PID → CAN 缓冲
///         Tick() → gimbal_feed_topic (发布反馈供 robot_task 使用)
class GimbalMotors {
public:
    void Init();
    void Tick(float dt);

private:
    using YawM   = Motor<DmDriver, CascadePid>;
    using PitchM = Motor<DjiDriver, CascadePid>;
    YawM*   yaw_   = nullptr;
    PitchM* pitch_ = nullptr;

    TopicReader<GimbalCmdData>* cmd_reader_ = nullptr;
    TopicReader<InsData>* ins_reader_       = nullptr;
    GimbalCmdData cmd_cache_{};
    InsData ins_cache_{};
    GimbalMode last_mode_ = GimbalMode::ZERO_FORCE;

    // 大 Yaw 上线后连续在线计数; 满 YAW_ONLINE_HOLD_TICKS 才允许上力,
    // 留出时间让 robot_task 把目标同步到真实反馈
    static constexpr uint16_t YAW_ONLINE_HOLD_TICKS = 20;  // 1 kHz → 20 ms
    uint16_t yaw_online_ticks_ = 0;
    bool     yaw_was_ready_    = false;
};
