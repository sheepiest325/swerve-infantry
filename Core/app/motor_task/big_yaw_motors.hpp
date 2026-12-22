#pragma once

#include "motor.hpp"
#include "dm_driver.hpp"
#include "cascade_pid.hpp"
#include "topic.hpp"
#include "robot_topics.hpp"

/// 大 Yaw (底盘板): DM4310 MIT 纯力矩, 用编码器跟随小 Yaw
///
/// 小 Yaw 用 IMU 锁世界朝向, 大 Yaw 转过 Δ 时小 Yaw 相对角减小 Δ。
/// 每收到一帧新命令, 目标取 当前编码器角 + 小 Yaw 相对角 (换算到编码器方向),
/// 两帧命令之间目标不动, 误差随大 Yaw 转动减小。
///
/// 数据流: chassis_cmd_topic (small_yaw_rel / small_yaw_online / mode) → Tick() → CAN 缓冲
///         RelDeg() / IsClosedLoop() → ChassisMotors (motor_task 内直接传参)
///
/// 卸力条件: 命令 ZERO_FORCE、小 Yaw 不在闭环 (含双板通信断开)、大 Yaw 未满上线保持期
class BigYawMotors {
public:
    void Init();
    /// @param chassis_wz 底盘上一拍下发的 wz (rad/s, 逆时针正), 用于速度前馈抵消底盘转动
    void Tick(float dt, float chassis_wz);

    /// 大 Yaw 相对车头夹角 (deg, 俯视逆时针正, ±180); 大 Yaw 离线时为冻结值
    float RelDeg() const { return rel_deg_; }
    /// 大 Yaw 在闭环中 (蕴含: 命令非 ZERO_FORCE 且小 Yaw 闭环, small_yaw_rel 有效)
    bool IsClosedLoop() const { return yaw_->IsActive(); }

private:
    using YawM = Motor<DmDriver, CascadePid>;
    YawM* yaw_ = nullptr;

    TopicReader<ChassisCmdData>* cmd_reader_ = nullptr;
    ChassisCmdData cmd_cache_{};

    float ref_deg_ = 0;   // 电机多圈角目标 (deg)
    float rel_deg_ = 0;
};
