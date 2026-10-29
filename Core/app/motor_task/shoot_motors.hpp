#pragma once

#include "motor.hpp"
#include "dji_driver.hpp"
#include "dm_driver.hpp"
#include "cascade_pid.hpp"
#include "topic.hpp"
#include "robot_topics.hpp"

#include <cstdint>

/// 发射电机执行层（motor_task 独占，外部通过 shoot_cmd_topic 下发命令）
///
/// 数据流: shoot_cmd_topic → Tick() → 模式处理 → PID → CAN 缓冲
class ShootMotors {
public:
    void Init();
    void Tick(float dt);

private:
    using FrictionM = Motor<DjiDriver, CascadePid>;  // 摩擦轮 M3508 (电流环)
    using LoaderM   = Motor<DmDriver, CascadePid>;   // 拨弹盘 DM4310 (速度模式 + 角度外环)
    FrictionM* friction_l_ = nullptr;
    FrictionM* friction_r_ = nullptr;
    LoaderM*   loader_     = nullptr;

    TopicReader<ShootCmdData>* cmd_reader_ = nullptr;
    ShootCmdData cmd_cache_{};

    float loader_angle_target_ = 0;  // 单发/三连角度目标
    LoaderMode last_load_mode_ = LoaderMode::STOP;  // 上周期模式, 用于边沿检测
    bool loader_hw_enabled_ = true;  // DM 硬件使能态(构造时已使能), STOP↔active 边沿切换
};
