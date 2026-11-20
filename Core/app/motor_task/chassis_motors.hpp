#pragma once

#include "motor.hpp"
#include "dji_driver.hpp"
#include "cascade_pid.hpp"
#include "power_limiter.hpp"
#include "topic.hpp"
#include "robot_topics.hpp"
#include "dt7_data.hpp"

struct SwerveModule {
    Motor<DjiDriver, CascadePid>* drive = nullptr;  // M3508 驱动
    Motor<DjiDriver, CascadePid>* steer = nullptr;  // GM6020 舵向

    float steer_offset_ecd = 0;  // 舵向零位编码器值 (TODO: 实测标定)
};

/// 单舵轮 PID 调试模式
///
/// 遥控器左摇杆: X→舵向角度, Y→驱动速度
/// 右拨杆中位使能, 下位失能 (ZERO_FORCE)
class ChassisMotors {
public:
    void Init();
    void Tick(float dt);

    static constexpr int kModuleCount = 1;  // 单舵轮调试

private:
    using M = Motor<DjiDriver, CascadePid>;

    SwerveModule module_;

    TopicReader<remote::Dt7Data>* rc_reader_ = nullptr;
    remote::Dt7Data rc_cache_{};

    float steer_target_ = 0;
    float drive_target_ = 0;   // °/s, GDB 可写

    static float NormalizeAngle(float deg);
    static void  OptimizeSteering(float target_deg, float current_deg,
                                  float& out_steer_deg, float& out_drive_sign);
};
