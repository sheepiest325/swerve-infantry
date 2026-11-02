#pragma once

#include "motor.hpp"
#include "dji_driver.hpp"
#include "cascade_pid.hpp"
#include "power_limiter.hpp"
#include "topic.hpp"
#include "robot_topics.hpp"

struct SwerveModule {
    Motor<DjiDriver, CascadePid>* drive = nullptr;  // M3508 驱动
    Motor<DjiDriver, CascadePid>* steer = nullptr;  // GM6020 舵向

    float steer_offset_ecd = 0;  // 舵向零位编码器值 (TODO: 实测标定)
};

/// 四舵底盘电机执行层
///
/// 数据流: chassis_cmd_topic → Tick() → 舵轮 IK → PID → 功率限制 → CAN 缓冲
class ChassisMotors {
public:
    void Init();
    void Tick(float dt);

    static constexpr int kModuleCount = 4;

private:
    using M = Motor<DjiDriver, CascadePid>;

    SwerveModule modules_[kModuleCount];  // LF, RF, LB, RB
    PowerLimiter limiter_;

    TopicReader<ChassisCmdData>* cmd_reader_ = nullptr;
    ChassisCmdData cmd_cache_{};

    static float NormalizeAngle(float deg);
    static void  OptimizeSteering(float target_deg, float current_deg,
                                  float& out_steer_deg, float& out_drive_sign);
};
