#pragma once

#include "motor.hpp"
#include "dji_driver.hpp"
#include "cascade_pid.hpp"
#include "power_limiter.hpp"
#include "topic.hpp"
#include "robot_topics.hpp"
#include "dt7_data.hpp"
#include "swerve_kinematics.hpp"

#include <array>

struct SwerveModule {
    Motor<DjiDriver, CascadePid>* drive = nullptr;  // M3508 驱动
    Motor<DjiDriver, CascadePid>* steer = nullptr;  // GM6020 舵向

    swerve::WheelPos pos{};        // 安装位置 (m)
    float steer_offset_deg = 0;    // 舵向零位 (deg, 编码器单圈角)
    float drive_dir = 1.0f;        // 驱动电机方向 (±1)

    // 调试观测 (Ozone / GDB)
    float heading_deg = 0;         // 当前轮子朝向 (deg)
    float target_speed = 0;        // 解算轮速 (m/s, 已等比限幅)
    float drive_scale = 0;         // 方向 × cos³
};

/// 四舵轮底盘, 遥控器直驱 (架空调试)
///
/// 左摇杆: 上下 → vx (前正), 左右 → vy (左正); 右摇杆左右 → wz (逆时针正)
/// 右拨杆中位/上位使能, 下位失能 (ZERO_FORCE)
class ChassisMotors {
public:
    void Init();
    void Tick(float dt);

    static constexpr std::size_t kModuleCount = 4;

private:
    using M = Motor<DjiDriver, CascadePid>;

    // 顺序: LF, RF, LB, RB
    std::array<SwerveModule, kModuleCount> modules_{};

    TopicReader<remote::Dt7Data>* rc_reader_ = nullptr;
    remote::Dt7Data rc_cache_{};

    // 当前机体速度指令 (调试观测)
    float vx_ = 0;   // m/s
    float vy_ = 0;   // m/s
    float wz_ = 0;   // rad/s
};
