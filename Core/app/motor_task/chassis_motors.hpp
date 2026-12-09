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

/// 四舵轮底盘, 遥控器直驱
///
/// 左摇杆: 上下 → vx (前正), 左右 → vy (左正); 右摇杆左右给大 Yaw
/// 右拨杆: 下 = 失能; 中 = 不跟随 (车头系平移, wz = 0);
///         上 = 跟随 (云台系平移, wz 由云台夹角闭环; 大 Yaw 离线时退化为中位)
/// 左拨杆上 = 小陀螺 (优先于跟随, 云台系平移, wz = CHASSIS_SPIN_WZ)
class ChassisMotors {
public:
    void Init();
    void Tick(float dt);

    static constexpr std::size_t kModuleCount = 4;

private:
    using M = Motor<DjiDriver, CascadePid>;

    void PublishFeed();

    // 顺序: LF, RF, LB, RB
    std::array<SwerveModule, kModuleCount> modules_{};

    TopicReader<remote::Dt7Data>* rc_reader_ = nullptr;
    remote::Dt7Data rc_cache_{};
    TopicReader<GimbalFeedData>* gimbal_feed_reader_ = nullptr;
    GimbalFeedData gimbal_feed_{};

    // 底盘跟随: 云台夹角 → wz
    PidController follow_pid_{};
    bool last_follow_ = false;

    // 当前机体速度指令 (调试观测)
    float vx_ = 0;   // m/s
    float vy_ = 0;   // m/s
    float wz_ = 0;      // rad/s, 等比限幅后实际下发 (发布给云台前馈)
    float wz_cmd_ = 0;  // rad/s, 斜坡后的 wz 指令
    float gimbal_rel_deg_ = 0;  // 云台相对车头夹角 (deg, 逆时针正)
};
