#pragma once

#include "motor.hpp"
#include "dji_driver.hpp"
#include "cascade_pid.hpp"
#include "power_limiter.hpp"
#include "topic.hpp"
#include "robot_topics.hpp"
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

/// 四舵轮底盘, 执行 chassis_cmd_topic (模式与摇杆平移由 robot_task 决定)
///
/// ZERO_FORCE: 全部失能
/// NO_FOLLOW:  车头系平移, wz = 0
/// FOLLOW_GIMBAL_YAW: 云台系平移, wz 由云台相对车头夹角闭环
/// ROTATE:     云台系平移, wz = CHASSIS_SPIN_WZ
/// 跟随 / 小陀螺要求大 Yaw 闭环 (蕴含小 Yaw 闭环), 否则退化为 NO_FOLLOW
/// 某一组舵向本拍不出力 (掉线或上线保持期内) 时, 同组驱动卸力, 其余轮组照常执行命令
/// 云台相对车头夹角 = 大 Yaw 相对车头 + 小 Yaw 相对大 Yaw (cmd.small_yaw_rel)
class ChassisMotors {
public:
    void Init();

    /// @param big_yaw_rel_deg 大 Yaw 相对车头夹角 (deg, 俯视逆时针正), 见 BigYawMotors::RelDeg
    /// @param big_yaw_closed  大 Yaw 闭环中, 见 BigYawMotors::IsClosedLoop
    /// 上一拍等比限幅后实际下发的 wz (rad/s, 逆时针正)
    float Wz() const { return wz_; }
    void Tick(float dt, float big_yaw_rel_deg, bool big_yaw_closed);

    static constexpr std::size_t kModuleCount = 4;

private:
    using M = Motor<DjiDriver, CascadePid>;

    void PublishFeed();

    // 顺序: LF, RF, LB, RB
    std::array<SwerveModule, kModuleCount> modules_{};

    TopicReader<ChassisCmdData>* cmd_reader_ = nullptr;
    ChassisCmdData cmd_cache_{};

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
