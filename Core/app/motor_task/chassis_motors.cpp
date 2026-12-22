#include "chassis_motors.hpp"
#include "robot_def.hpp"
#include "math.hpp"
#include "xTools.hpp"

#include <cmath>

namespace {

// 轮线速度 (m/s) → M3508 转子角速度 (deg/s)
constexpr float WHEEL_MPS_TO_ROTOR_APS =
    1000.0f / RADIUS_WHEEL * math::RAD_2_DEGREE * REDUCTION_RATIO_WHEEL;

constexpr float HALF_BASE  = WHEEL_BASE  * 0.5f * 0.001f;  // m
constexpr float HALF_TRACK = TRACK_WIDTH * 0.5f * 0.001f;  // m

struct ModuleDef {
    uint8_t drive_id;
    uint8_t steer_id;
    swerve::WheelPos pos;
    uint16_t steer_offset_ecd;
    float drive_dir;
};

constexpr ModuleDef MODULE_DEFS[ChassisMotors::kModuleCount] = {
    {DRIVE_LF_MOTOR_ID, STEER_LF_MOTOR_ID, { HALF_BASE,  HALF_TRACK}, STEER_LF_OFFSET_ECD, DRIVE_LF_DIR},
    {DRIVE_RF_MOTOR_ID, STEER_RF_MOTOR_ID, { HALF_BASE, -HALF_TRACK}, STEER_RF_OFFSET_ECD, DRIVE_RF_DIR},
    {DRIVE_LB_MOTOR_ID, STEER_LB_MOTOR_ID, {-HALF_BASE,  HALF_TRACK}, STEER_LB_OFFSET_ECD, DRIVE_LB_DIR},
    {DRIVE_RB_MOTOR_ID, STEER_RB_MOTOR_ID, {-HALF_BASE, -HALF_TRACK}, STEER_RB_OFFSET_ECD, DRIVE_RB_DIR},
};

} // namespace

// ---- Init ----

void ChassisMotors::Init() {
    cmd_reader_ = chassis_cmd_topic.Subscribe();
    if (!cmd_reader_) DEBUG_DEADLOCK("[ChassisMotors] chassis_cmd_topic subscribers full");

    follow_pid_.Init({
        .kp        = CHASSIS_FOLLOW_KP,
        .ki        = CHASSIS_FOLLOW_KI,
        .kd        = CHASSIS_FOLLOW_KD,
        .max_out   = CHASSIS_FOLLOW_MAX_WZ,
        .dead_band = CHASSIS_FOLLOW_DEADBAND,
    });

    // M3508 驱动电机: 速度环
    CascadePidConfig drive_cfg{};
    drive_cfg.loop_mode = loop_mode::SPEED;
    drive_cfg.speed_pid = {
        .kp            = CHASSIS_SPEED_KP,
        .ki            = CHASSIS_SPEED_KI,
        .kd            = CHASSIS_SPEED_KD,
        .max_out       = CHASSIS_SPEED_MAX_OUT,
        .improve_flags = pid::INTEGRAL_LIMIT,
        .integral_limit = CHASSIS_SPEED_INTEGRAL_LIMIT,
    };

    // GM6020 舵向电机: 角度+速度级联
    CascadePidConfig steer_cfg{};
    steer_cfg.loop_mode = loop_mode::ANGLE_SPEED;
    steer_cfg.angle_pid = {
        .kp      = STEER_ANGLE_KP,
        .ki      = STEER_ANGLE_KI,
        .kd      = STEER_ANGLE_KD,
        .max_out = STEER_ANGLE_MAX_OUT,
    };
    steer_cfg.speed_pid = {
        .kp            = STEER_SPEED_KP,
        .ki            = STEER_SPEED_KI,
        .kd            = STEER_SPEED_KD,
        .max_out       = STEER_SPEED_MAX_OUT,
        .improve_flags = pid::INTEGRAL_LIMIT,
        .integral_limit = STEER_SPEED_INTEGRAL_LIMIT,
    };

    for (std::size_t i = 0; i < kModuleCount; ++i) {
        const ModuleDef& def = MODULE_DEFS[i];
        SwerveModule& m = modules_[i];

        DjiDriverConfig drv{};
        drv.motor_type = DjiMotorType::M3508;
        drv.can_handle = &CHASSIS_CAN_HANDLE;
        drv.motor_id   = def.drive_id;
        m.drive = new M(drv, drive_cfg);

        DjiDriverConfig steer_drv{};
        steer_drv.motor_type = DjiMotorType::GM6020_CURRENT;
        steer_drv.can_handle = &STEER_CAN_HANDLE;
        steer_drv.motor_id   = def.steer_id;
        m.steer = new M(steer_drv, steer_cfg);

        m.pos              = def.pos;
        m.steer_offset_deg = static_cast<float>(def.steer_offset_ecd) * math::ECD_ANGLE_COEF;
        m.drive_dir        = def.drive_dir;
    }
}

// ---- 反馈 (chassis_feed_topic 的唯一写者) ----

void ChassisMotors::PublishFeed() {
    ChassisFeedData feed{};
    feed.wz = wz_;
    chassis_feed_topic.Publish(feed);
}

// TEMP 调参用: 固定地址, 供 EmberProbe 波形高频采样. 调完删除
struct FollowTune {
    float rel_deg;    // deg, 云台相对车头夹角 (目标 0)
    float big_yaw;    // deg, 大 Yaw 相对车头
    float small_yaw;  // deg, 小 Yaw 相对大 Yaw
    float wz_target;  // rad/s, 跟随 PID 输出
    float wz;         // rad/s, 斜坡+限幅后实际下发
    uint8_t follow;   // 1 = 跟随生效
};
FollowTune follow_tune{};

// ---- Tick ----

void ChassisMotors::Tick(float dt, float big_yaw_rel_deg, bool big_yaw_closed) {  // NOLINT(bugprone-easily-swappable-parameters)
    // 遥控离线 / 双板通信断开由命令发布者转成 ZERO_FORCE, 这里只看模式
    cmd_reader_->Read(cmd_cache_);
    const bool enabled = (cmd_cache_.mode != ChassisMode::ZERO_FORCE);

    // 云台相对车头夹角 (逆时针正, ±180) = 大 Yaw 相对车头 + 小 Yaw 相对大 Yaw
    gimbal_rel_deg_ = math::NormalizeDeg(big_yaw_rel_deg + cmd_cache_.small_yaw_rel);

    // 小陀螺 / 跟随都要大 Yaw 闭环 (此时小 Yaw 也在闭环, 云台系才有意义)
    const bool gimbal_ok = enabled && big_yaw_closed;
    const bool spin   = gimbal_ok && cmd_cache_.mode == ChassisMode::ROTATE;
    const bool follow = gimbal_ok && cmd_cache_.mode == ChassisMode::FOLLOW_GIMBAL_YAW;
    if (follow && !last_follow_) follow_pid_.Reset();
    last_follow_ = follow;

    if (!enabled) {
        vx_ = vy_ = wz_ = wz_cmd_ = 0;
        PublishFeed();
        for (auto& m : modules_) {
            m.drive->Disable();
            m.steer->Disable();
            m.drive->Update(dt);
            m.steer->Update(dt);
        }
        return;
    }

    const float sx = cmd_cache_.vx;
    const float sy = cmd_cache_.vy;

    float wz_target = 0.0f;
    if (spin || follow) {
        // 摇杆在云台系: 旋转夹角 θ 映射到底盘系, 往前推 = 往云台朝向走
        const float th = gimbal_rel_deg_ * math::DEGREE_2_RAD;
        const float c = std::cos(th), s = std::sin(th);
        vx_ = c * sx - s * sy;
        vy_ = s * sx + c * sy;
        // 小陀螺: 固定转速; 跟随: 云台在车头逆时针侧 (θ>0) → 底盘逆时针转去对齐
        wz_target = spin ? CHASSIS_SPIN_WZ
                         : follow_pid_.Calculate(-gimbal_rel_deg_, 0.0f, dt);
    } else {
        // 不跟随: 车头系平移, 不旋转
        vx_ = sx;
        vy_ = sy;
    }
    // wz 斜坡: 进出小陀螺不突变, 底盘实际转速与前馈指令更一致
    const float step = CHASSIS_WZ_ACCEL * dt;
    wz_cmd_ += math::Clamp(wz_target - wz_cmd_, -step, step);

    std::array<swerve::WheelPos, kModuleCount> pos{};
    for (std::size_t i = 0; i < kModuleCount; ++i) pos[i] = modules_[i].pos;

    auto targets = swerve::Inverse(vx_, vy_, wz_cmd_, pos);
    const float k = swerve::Desaturate(targets, CHASSIS_MAX_WHEEL_SPEED);
    // 发布等比限幅后的实际 wz, 云台前馈按此扣除底盘转角
    wz_ = wz_cmd_ * k;
    PublishFeed();
    follow_tune = {gimbal_rel_deg_, big_yaw_rel_deg, cmd_cache_.small_yaw_rel,
                   wz_target, wz_, static_cast<uint8_t>(follow)};

    for (std::size_t i = 0; i < kModuleCount; ++i) {
        SwerveModule& m = modules_[i];
        m.steer->Enable();

        const float total = m.steer->Measure().total_angle;
        m.heading_deg  = math::NormalizeDeg(STEER_ANGLE_DIR * (total - m.steer_offset_deg));
        m.target_speed = targets[i].speed;

        float steer_ref = total;  // 默认保持当前位置
        if (m.target_speed < STEER_HOLD_SPEED) {
            m.drive_scale = 0;
        } else {
            const swerve::SteerCmd cmd = swerve::Optimize(
                targets[i].heading_deg, m.heading_deg, STEER_ALIGN_DEADBAND);
            steer_ref     = total + STEER_ANGLE_DIR * cmd.delta_deg;
            m.drive_scale = cmd.drive_scale;
        }

        m.steer->SetRef(steer_ref);
        m.steer->Update(dt);

        // 舵向本拍不出力时轮子朝向不受控, 同组驱动一起卸力; 舵向重新出力的那一拍驱动跟着上力
        if (m.steer->IsActive()) m.drive->Enable();
        else                     m.drive->Disable();
        m.drive->SetRef(m.target_speed * m.drive_scale * m.drive_dir * WHEEL_MPS_TO_ROTOR_APS);
        m.drive->Update(dt);
    }
}
