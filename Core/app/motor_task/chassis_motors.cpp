#include "chassis_motors.hpp"
#include "robot_def.hpp"
#include "remote_task.hpp"
#include "math.hpp"

#include <cmath>

namespace {

constexpr float CH_FULL_SCALE = 660.0f;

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

float StickToUnit(int16_t ch) {
    if (ch > -CHASSIS_RC_DEADBAND && ch < CHASSIS_RC_DEADBAND) return 0.0f;
    return math::ClampAbs(static_cast<float>(ch) / CH_FULL_SCALE, 1.0f);
}

} // namespace

// ---- Init ----

void ChassisMotors::Init() {
    rc_reader_ = remote_topic.Subscribe();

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
        m.steer_offset_deg = def.steer_offset_ecd * math::ECD_ANGLE_COEF;
        m.drive_dir        = def.drive_dir;
    }
}

// ---- Tick ----

void ChassisMotors::Tick(float dt) {
    rc_reader_->Read(rc_cache_);

    // 遥控器掉线时 topic 保留最后一帧, 必须按在线状态失能; 右拨杆下位 = ZERO_FORCE
    const bool enabled = RemoteIsOnline() &&
                         (rc_cache_.sw_r == remote::SwitchPos::MID ||
                          rc_cache_.sw_r == remote::SwitchPos::UP);

    if (!enabled) {
        vx_ = vy_ = wz_ = 0;
        for (auto& m : modules_) {
            m.drive->Disable();
            m.steer->Disable();
            m.drive->Update(dt);
            m.steer->Update(dt);
        }
        return;
    }

    // DT7 通道: 上/右为正; 底盘系 y 左正、wz 逆时针正, 故横向两路取反
    vx_ =  StickToUnit(rc_cache_.ch_l_y) * CHASSIS_RC_MAX_V;
    vy_ = -StickToUnit(rc_cache_.ch_l_x) * CHASSIS_RC_MAX_V;
    wz_ = -StickToUnit(rc_cache_.ch_r_x) * CHASSIS_RC_MAX_WZ;

    std::array<swerve::WheelPos, kModuleCount> pos{};
    for (std::size_t i = 0; i < kModuleCount; ++i) pos[i] = modules_[i].pos;

    auto targets = swerve::Inverse(vx_, vy_, wz_, pos);
    swerve::Desaturate(targets, CHASSIS_MAX_WHEEL_SPEED);

    for (std::size_t i = 0; i < kModuleCount; ++i) {
        SwerveModule& m = modules_[i];
        m.drive->Enable();
        m.steer->Enable();

        const float total = m.steer->Measure().total_angle;
        m.heading_deg  = swerve::NormalizeDeg(STEER_ANGLE_DIR * (total - m.steer_offset_deg));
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
        m.drive->SetRef(m.target_speed * m.drive_scale * m.drive_dir * WHEEL_MPS_TO_ROTOR_APS);

        m.steer->Update(dt);
        m.drive->Update(dt);
    }
}
