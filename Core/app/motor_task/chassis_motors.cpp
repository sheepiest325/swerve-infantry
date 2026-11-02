#include "chassis_motors.hpp"
#include "robot_def.hpp"
#include "math.hpp"

#include <cmath>

// 正方形布局: 各模块中心到底盘中心的 x/y 偏移 (mm)
static constexpr float kHalfBase  = WHEEL_BASE  / 2.0f;
static constexpr float kHalfTrack = TRACK_WIDTH / 2.0f;

// LF, RF, LB, RB 的位置偏移 (x 正方向为前, y 正方向为左)
static constexpr float kModuleX[4] = { +kHalfBase, +kHalfBase, -kHalfBase, -kHalfBase };
static constexpr float kModuleY[4] = { +kHalfTrack, -kHalfTrack, +kHalfTrack, -kHalfTrack };

// 驱动电机 M3508 CAN ID
static constexpr uint8_t kDriveIds[4] = {
    DRIVE_LF_MOTOR_ID, DRIVE_RF_MOTOR_ID, DRIVE_LB_MOTOR_ID, DRIVE_RB_MOTOR_ID
};

// 舵向电机 GM6020 CAN ID
static constexpr uint8_t kSteerIds[4] = {
    STEER_LF_MOTOR_ID, STEER_RF_MOTOR_ID, STEER_LB_MOTOR_ID, STEER_RB_MOTOR_ID
};

// ---- 角度工具 ----

float ChassisMotors::NormalizeAngle(float deg) {
    deg = std::fmod(deg, 360.0f);
    if (deg > 180.0f)  deg -= 360.0f;
    if (deg < -180.0f) deg += 360.0f;
    return deg;
}

void ChassisMotors::OptimizeSteering(float target_deg, float current_deg,
                                     float& out_steer_deg, float& out_drive_sign) {
    float err = NormalizeAngle(target_deg - current_deg);
    if (std::fabs(err) > 90.0f) {
        // 反转驱动方向, 舵向少转
        err = NormalizeAngle(err + 180.0f);
        out_drive_sign = -1.0f;
    } else {
        out_drive_sign = 1.0f;
    }
    out_steer_deg = current_deg + err;
}

// ---- Init ----

void ChassisMotors::Init() {
    cmd_reader_ = chassis_cmd_topic.Subscribe();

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

    for (int i = 0; i < kModuleCount; ++i) {
        DjiDriverConfig drv{};
        drv.motor_type = DjiMotorType::M3508;
        drv.can_handle = &CHASSIS_CAN_HANDLE;
        drv.motor_id   = kDriveIds[i];
        modules_[i].drive = new M(drv, drive_cfg);

        DjiDriverConfig steer_drv{};
        steer_drv.motor_type = DjiMotorType::GM6020;
        steer_drv.can_handle = &CHASSIS_CAN_HANDLE;
        steer_drv.motor_id   = kSteerIds[i];
        modules_[i].steer = new M(steer_drv, steer_cfg);

        modules_[i].steer_offset_ecd = 0;  // TODO: 每个模块实测标定零位编码器值
    }

    PowerLimiterConfig pl_cfg{};
    pl_cfg.model.output_to_torque = CHASSIS_OUTPUT_TO_TORQUE;
    pl_cfg.motor_count = kModuleCount;
    limiter_.Init(pl_cfg);
}

// ---- Tick ----

void ChassisMotors::Tick(float dt) {
    cmd_reader_->Read(cmd_cache_);

    // ZERO_FORCE: 全部失能
    if (cmd_cache_.mode == ChassisMode::ZERO_FORCE) {
        for (auto& mod : modules_) {
            mod.drive->Disable();
            mod.steer->Disable();
            mod.drive->Update(dt);
            mod.steer->Update(dt);
        }
        return;
    }

    float vx = cmd_cache_.vx, vy = cmd_cache_.vy, wz = cmd_cache_.wz;

    // 舵轮逆运动学: 分解到各模块的速度矢量
    float wheel_speeds[kModuleCount];
    float steer_targets[kModuleCount];
    float max_speed = 0;

    for (int i = 0; i < kModuleCount; ++i) {
        float dx = vx - wz * kModuleY[i];
        float dy = vy + wz * kModuleX[i];
        float speed = std::sqrt(dx * dx + dy * dy);
        float angle = std::atan2(dy, dx) * math::RAD_2_DEGREE;

        wheel_speeds[i]   = speed;
        steer_targets[i]  = angle;
        if (speed > max_speed) max_speed = speed;
    }

    // 归一化: 如果最大轮速超过电机能力则等比缩放
    // TODO: 替换为实际电机最大转速 (deg/s)
    constexpr float kMaxWheelSpeed = 20000.0f;
    if (max_speed > kMaxWheelSpeed) {
        float scale = kMaxWheelSpeed / max_speed;
        for (auto& s : wheel_speeds) s *= scale;
    }

    // 各模块设置目标
    M* drive_motors[kModuleCount];
    for (int i = 0; i < kModuleCount; ++i) {
        auto& mod = modules_[i];
        mod.drive->Enable();
        mod.steer->Enable();

        float current_steer = mod.steer->Measure().total_angle;
        float opt_steer, drive_sign;
        OptimizeSteering(steer_targets[i], current_steer, opt_steer, drive_sign);

        mod.steer->SetRef(opt_steer);
        mod.drive->SetRef(wheel_speeds[i] * drive_sign);

        float steer_output = mod.steer->ComputeOutput(dt);
        mod.steer->ApplyOutput(steer_output);

        drive_motors[i] = mod.drive;
    }

    // 驱动电机: PID + 功率限制
    PowerMotorState states[kModuleCount] = {};
    for (int i = 0; i < kModuleCount; ++i) {
        states[i].pid_output    = drive_motors[i]->ComputeOutput(dt);
        states[i].speed_rad     = drive_motors[i]->Measure().speed_aps * math::DEGREE_2_RAD;
        states[i].set_speed_rad = drive_motors[i]->GetRef().target * math::DEGREE_2_RAD;
        states[i].max_output    = CHASSIS_SPEED_MAX_OUT;
    }

    limiter_.UpdateEnergyLoop(cmd_cache_.power_limit, cmd_cache_.buffer_energy,
                              cmd_cache_.measured_power, dt);
    limiter_.Limit(states, kModuleCount);

    for (int i = 0; i < kModuleCount; ++i)
        drive_motors[i]->ApplyOutput(states[i].pid_output);
}
