#include "chassis_motors.hpp"
#include "robot_def.hpp"
#include "math.hpp"

#include <cmath>

// 遥控器满杆值
static constexpr float CH_FULL_SCALE = 660.0f;

// 摇杆满杆对应的舵向角速度 (deg/s)
static constexpr float STEER_SENSITIVITY = 360.0f;

// 摇杆满杆对应的驱动轮速 (电机转子 deg/s)
static constexpr float DRIVE_SENSITIVITY = 10000.0f;

// 任务周期 (motor_task 1kHz)
static constexpr float TASK_DT = 0.001f;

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

    // 单个舵轮: CAN1, 驱动 ID=1, 舵向 ID=1
    DjiDriverConfig drv{};
    drv.motor_type = DjiMotorType::M3508;
    drv.can_handle = &CHASSIS_CAN_HANDLE;
    drv.motor_id   = 1;
    module_.drive = new M(drv, drive_cfg);

    DjiDriverConfig steer_drv{};
    steer_drv.motor_type = DjiMotorType::GM6020_CURRENT;
    steer_drv.can_handle = &CHASSIS_CAN_HANDLE;
    steer_drv.motor_id   = 1;
    module_.steer = new M(steer_drv, steer_cfg);
}

// ---- Tick ----

void ChassisMotors::Tick(float dt) {
    rc_reader_->Read(rc_cache_);

    // 右拨杆下位 = ZERO_FORCE
    bool enabled = (rc_cache_.sw_r == remote::SwitchPos::MID ||
                    rc_cache_.sw_r == remote::SwitchPos::UP);

    if (!enabled) {
        module_.drive->Disable();
        module_.steer->Disable();
        module_.drive->Update(dt);
        module_.steer->Update(dt);
        steer_target_ = module_.steer->Measure().total_angle;
        return;
    }

    module_.drive->Enable();
    module_.steer->Enable();

    // ---- 遥控器输入 ----
    // 右摇杆 X → 舵向角速度指令, 积分到 steer_target_
    float steer_rate = static_cast<float>(rc_cache_.ch_r_x) / CH_FULL_SCALE
                       * STEER_SENSITIVITY;
    steer_target_ += steer_rate * dt;

    // 左摇杆 Y → 驱动轮速指令 (deg/s)
    float raw_drive = static_cast<float>(rc_cache_.ch_l_y) / CH_FULL_SCALE
                      * DRIVE_SENSITIVITY;

    // 零交叉优化
    float opt_steer_deg;
    float drive_sign;
    OptimizeSteering(steer_target_,
                     module_.steer->Measure().total_angle,
                     opt_steer_deg, drive_sign);

    module_.steer->SetRef(opt_steer_deg);
    module_.drive->SetRef(raw_drive * drive_sign);

    float steer_output = module_.steer->ComputeOutput(dt);
    module_.steer->ApplyOutput(steer_output);

    float drive_output = module_.drive->ComputeOutput(dt);
    module_.drive->ApplyOutput(drive_output);
}
