#include "gimbal_motors.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"
#include "math.hpp"
#include "xTools.hpp"

#include <cmath>

namespace {

float Pitch1Target(Pitch1Pos pos) {
    switch (pos) {
    case Pitch1Pos::RAISED:  return PITCH1_RAISED_RAD;
    case Pitch1Pos::STOW:
    case Pitch1Pos::OFF:
    default:                 return PITCH1_STOW_RAD;
    }
}

} // namespace

// TEMP 调参用: 固定地址, 供 EmberProbe 波形高频采样 (跟随指针的变量只有 20 Hz). 调完删除
struct AxisTune {
    float angle_ref;   // deg, 目标角
    float angle_fb;    // deg, IMU 角
    float speed_ref;   // deg/s, 角度环输出
    float speed_fb;    // deg/s, IMU 角速度 (Pitch 为低通后)
    float torque;      // N·m, 输出力矩 (乘方向前, Pitch 含重力前馈)
};
AxisTune small_yaw_tune{};
AxisTune pitch_tune{};

void GimbalMotors::Init() {
    cmd_reader_ = gimbal_cmd_topic.Subscribe();
    ins_reader_ = ins_topic.Subscribe();
    if (!cmd_reader_ || !ins_reader_) DEBUG_DEADLOCK("[GimbalMotors] topic subscribers full");

    // 小 Yaw DM4310 — MIT 纯力矩, 反馈 IMU 多圈 yaw + gyro z
    {
        CascadePidConfig cfg{};
        cfg.loop_mode = loop_mode::ANGLE_SPEED;
        cfg.angle_pid = {
            .kp      = SMALL_YAW_ANGLE_KP,
            .ki      = SMALL_YAW_ANGLE_KI,
            .kd      = SMALL_YAW_ANGLE_KD,
            .max_out = SMALL_YAW_ANGLE_MAX_OUT,
        };
        cfg.speed_pid = {
            .kp             = SMALL_YAW_SPEED_KP,
            .ki             = SMALL_YAW_SPEED_KI,
            .kd             = SMALL_YAW_SPEED_KD,
            .max_out        = SMALL_YAW_SPEED_MAX_OUT,
            .improve_flags  = pid::INTEGRAL_LIMIT,
            .integral_limit = SMALL_YAW_SPEED_INTEGRAL_LIMIT,
        };
        cfg.feedback_override.angle_fb = &ins_cache_.yaw_total;
        cfg.feedback_override.speed_fb = &yaw_rate_dps_;

        small_yaw_ = new DmM(DmDriverConfig{
                                 .can_handle = &SMALL_YAW_CAN_HANDLE,
                                 .can_id     = SMALL_YAW_DM_CAN_ID,
                                 .rx_id      = SMALL_YAW_DM_MST_ID,
                                 .mode       = DmControlMode::MIT,
                                 .p_max      = SMALL_YAW_DM_P_MAX,
                                 .v_max      = SMALL_YAW_DM_V_MAX,
                                 .t_max      = SMALL_YAW_DM_T_MAX,
                             },
                             cfg);
    }

    // 二级 Pitch DM4310 — MIT 纯力矩, 反馈 IMU euler[1] + 低通 gyro[0]
    {
        CascadePidConfig cfg{};
        cfg.loop_mode = loop_mode::ANGLE_SPEED;
        cfg.angle_pid = {
            .kp      = PITCH_ANGLE_KP,
            .ki      = PITCH_ANGLE_KI,
            .kd      = PITCH_ANGLE_KD,
            .max_out = PITCH_ANGLE_MAX_OUT,
        };
        cfg.speed_pid = {
            .kp             = PITCH_SPEED_KP,
            .ki             = PITCH_SPEED_KI,
            .kd             = PITCH_SPEED_KD,
            .max_out        = PITCH_SPEED_MAX_OUT,
            .improve_flags  = pid::INTEGRAL_LIMIT,
            .integral_limit = PITCH_SPEED_INTEGRAL_LIMIT,
        };
        cfg.feedback_override.angle_fb = &ins_cache_.euler[1];
        cfg.feedback_override.speed_fb = &pitch_rate_dps_;

        pitch_ = new DmM(DmDriverConfig{
                             .can_handle = &PITCH_CAN_HANDLE,
                             .can_id     = PITCH_DM_CAN_ID,
                             .rx_id      = PITCH_DM_MST_ID,
                             .mode       = DmControlMode::MIT,
                             .p_max      = PITCH_DM_P_MAX,
                             .v_max      = PITCH_DM_V_MAX,
                             .t_max      = PITCH_DM_T_MAX,
                         },
                         cfg);
    }

    // 一级 Pitch DM4310 — 位置速度模式
    {
        pitch1_ = new DmDriver(DmDriverConfig{
            .can_handle     = &PITCH_CAN_HANDLE,
            .can_id         = PITCH1_DM_CAN_ID,
            .rx_id          = PITCH1_DM_MST_ID,
            .mode           = DmControlMode::POSITION_VELOCITY,
            .enable_on_init = PITCH1_CALIBRATED,
            .p_max          = PITCH1_DM_P_MAX,
            .v_max          = PITCH1_DM_V_MAX,
            .t_max          = PITCH1_DM_T_MAX,
        });

        // 未标定时不使能, 并发一次失能: 单片机复位 (看门狗等) 而电机没断电时,
        // 通讯丢失保护触发前电机还在上次的使能状态
        if (!PITCH1_CALIBRATED)
            pitch1_->SendModeCmd(DmModeCmd::RESET_MODE);
    }
}

void GimbalMotors::Tick(float dt) {
    ins_reader_->Read(ins_cache_);
    cmd_reader_->Read(cmd_cache_);

    yaw_rate_dps_   = ins_cache_.gyro[2] * math::RAD_2_DEGREE;
    pitch_rate_dps_ = math::LowPassFilter(pitch_rate_dps_,
                                          ins_cache_.gyro[0] * math::RAD_2_DEGREE,
                                          PITCH_GYRO_LPF_COEF);

    const bool active = (cmd_cache_.mode != GimbalMode::ZERO_FORCE);

    // ---- 小 Yaw ----
    // 失能时保持 DM 使能, 下发 MIT 零力矩 (等效卸力)
    if (active) {
        small_yaw_->Enable();
        small_yaw_->SetRef(cmd_cache_.yaw);
    } else {
        small_yaw_->Disable();
    }
    // 方向系数在 PID 之后乘: PID 在 IMU 坐标系里算, 电机力矩方向由安装决定
    const float yaw_out = small_yaw_->ComputeOutput(dt);
    small_yaw_->ApplyOutput(SMALL_YAW_MOTOR_DIR * yaw_out);
    small_yaw_tune = {cmd_cache_.yaw, ins_cache_.yaw_total,
                      small_yaw_->GetController().AnglePid().Output(), yaw_rate_dps_, yaw_out};

    // ---- 二级 Pitch ----
    // 趴下 (一级 Pitch STOW) 且上力: 完全不用 IMU, 由电机 MIT 位置环保持编码器位置.
    // 目标从当前位置限速移到 PITCH_STOW_HOLD_RAD, 不突跳
    const bool pitch_hold = active && cmd_cache_.pitch1 == Pitch1Pos::STOW;
    if (!pitch_hold || !pitch_->IsOnline()) {
        pitch_hold_valid_ = false;
    } else {
        const float goal = PITCH_STOW_HOLD_CALIBRATED ? PITCH_STOW_HOLD_RAD
                                                      : pitch_hold_rad_;
        if (!pitch_hold_valid_) {
            // 从当前位置起步, 不突跳 (未标定时目标即进入时位置)
            pitch_hold_rad_   = pitch_->GetDriver().DmMeasure().position;
            pitch_hold_valid_ = true;
        } else {
            const float step = PITCH_STOW_HOLD_SPEED * dt;
            pitch_hold_rad_ += math::Clamp(goal - pitch_hold_rad_, -step, step);
        }
    }
    if (active && !pitch_hold) {
        CascadeRef ref{};
        ref.target      = cmd_cache_.pitch;
        ref.feedforward = PITCH_GRAVITY_FF *
                          std::cos(ins_cache_.euler[1] * math::DEGREE_2_RAD);
        pitch_->Enable();
        pitch_->SetRef(ref);
    } else {
        pitch_->Disable();
    }
    const float pitch_out = pitch_->ComputeOutput(dt);  // 保持时已 Disable, 只推进在线计数
    if (pitch_hold_valid_) {
        pitch_->GetDriver().SetMitOutput(pitch_hold_rad_, 0.0f,
                                         PITCH_STOW_HOLD_KP, PITCH_STOW_HOLD_KD, 0.0f);
    } else {
        pitch_->ApplyOutput(PITCH_MOTOR_DIR * pitch_out);
    }
    pitch_tune = {cmd_cache_.pitch, ins_cache_.euler[1],
                  pitch_->GetController().AnglePid().Output(), pitch_rate_dps_, pitch_out};

    // ---- 一级 Pitch ----
    // 每拍都发位置帧: 达妙通讯丢失保护会在收不到指令时退出使能 (手册 P9)
    // 卸力时转到哪个位置由 robot_task 决定 (见 cmd.pitch1), 这里只执行
    // OFF: 进入时发一次失能 (want_enable_ 清零, MaintainAll 不再自动重使能), 期间不发位置帧;
    // 离开 OFF 时重新使能, 再从当前位置转向目标
    pitch1_->TickOffline();
    const bool pitch1_off = cmd_cache_.pitch1 == Pitch1Pos::OFF;
    if (PITCH1_CALIBRATED) {
        if (pitch1_off && !pitch1_off_)      pitch1_->SendModeCmd(DmModeCmd::RESET_MODE);
        else if (!pitch1_off && pitch1_off_) pitch1_->SendModeCmd(DmModeCmd::MOTOR_MODE);
        if (!pitch1_off)
            pitch1_->SetPosVelOutput(Pitch1Target(cmd_cache_.pitch1), PITCH1_SPEED);
    }
    pitch1_off_ = pitch1_off;

    // ---- 反馈 (gimbal_feed_topic 的唯一写者) ----
    GimbalFeedData feed{};
    feed.yaw_total     = ins_cache_.yaw_total;
    feed.pitch         = ins_cache_.euler[1];
    feed.small_yaw_rel = math::NormalizeDeg(
        SMALL_YAW_ENCODER_DIR * (small_yaw_->Measure().total_angle - SMALL_YAW_ZERO_DEG));
    feed.yaw_online    = small_yaw_->IsActive();  // 在线且闭环中; 卸力时大 Yaw 与底盘不得跟随
    feed.pitch_online  = pitch_->IsActive();
    gimbal_feed_topic.Publish(feed);
}
