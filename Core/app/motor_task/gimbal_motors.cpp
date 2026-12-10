#include "gimbal_motors.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"
#include "math.hpp"
#include "swerve_kinematics.hpp"

#include <cmath>

namespace {

DmDriverConfig MitConfig(CAN_HandleTypeDef* can, uint32_t tx_id, uint32_t rx_id,
                         float p_max, float v_max, float t_max) {
    DmDriverConfig cfg{};
    cfg.can_handle = can;
    cfg.tx_id      = tx_id;
    cfg.rx_id      = rx_id;
    cfg.cmd_id     = tx_id;  // MIT 模式使能帧发到 CAN_ID
    cfg.mode       = DmControlMode::MIT;
    cfg.p_max      = p_max;
    cfg.v_max      = v_max;
    cfg.t_max      = t_max;
    return cfg;
}

float Pitch1Target(Pitch1Pos pos) {
    switch (pos) {
    case Pitch1Pos::RAISED:  return PITCH1_RAISED_RAD;
    case Pitch1Pos::LOWERED: return PITCH1_LOWERED_RAD;
    case Pitch1Pos::STOW:
    default:                 return PITCH1_STOW_RAD;
    }
}

} // namespace

void GimbalMotors::Init() {
    cmd_reader_ = gimbal_cmd_topic.Subscribe();
    ins_reader_ = ins_topic.Subscribe();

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

        small_yaw_ = new DmM(MitConfig(&SMALL_YAW_CAN_HANDLE,
                                       SMALL_YAW_DM_TX_ID, SMALL_YAW_DM_MST_ID,
                                       SMALL_YAW_DM_P_MAX, SMALL_YAW_DM_V_MAX,
                                       SMALL_YAW_DM_T_MAX),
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

        pitch_ = new DmM(MitConfig(&PITCH_CAN_HANDLE, PITCH_DM_TX_ID, PITCH_DM_MST_ID,
                                   PITCH_DM_P_MAX, PITCH_DM_V_MAX, PITCH_DM_T_MAX),
                         cfg);
    }

    // 一级 Pitch DM4310 — 位置速度模式, 使能/控制帧都发到 0x100+CAN_ID
    {
        DmDriverConfig drv_cfg{};
        drv_cfg.can_handle = &PITCH_CAN_HANDLE;
        drv_cfg.tx_id      = PITCH1_DM_TX_ID;
        drv_cfg.rx_id      = PITCH1_DM_MST_ID;
        drv_cfg.cmd_id     = PITCH1_DM_TX_ID;
        drv_cfg.mode       = DmControlMode::POSITION_VELOCITY;
        drv_cfg.p_max      = PITCH1_DM_P_MAX;
        drv_cfg.v_max      = PITCH1_DM_V_MAX;
        drv_cfg.t_max      = PITCH1_DM_T_MAX;
        pitch1_ = new DmDriver(drv_cfg);

        // 构造函数已发使能; 未标定时立即失能, want_enable_ 置 false 后 MaintainAll 不再重使能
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
    // 保持计数每拍都要跑 (写在 && 左侧), 卸力期间上线的电机才能在上力时立即接管
    const bool yaw_on = yaw_hold_.Update(small_yaw_->IsOnline()) && active;
    if (yaw_on) {
        if (!yaw_on_) {
            // 上力边沿 (模式或在线) 清积分, 防止残留积分让云台突跳
            small_yaw_->GetController().AnglePid().Reset();
            small_yaw_->GetController().SpeedPid().Reset();
        }
        small_yaw_->Enable();
        small_yaw_->SetRef(cmd_cache_.yaw);
    } else {
        small_yaw_->Disable();
    }
    yaw_on_ = yaw_on;
    // 方向系数在 PID 之后乘: PID 在 IMU 坐标系里算, 电机力矩方向由安装决定
    small_yaw_->ApplyOutput(SMALL_YAW_MOTOR_DIR * small_yaw_->ComputeOutput(dt));

    // ---- 二级 Pitch ----
    const bool pitch_on = pitch_hold_.Update(pitch_->IsOnline()) && active;
    if (pitch_on) {
        if (!pitch_on_) {
            pitch_->GetController().AnglePid().Reset();
            pitch_->GetController().SpeedPid().Reset();
        }
        CascadeRef ref{};
        ref.target      = cmd_cache_.pitch;
        ref.feedforward = PITCH_GRAVITY_FF *
                          std::cos(ins_cache_.euler[1] * math::DEGREE_2_RAD);
        pitch_->Enable();
        pitch_->SetRef(ref);
    } else {
        pitch_->Disable();
    }
    pitch_on_ = pitch_on;
    pitch_->ApplyOutput(PITCH_MOTOR_DIR * pitch_->ComputeOutput(dt));

    // ---- 一级 Pitch ----
    // 每拍都发位置帧: 达妙通讯丢失保护会在收不到指令时退出使能 (手册 P9)
    pitch1_->TickOffline();
    if (PITCH1_CALIBRATED) {
        const Pitch1Pos pos = active ? cmd_cache_.pitch1 : Pitch1Pos::STOW;
        pitch1_->SetPosVelOutput(Pitch1Target(pos), PITCH1_SPEED);
    }

    // ---- 反馈 (gimbal_feed_topic 的唯一写者) ----
    GimbalFeedData feed{};
    feed.yaw_total     = ins_cache_.yaw_total;
    feed.pitch         = ins_cache_.euler[1];
    feed.small_yaw_rel = swerve::NormalizeDeg(
        SMALL_YAW_ENCODER_DIR * (small_yaw_->Measure().total_angle - SMALL_YAW_ZERO_DEG));
    feed.yaw_online    = yaw_on;  // 在线且闭环中; 卸力时大 Yaw 与底盘不得跟随
    gimbal_feed_topic.Publish(feed);
}
