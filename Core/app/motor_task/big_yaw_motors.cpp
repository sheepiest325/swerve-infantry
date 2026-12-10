#include "big_yaw_motors.hpp"
#include "robot_def.hpp"
#include "swerve_kinematics.hpp"

void BigYawMotors::Init() {
    cmd_reader_ = chassis_cmd_topic.Subscribe();

    CascadePidConfig cfg{};
    cfg.loop_mode = loop_mode::ANGLE_SPEED;
    cfg.angle_pid = {
        .kp      = YAW_ANGLE_KP,
        .ki      = YAW_ANGLE_KI,
        .kd      = YAW_ANGLE_KD,
        .max_out = YAW_ANGLE_MAX_OUT,
    };
    cfg.speed_pid = {
        .kp             = YAW_SPEED_KP,
        .ki             = YAW_SPEED_KI,
        .kd             = YAW_SPEED_KD,
        .max_out        = YAW_SPEED_MAX_OUT,
        .improve_flags  = pid::INTEGRAL_LIMIT,
        .integral_limit = YAW_SPEED_INTEGRAL_LIMIT,
    };

    DmDriverConfig drv_cfg{};
    drv_cfg.can_handle = &YAW_CAN_HANDLE;
    drv_cfg.tx_id      = YAW_DM_TX_ID;
    drv_cfg.rx_id      = YAW_DM_MST_ID;
    drv_cfg.cmd_id     = YAW_DM_CMD_ID;
    drv_cfg.mode       = DmControlMode::MIT;
    drv_cfg.p_max      = YAW_DM_P_MAX;
    drv_cfg.v_max      = YAW_DM_V_MAX;
    drv_cfg.t_max      = YAW_DM_T_MAX;

    yaw_ = new YawM(drv_cfg, cfg);
}

void BigYawMotors::Tick(float dt) {
    const bool fresh = cmd_reader_->Read(cmd_cache_);

    // 保持计数每拍都要跑, 否则卸力期间上线的电机要等满保持期才能接管
    const bool ready = hold_.Update(yaw_->IsOnline());
    const bool on = ready && cmd_cache_.small_yaw_online &&
                    cmd_cache_.mode != ChassisMode::ZERO_FORCE;

    const float total = yaw_->Measure().total_angle;
    if (on) {
        if (!on_) {
            // 上力边沿清积分, 防止残留积分让云台突跳
            yaw_->GetController().AnglePid().Reset();
            yaw_->GetController().SpeedPid().Reset();
        }
        if (!on_ || fresh) {
            // 小 Yaw 逆时针偏 θ → 大 Yaw 逆时针转 θ; 编码器增量 = YAW_ENCODER_DIR × 逆时针角
            ref_deg_ = total + YAW_ENCODER_DIR * cmd_cache_.small_yaw_rel;
        }
        yaw_->Enable();
        yaw_->SetRef(ref_deg_);
    } else {
        // 失能时保持 DM 使能, Update 下发 MIT 零力矩 (等效卸力)
        yaw_->Disable();
    }
    on_ = on;

    yaw_->Update(dt);

    rel_deg_ = swerve::NormalizeDeg(YAW_ENCODER_DIR * (total - YAW_ZERO_DEG));
}
