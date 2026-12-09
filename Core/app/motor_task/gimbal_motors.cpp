#include "gimbal_motors.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"

#include <cmath>

void GimbalMotors::Init() {
    // 订阅 Topic
    cmd_reader_ = gimbal_cmd_topic.Subscribe();
    ins_reader_ = ins_topic.Subscribe();

    // 大 Yaw DM4310 — MIT 纯力矩, 角度→速度级联, 反馈用电机多圈角度/速度 (不覆盖)
    {
        CascadePidConfig cfg{};
        cfg.loop_mode = loop_mode::ANGLE_SPEED;
        cfg.angle_pid = {
            .kp      = YAW_ANGLE_KP,
            .ki      = YAW_ANGLE_KI,
            .kd      = YAW_ANGLE_KD,
            .max_out = YAW_ANGLE_MAX_OUT,
        };
        cfg.speed_pid = {
            .kp            = YAW_SPEED_KP,
            .ki            = YAW_SPEED_KI,
            .kd            = YAW_SPEED_KD,
            .max_out       = YAW_SPEED_MAX_OUT,
            .improve_flags = pid::INTEGRAL_LIMIT,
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

    // Pitch GM6020 — 角度→速度级联, 使用 IMU 反馈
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
            .kp            = PITCH_SPEED_KP,
            .ki            = PITCH_SPEED_KI,
            .kd            = PITCH_SPEED_KD,
            .max_out       = PITCH_SPEED_MAX_OUT,
            .improve_flags = pid::INTEGRAL_LIMIT,
            .integral_limit = PITCH_SPEED_INTEGRAL_LIMIT,
        };
        // IMU 反馈覆盖: 角度用 euler[1] (pitch), 角速度用 gyro[1] (y 轴)
        cfg.feedback_override.angle_fb = &ins_cache_.euler[1];
        cfg.feedback_override.speed_fb = &ins_cache_.gyro[1];

        DjiDriverConfig drv_cfg{};
        drv_cfg.motor_type = DjiMotorType::GM6020;
        drv_cfg.can_handle = &PITCH_CAN_HANDLE;
        drv_cfg.motor_id   = PITCH_MOTOR_ID;

        pitch_ = new PitchM(drv_cfg, cfg);
    }
}

void GimbalMotors::Tick(float dt) {
    // 1. 读最新 IMU + 命令
    ins_reader_->Read(ins_cache_);
    cmd_reader_->Read(cmd_cache_);

    // 2. 大 Yaw 在线判定: 首帧反馈前 total_angle 为 0, 掉线时反馈冻结,
    //    两种情况下闭环都会把云台甩向错误角度, 一律按卸力处理
    if (yaw_->IsOnline()) {
        if (yaw_online_ticks_ < YAW_ONLINE_HOLD_TICKS) ++yaw_online_ticks_;
    } else {
        yaw_online_ticks_ = 0;
    }
    const bool yaw_ready = (yaw_online_ticks_ >= YAW_ONLINE_HOLD_TICKS);

    // 3. 模式处理
    // 大 Yaw 失能时仍保持 DM 使能, 由 Update 下发 MIT 零力矩 (等效卸力)
    const bool active   = (cmd_cache_.mode != GimbalMode::ZERO_FORCE);
    const bool yaw_on   = active && yaw_ready;
    const bool yaw_edge = yaw_on && !(last_mode_ != GimbalMode::ZERO_FORCE && yaw_was_ready_);
    if (yaw_on) {
        if (yaw_edge) {
            // 上力边沿 (模式或在线) 清积分, 防止残留积分让云台突跳
            yaw_->GetController().AnglePid().Reset();
            yaw_->GetController().SpeedPid().Reset();
        }
        yaw_->Enable();
        yaw_->SetRef(cmd_cache_.yaw);
    } else {
        yaw_->Disable();
    }
    if (active) {
        pitch_->Enable();
        pitch_->SetRef(cmd_cache_.pitch);
    } else {
        pitch_->Disable();
    }
    last_mode_     = cmd_cache_.mode;
    yaw_was_ready_ = yaw_ready;

    // 4. 更新 PID (disabled 时 Update 内部写零)
    yaw_->Update(dt);
    pitch_->Update(dt);

    // 5. 发布反馈 (gimbal_feed_topic 的唯一写者)
    // yaw 目标与反馈同在电机多圈角度系, robot_task 上力时据此同步目标
    const float yaw_total = yaw_->Measure().total_angle;
    float yaw_single = std::fmod(yaw_total, 360.0f);
    if (yaw_single < 0) yaw_single += 360.0f;

    GimbalFeedData feed{};
    feed.yaw_total        = yaw_total;
    feed.yaw_single_round = yaw_single;
    feed.pitch            = ins_cache_.euler[1];
    feed.yaw_online       = yaw_on;  // 在线且闭环中; 卸力时底盘不得跟随
    gimbal_feed_topic.Publish(feed);
}
