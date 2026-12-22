#include "big_yaw_motors.hpp"
#include "robot_def.hpp"
#include "math.hpp"
#include "xTools.hpp"

void BigYawMotors::Init() {
    cmd_reader_ = chassis_cmd_topic.Subscribe();
    if (!cmd_reader_) DEBUG_DEADLOCK("[BigYawMotors] chassis_cmd_topic subscribers full");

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

    yaw_ = new YawM(DmDriverConfig{
                        .can_handle = &YAW_CAN_HANDLE,
                        .can_id     = YAW_DM_CAN_ID,
                        .rx_id      = YAW_DM_MST_ID,
                        .mode       = DmControlMode::MIT,
                        .p_max      = YAW_DM_P_MAX,
                        .v_max      = YAW_DM_V_MAX,
                        .t_max      = YAW_DM_T_MAX,
                    },
                    cfg);
}

void BigYawMotors::Tick(float dt, float chassis_wz) {
    const bool fresh = cmd_reader_->Read(cmd_cache_);

    const bool want_on = cmd_cache_.small_yaw_online &&
                         cmd_cache_.mode != ChassisMode::ZERO_FORCE;

    const float total = yaw_->Measure().total_angle;
    if (want_on) {
        // 上一拍没在出力 (刚上力或刚恢复在线) 时目标从当前角重算;
        // 出力中只在收到新命令时重算, 两帧命令之间目标不动
        if (!yaw_->IsActive() || fresh) {
            // 小 Yaw 逆时针偏 θ → 大 Yaw 逆时针转 θ; 编码器增量 = YAW_ENCODER_DIR × 逆时针角
            ref_deg_ = total + YAW_ENCODER_DIR * cmd_cache_.small_yaw_rel;
        }
        // 底盘逆时针转 wz 时, 大 Yaw 相对车头须顺时针转 wz 才能保持世界朝向;
        // 编码器速度 = YAW_ENCODER_DIR × 逆时针角速度
        CascadeRef ref{ref_deg_};
        ref.speed_feedforward = YAW_CHASSIS_WZ_FF * YAW_ENCODER_DIR * (-chassis_wz) * math::RAD_2_DEGREE;
        yaw_->Enable();
        yaw_->SetRef(ref);
    } else {
        // 失能时保持 DM 使能, Update 下发 MIT 零力矩 (等效卸力)
        yaw_->Disable();
    }

    yaw_->Update(dt);

    rel_deg_ = math::NormalizeDeg(YAW_ENCODER_DIR * (total - YAW_ZERO_DEG));
}
