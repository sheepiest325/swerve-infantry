#include "shoot_motors.hpp"
#include "robot_def.hpp"
#include "xTools.hpp"

void ShootMotors::Init() {
    // 订阅命令 Topic
    cmd_reader_ = shoot_cmd_topic.Subscribe();
    if (!cmd_reader_) DEBUG_DEADLOCK("[ShootMotors] shoot_cmd_topic subscribers full");

    // 摩擦轮 M3508 — 速度环
    CascadePidConfig friction_cfg{};
    friction_cfg.loop_mode = loop_mode::SPEED;
    friction_cfg.speed_pid = {
        .kp            = FRICTION_SPEED_KP,
        .ki            = FRICTION_SPEED_KI,
        .kd            = FRICTION_SPEED_KD,
        .max_out       = FRICTION_SPEED_MAX_OUT,
        .improve_flags = pid::INTEGRAL_LIMIT,
        .integral_limit = FRICTION_SPEED_INTEGRAL_LIMIT,
    };

    {
        DjiDriverConfig drv_cfg{};
        drv_cfg.motor_type = DjiMotorType::M3508;
        drv_cfg.can_handle = &FRICTION_CAN_HANDLE;
        drv_cfg.motor_id   = FRICTION_L_MOTOR_ID;
        friction_l_ = new FrictionM(drv_cfg, friction_cfg);
    }
    {
        DjiDriverConfig drv_cfg{};
        drv_cfg.motor_type = DjiMotorType::M3508;
        drv_cfg.can_handle = &FRICTION_CAN_HANDLE;
        drv_cfg.motor_id   = FRICTION_R_MOTOR_ID;
        friction_r_ = new FrictionM(drv_cfg, friction_cfg);
    }

    // 拨弹盘 DM4310 — 速度模式: 电机内部闭环速度, 主控只做角度外环
    // 单发/三连用 ANGLE 环(角度→速度); 连发/反转用 OPEN 直接透传速度
    {
        CascadePidConfig cfg{};
        cfg.loop_mode = loop_mode::ANGLE;
        cfg.angle_pid = {
            .kp      = LOADER_ANGLE_KP,
            .ki      = LOADER_ANGLE_KI,
            .kd      = LOADER_ANGLE_KD,
            .max_out = LOADER_ANGLE_MAX_OUT,  // deg/s, 角度环输出即速度设定值
        };

        loader_ = new LoaderM(DmDriverConfig{
                                  .can_handle = &LOADER_CAN_HANDLE,
                                  .can_id     = LOADER_DM_CAN_ID,
                                  .rx_id      = LOADER_DM_MST_ID,
                                  .mode       = DmControlMode::VELOCITY,
                              },
                              cfg);
    }
}

void ShootMotors::Tick(float dt) {
    cmd_reader_->Read(cmd_cache_);

    // ---- 摩擦轮 ----
    if (cmd_cache_.friction_mode == FrictionMode::OFF) {
        friction_l_->Disable();
        friction_r_->Disable();
    } else {
        friction_l_->Enable();
        friction_r_->Enable();
        friction_l_->SetRef( FRICTION_DEFAULT_SPEED);
        friction_r_->SetRef(-FRICTION_DEFAULT_SPEED);  // 对转
    }
    friction_l_->Update(dt);
    friction_r_->Update(dt);

    // ---- 拨弹盘 ----
    // sw_l=UP (friction ON) 即使能 DM; sw_l 离开 UP → RESET 自由滑行
    const bool loader_active = (cmd_cache_.friction_mode == FrictionMode::ON);
    if (loader_active && !loader_hw_enabled_) {
        loader_->GetDriver().SendModeCmd(DmModeCmd::MOTOR_MODE);
        loader_hw_enabled_ = true;
    } else if (!loader_active && loader_hw_enabled_) {
        loader_->GetDriver().SendModeCmd(DmModeCmd::RESET_MODE);
        loader_hw_enabled_ = false;
    }

    switch (cmd_cache_.load_mode) {
    case LoaderMode::STOP:
        loader_->Disable();  // 电机已 RESET 失能自由滑行; 软件侧输出也归零
        loader_angle_target_ = loader_->Measure().total_angle;  // 记录当前位置
        break;

    case LoaderMode::REVERSE:
        loader_->Enable();
        // OPEN: 透传速度设定值, 由电机内部速度环闭环
        loader_->SetTarget(loop_mode::OPEN, -LOADER_BURST_SPEED);
        break;

    case LoaderMode::SINGLE:
    case LoaderMode::TRIPLE: {
        loader_->Enable();
        // 仅在进入本模式的边沿设定一次角度目标 (当前位置 + N 发弹丸角度);
        // 每周期重设会随电机转动持续推高目标, 单发变无限连转
        if (cmd_cache_.load_mode != last_load_mode_) {
            float bullets = (cmd_cache_.load_mode == LoaderMode::SINGLE) ? 1.0f : 3.0f;
            loader_angle_target_ = loader_->Measure().total_angle
                                 + bullets * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
        }
        // ANGLE: 角度环输出速度设定值, 下发给电机速度模式
        loader_->SetTarget(loop_mode::ANGLE, loader_angle_target_);
        break;
    }

    case LoaderMode::BURST:
        loader_->Enable();
        // OPEN: 透传速度设定值, 由电机内部速度环闭环
        loader_->SetTarget(loop_mode::OPEN, LOADER_BURST_SPEED);
        break;
    }

    // 热量保护: 剩余热量为 0 则停转, 并丢弃滞留的角度目标,
    // 防止热量恢复后把锁定期间排队的那发补射出去
    if (cmd_cache_.rest_heat == 0 && cmd_cache_.load_mode != LoaderMode::REVERSE) {
        loader_->Disable();
        loader_angle_target_ = loader_->Measure().total_angle;
    }

    last_load_mode_ = cmd_cache_.load_mode;

    loader_->Update(dt);
}
