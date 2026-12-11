#include "dm_driver.hpp"

#include <cmath>
#include <cstring>

// ---- 静态成员定义 ----
DmDriver* DmDriver::instances_[MAX_MOTORS]{};
uint8_t DmDriver::instance_count_ = 0;

// ---- 构造函数 ----
DmDriver::DmDriver(const DmDriverConfig& cfg)
    : mode_(cfg.mode),
      p_max_(cfg.p_max),
      v_max_(cfg.v_max),
      t_max_(cfg.t_max),
      frame_id_(DmFrameId(cfg.mode, cfg.can_id)),
      tx_len_(cfg.mode == DmControlMode::VELOCITY ? 4 : 8) {
    // 创建 SAL CAN 实例
    sal::CanInstance::CanConfig can_cfg{};
    can_cfg.handle = cfg.can_handle;
    can_cfg.tx_id = frame_id_;
    can_cfg.rx_id = cfg.rx_id;
    can_cfg.rx_cbk = [this](uint8_t /*len*/) {
        // can_ 在 new 返回后才赋值, 回调在构造期间即已注册, 防窗口期空指针
        if (can_ != nullptr)
            DecodeFeedback(can_->RxData());
    };

    can_ = new sal::CanInstance(can_cfg);

    // 注册到静态实例列表
    if (instance_count_ < MAX_MOTORS) {
        instances_[instance_count_++] = this;
    }

    // 使能电机
    SendModeCmd(DmModeCmd::MOTOR_MODE);
    // 仅在需要绝对零位时校准 (写 Flash, 默认关闭)
    if (cfg.zero_on_init)
        SendModeCmd(DmModeCmd::ZERO_POSITION);
}

// ---- 控制输出（按模式分派） ----
void DmDriver::SetOutput(float output) {
    if (mode_ == DmControlMode::VELOCITY) {
        // 入参 deg/s → rad/s, 限幅后打包 4 字节 float 速度帧 (小端, STM32 原生)
        float vel = math::ClampAbs(output * math::DEGREE_2_RAD, v_max_);
        std::memcpy(tx_buf_, &vel, sizeof(float));
        tx_buf_[4] = tx_buf_[5] = tx_buf_[6] = tx_buf_[7] = 0;
        tx_pending_ = true;
    } else if (mode_ == DmControlMode::MIT) {
        // MIT: 纯力矩 (Kp=Kd=pos=vel=0)
        SetMitOutput(0, 0, 0, 0, output);
    }
    // POSITION_VELOCITY: 无"零输出"可言, 只接受 SetPosVelOutput
}

// ---- 位置速度模式 ----
// 参数名带单位, 顺序与手册帧格式一致 (p_des, v_des)
void DmDriver::SetPosVelOutput(float pos_rad, float vel_rad_s) {  // NOLINT(bugprone-easily-swappable-parameters)
    if (mode_ != DmControlMode::POSITION_VELOCITY)
        return;
    const float vel = math::ClampAbs(std::fabs(vel_rad_s), v_max_);
    // 手册 P7: D[0..3] = p_des, D[4..7] = v_des, float 低位在前 (STM32 小端原生布局)
    std::memcpy(tx_buf_, &pos_rad, sizeof(float));
    std::memcpy(tx_buf_ + 4, &vel, sizeof(float));
    tx_pending_ = true;
}

// ---- 全 MIT 五参数控制 ----
void DmDriver::SetMitOutput(float pos, float vel,
                             float kp, float kd, float torque) {
    using namespace dm_motor;
    using namespace mit_codec;

    torque = math::ClampAbs(torque, t_max_);
    pos    = math::ClampAbs(pos,    p_max_);
    vel    = math::ClampAbs(vel,    v_max_);
    kp     = math::Clamp(kp,    KP_MIN, KP_MAX);
    kd     = math::Clamp(kd,    KD_MIN, KD_MAX);

    PackMitFrame(tx_buf_,
                 FloatToUint(pos, -p_max_, p_max_, 16),
                 FloatToUint(vel, -v_max_, v_max_, 12),
                 FloatToUint(kp,  KP_MIN, KP_MAX, 12),
                 FloatToUint(kd,  KD_MIN, KD_MAX, 12),
                 FloatToUint(torque, -t_max_, t_max_, 12));
    tx_pending_ = true;
}

// ---- 模式命令 ----
void DmDriver::SendModeCmd(DmModeCmd cmd) {
    // 记录使能意图, 供 MaintainAll 门控自动重使能
    if (cmd == DmModeCmd::MOTOR_MODE)
        want_enable_ = true;
    else if (cmd == DmModeCmd::RESET_MODE)
        want_enable_ = false;

    sal::CanMsg msg{};
    mit_codec::PackModeFrame(msg.data, static_cast<uint8_t>(cmd));
    msg.len = 8;           // 特殊帧固定 8 字节
    msg.std_id = frame_id_;
    can_->CanTransmit(msg);
}

// ---- 使能维护 ----
void DmDriver::MaintainAll() {
    // 故障态重试节流 (1kHz 下约 200ms 一次), 避免刷屏
    constexpr uint16_t FAULT_RETRY_PERIOD = 200;
    // 离线态重发使能周期 (1kHz 下约 100ms), 防止使能帧丢失后永远无法使能
    constexpr uint16_t OFFLINE_RETRY_PERIOD = 100;

    for (uint8_t i = 0; i < instance_count_; ++i) {
        auto* drv = instances_[i];

        // 应用层主动失能(如拨盘 STOP 自由滑行): 不自动重使能, 清维护状态
        if (!drv->want_enable_) {
            drv->reenable_pending_ = false;
            drv->fault_retry_cnt_ = 0;
            drv->offline_retry_cnt_ = 0;
            continue;
        }

        // 离线→上线边沿: 重发一次使能
        if (drv->reenable_pending_) {
            drv->reenable_pending_ = false;
            drv->offline_retry_cnt_ = 0;
            drv->SendModeCmd(DmModeCmd::MOTOR_MODE);
        }

        // 持续离线且想使能: 周期性重发使能帧, 防止首帧丢失/电机晚上电
        if (!drv->IsOnline()) {
            if (++drv->offline_retry_cnt_ >= OFFLINE_RETRY_PERIOD) {
                drv->offline_retry_cnt_ = 0;
                drv->SendModeCmd(DmModeCmd::MOTOR_MODE);
            }
            continue;
        }

        // 故障态(过温/过流/过压/过载等): 节流清错 + 重使能
        if (drv->IsFaulted()) {
            if (++drv->fault_retry_cnt_ >= FAULT_RETRY_PERIOD) {
                drv->fault_retry_cnt_ = 0;
                drv->SendModeCmd(DmModeCmd::CLEAR_ERROR);
                drv->SendModeCmd(DmModeCmd::MOTOR_MODE);
            }
        } else {
            drv->fault_retry_cnt_ = 0;
        }
    }
}

// ---- 批量发送 ----
void DmDriver::FlushAll() {
    for (uint8_t i = 0; i < instance_count_; ++i) {
        auto* drv = instances_[i];
        if (!drv->tx_pending_)
            continue;

        sal::CanMsg msg{};
        std::memcpy(msg.data, drv->tx_buf_, 8);
        msg.len = drv->tx_len_;  // MIT=8, 速度模式=4 (手册规定速度帧仅 4 字节)
        drv->can_->CanTransmit(msg);
        drv->tx_pending_ = false;

        // 清空缓冲区，防止失联后发送旧指令
        std::memset(drv->tx_buf_, 0, 8);
    }
}

// ---- CAN 反馈解码 (ISR context) ----
void DmDriver::DecodeFeedback(const uint8_t* data) {
    using namespace mit_codec;

    // 离线→上线边沿: 标记需重发使能 (通讯恢复/电机上电晚于主控时自愈)
    if (online_cnt_ >= OFFLINE_THRESHOLD)
        reenable_pending_ = true;
    online_cnt_ = 0;

    // D[0] 高 4 位 = 状态/故障码 (手册 P6: ID|ERR<<4)
    last_state_ = data[0] >> 4;

    auto& fb = dm_fb_;
    fb.position = UintToFloat(
        (static_cast<uint16_t>(data[1]) << 8) | data[2],
        -p_max_, p_max_, 16);

    // 多圈累加: position 限幅在 ±p_max, 连续旋转会从 +p_max 回绕到 -p_max,
    // 检测跨越回绕点(跳变 > 半个量程)并补偿, 得到真实多圈角度
    const float SPAN = 2.0f * p_max_;
    if (!pos_init_) {
        last_raw_pos_ = fb.position;
        pos_init_ = true;
    }
    float d = fb.position - last_raw_pos_;
    if (d < -SPAN * 0.5f)
        pos_accum_ += SPAN;
    else if (d > SPAN * 0.5f)
        pos_accum_ -= SPAN;
    last_raw_pos_ = fb.position;

    fb.velocity = UintToFloat(
        (static_cast<uint16_t>(data[3]) << 4) | (data[4] >> 4),
        -v_max_, v_max_, 12);

    fb.torque = UintToFloat(
        (static_cast<uint16_t>(data[4] & 0x0F) << 8) | data[5],
        -t_max_, t_max_, 12);

    fb.t_mos   = static_cast<float>(data[6]);
    fb.t_rotor = static_cast<float>(data[7]);

    // 映射到 MotorMeasure（角度/速度转为 deg 单位, total_angle 为多圈累加值）
    auto& m = measure_;
    m.total_angle = (fb.position + pos_accum_) * math::RAD_2_DEGREE;
    m.speed_aps   = fb.velocity * math::RAD_2_DEGREE;
}
