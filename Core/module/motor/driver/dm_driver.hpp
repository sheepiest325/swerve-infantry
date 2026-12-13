#pragma once

#include "sal_can.h"
#include "motor_measure.hpp"
#include "math.hpp"
#include "mit_codec.hpp"

#include <cstdint>

/// DM 电机参数范围常量
namespace dm_motor {
inline constexpr float P_MIN  = -12.5f;
inline constexpr float P_MAX  =  12.5f;
inline constexpr float V_MIN  = -45.0f;
inline constexpr float V_MAX  =  45.0f;
inline constexpr float T_MIN  = -18.0f;
inline constexpr float T_MAX  =  18.0f;
inline constexpr float KP_MIN =   0.0f;
inline constexpr float KP_MAX = 500.0f;
inline constexpr float KD_MIN =   0.0f;
inline constexpr float KD_MAX =   5.0f;
} // namespace dm_motor

/// DM 电机模式命令
enum class DmModeCmd : uint8_t {
    MOTOR_MODE    = 0xFC,   // 使能，响应控制指令
    RESET_MODE    = 0xFD,   // 停止
    ZERO_POSITION = 0xFE,   // 将当前位置设为编码器零位
    CLEAR_ERROR   = 0xFB,   // 清除电机过热错误
};

/// DM 电机控制模式（在达妙上位机中选定，决定 CAN 数据帧格式）
enum class DmControlMode : uint8_t {
    MIT,       // MIT 五参数 (pos/vel/kp/kd/torque)，SetOutput 输入为力矩 N·m
    VELOCITY,  // 速度模式，4 字节 float 速度帧，SetOutput 输入为 deg/s（内部转 rad/s）
    // 位置速度模式 (DM-J4310-2EC 手册 P7): 帧 ID 0x100+CAN_ID, 8 字节 = float p_des (rad)
    // + float v_des (rad/s), 均低位在前; v_des 为梯形加减速匀速段速度。
    // 只能用 SetPosVelOutput 下发; SetOutput 在此模式下不发帧 (0 会被当成绝对位置)
    POSITION_VELOCITY,
};

/// 控制帧与使能/失能/零位/清错帧的发送 ID (两者相同)。
/// DM-J4310-2EC 手册 P7/P8: MIT = CAN_ID, 位置速度 = 0x100 + CAN_ID, 速度 = 0x200 + CAN_ID;
/// 使能类帧与该模式控制帧同 ID 见达妙调试助手说明书
inline constexpr uint32_t DmFrameId(DmControlMode mode, uint32_t can_id) {
    switch (mode) {
    case DmControlMode::POSITION_VELOCITY: return 0x100 + can_id;
    case DmControlMode::VELOCITY:          return 0x200 + can_id;
    case DmControlMode::MIT:
    default:                               return can_id;
    }
}

/// DM 电机 MIT 协议反馈（原始 float 值）
struct DmFeedback {
    float position = 0;   // rad
    float velocity = 0;   // rad/s
    float torque   = 0;   // N·m
    float t_mos    = 0;   // MOS 温度 (°C)
    float t_rotor  = 0;   // 转子温度 (°C)
};

/// DM 电机驱动配置
struct DmDriverConfig {
    CAN_HandleTypeDef* can_handle = nullptr;
    uint32_t can_id = 0;       // 达妙上位机设的 CAN_ID; 发送帧 ID 由驱动按 mode 推出, 见 DmFrameId
    uint32_t rx_id = 0;        // 反馈帧 ID = 达妙上位机设的 Master ID (MST_ID)
    DmControlMode mode = DmControlMode::MIT;  // 必须与达妙上位机里选的控制模式一致
    bool enable_on_init = true; // 构造时是否发使能帧; false 时直到 SendModeCmd(MOTOR_MODE) 才使能, MaintainAll 也不会自动使能
    bool zero_on_init = false; // 构造时是否发送零位命令(写 Flash, 仅需绝对零位的场景开启)

    // MIT 映射范围 (对称 ±max), 必须与达妙上位机中该电机的 PMAX/VMAX/TMAX 一致,
    // 否则下发力矩被缩放、反馈角度/速度解码错误
    float p_max = dm_motor::P_MAX;  // rad
    float v_max = dm_motor::V_MAX;  // rad/s
    float t_max = dm_motor::T_MAX;  // N·m
};

/// DM (达妙) 电机驱动（MIT / 速度模式，单电机独立发送）
///
/// 负责:
///   - MIT / 速度模式帧编解码
///   - 接收 CAN 反馈并解析 position/velocity/torque/温度
///   - MIT 模式: SetOutput 为纯力矩, SetMitOutput 为全五参数
///   - 速度模式: SetOutput 为速度设定值 (deg/s, 电机内部闭环)
///   - 位置速度模式: SetPosVelOutput 为绝对位置 + 限速 (电机内部三环)
///   - 静态 FlushAll() 逐一发送所有已注册实例的控制帧
///
/// 反馈到 MotorMeasure 的映射:
///   total_angle ← 多圈累加后的 position × RAD_2_DEGREE (deg)
///       (MIT 反馈 position 限幅 ±p_max, 连续旋转会回绕; 驱动内部跨零累加,
///        拨弹盘等多圈定位场景依赖此累加值)
///   speed_aps   ← velocity × RAD_2_DEGREE (deg/s)
///   ecd 相关字段不使用（MIT 电机无原始编码器值）
///   原始 float 数据(瞬时, 未累加)通过 DmMeasure() 获取
class DmDriver {
public:
    static constexpr uint8_t MAX_MOTORS        = 4;
    static constexpr uint16_t OFFLINE_THRESHOLD = 100;

    explicit DmDriver(const DmDriverConfig& cfg);

    /// 设置控制输出。
    /// MIT 模式: 入参为力矩 N·m（纯力矩，Kp=Kd=pos=vel=0）。
    /// 速度模式: 入参为速度 deg/s（与 CascadePid 速度单位一致，内部转 rad/s）。
    /// 位置速度模式: 不发帧 (Motor::Update 失能时会调 SetOutput(0), 不能变成"转到 0 rad")。
    void SetOutput(float output);

    /// 全 MIT 五参数控制
    void SetMitOutput(float pos, float vel, float kp, float kd, float torque);

    /// 位置速度模式控制 (仅 POSITION_VELOCITY 模式有效, 其他模式调用无效果)
    /// @param pos_rad   目标输出轴绝对位置 (rad, 与反馈 position 同一零点)
    /// @param vel_rad_s 运动过程最大速度 (rad/s, 取绝对值后限幅到 v_max)
    void SetPosVelOutput(float pos_rad, float vel_rad_s);

    /// 获取电机反馈（MotorMeasure 格式，角度/速度已转换为 deg）
    const MotorMeasure& Measure() const { return measure_; }

    /// 获取 MIT 原始反馈（float，rad/rad·s/N·m）
    const DmFeedback& DmMeasure() const { return dm_fb_; }

    /// 离线检测：每次控制循环调用
    // 饱和计数: uint16_t 回绕到 0 会让离线电机被周期性误判在线
    void TickOffline() {
        if (online_cnt_ < OFFLINE_THRESHOLD)
            online_cnt_++;
    }

    /// 是否在线
    bool IsOnline() const { return online_cnt_ < OFFLINE_THRESHOLD; }

    /// 发送模式命令（使能/停止/零位/清错）
    void SendModeCmd(DmModeCmd cmd);

    /// 反馈帧 D[0] 高 4 位的状态/故障码 (0/1=正常, 8~E=故障, 见手册)
    uint8_t State() const { return last_state_; }
    bool IsFaulted() const { return last_state_ >= 0x8; }

    /// 自动维护使能: 离线→上线边沿、故障态时重发使能(必要时先清错)。
    /// 每控制周期调用一次; 不会触碰正常运行的电机, 避免抖动。
    /// DM 在通讯丢失/过温/过流后会退出使能且不自恢复, 靠此恢复。
    static void MaintainAll();

    /// 批量发送所有已注册实例的控制帧
    static void FlushAll();

private:
    /// CAN 反馈解码 (ISR context)
    void DecodeFeedback(const uint8_t* data);

    MotorMeasure measure_{};
    DmFeedback dm_fb_{};
    sal::CanInstance* can_ = nullptr;
    DmControlMode mode_ = DmControlMode::MIT;
    float p_max_ = dm_motor::P_MAX;
    float v_max_ = dm_motor::V_MAX;
    float t_max_ = dm_motor::T_MAX;
    uint32_t frame_id_ = 0;      // 控制帧与使能/零位帧的发送 ID, 见 DmFrameId
    uint8_t tx_len_ = 8;         // 控制帧 DLC (MIT/位置速度=8, 速度模式=4)
    uint8_t tx_buf_[8] = {};
    bool tx_pending_ = false;
    uint16_t online_cnt_ = OFFLINE_THRESHOLD;

    // 多圈角度累加状态（仅在 DecodeFeedback / ISR 中写）
    float last_raw_pos_ = 0;   // 上次反馈的瞬时 position (rad)
    float pos_accum_    = 0;    // 累计回绕补偿 (rad)
    bool  pos_init_     = false; // 首帧标志, 避免初始假跳变

    // 使能维护状态
    uint8_t last_state_       = 0;      // 反馈 D[0] 高 4 位状态/故障码
    bool    reenable_pending_ = false;  // 离线→上线边沿置位 (ISR 置, MaintainAll 消费)
    uint16_t fault_retry_cnt_ = 0;      // 故障态重使能节流计数
    uint16_t offline_retry_cnt_ = 0;   // 离线态重使能节流计数
    bool    want_enable_      = false;  // 使能意图: MOTOR_MODE→true, RESET_MODE→false;
                                        // 为 false 时 MaintainAll 不自动重使能(尊重主动失能)

    // ---- 静态实例注册 ----
    static DmDriver* instances_[MAX_MOTORS];
    static uint8_t instance_count_;
};
