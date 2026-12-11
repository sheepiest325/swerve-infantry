#pragma once

#include "motor_measure.hpp"

#include <cstdint>
#include <type_traits>

/// 编译期检查 Driver 接口
template <typename D>
constexpr bool CheckDriverInterface() {
    // Driver 必须有: SetOutput(float), Measure(), IsOnline(), TickOffline()
    static_assert(std::is_same_v<
        decltype(std::declval<D>().SetOutput(0.0f)), void>,
        "Driver must have void SetOutput(float)");
    static_assert(std::is_same_v<
        decltype(std::declval<const D>().Measure()), const MotorMeasure&>,
        "Driver must have const MotorMeasure& Measure() const");
    static_assert(std::is_same_v<
        decltype(std::declval<const D>().IsOnline()), bool>,
        "Driver must have bool IsOnline() const");
    static_assert(std::is_same_v<
        decltype(std::declval<D>().TickOffline()), void>,
        "Driver must have void TickOffline()");
    return true;
}

/// 编译期检查 Controller 接口
template <typename C>
constexpr bool CheckControllerInterface() {
    static_assert(std::is_default_constructible_v<C>,
        "Controller must be default-constructible");
    // Controller 必须有: float Compute(const Ref&, const MotorMeasure&, float)
    static_assert(std::is_same_v<
        decltype(std::declval<C>().Compute(
            std::declval<const typename C::Ref&>(),
            std::declval<const MotorMeasure&>(), 0.0f)), float>,
        "Controller must have float Compute(const Ref&, const MotorMeasure&, float)");
    // Motor 在开始出力的那一拍调用, 清掉积分等历史状态
    static_assert(std::is_same_v<decltype(std::declval<C>().Reset()), void>,
        "Controller must have void Reset()");
    return true;
}

/// Motor 模板：组合 Driver（CAN 协议编解码）与 Controller（PID 算法）
///
/// 零虚函数设计，编译器可完全内联 Controller 部分。
///
/// 出力条件: Enable() 且电机连续在线满 ONLINE_HOLD_TICKS 拍; 不满足时输出 0。
/// 开始出力的那一拍 (使能边沿或掉线恢复) 调 Controller::Reset() 清历史状态,
/// 从当前反馈接管, 不带着残留积分突跳。
///
/// 每控制周期只调一次 Update, 或一次 ComputeOutput + ApplyOutput: 在线计数按调用次数累加。
///
/// 使用方式:
///   Motor<DjiDriver, CascadePid> m3508(dji_cfg, cascade_cfg);
///   m3508.SetRef(1000.0f);
///   m3508.Update(dt);           // 一步完成: Compute + Apply
///   DjiDriver::FlushAll();       // 批量发送
///
/// 两阶段 API（功率控制场景）:
///   float out = m3508.ComputeOutput(dt);  // 算 PID，不发
///   out *= power_scale;                    // 功率缩放
///   m3508.ApplyOutput(out);               // 写入 Driver
///   DjiDriver::FlushAll();
template <typename Driver, typename Controller>
class Motor {
    static_assert(CheckDriverInterface<Driver>());
    static_assert(CheckControllerInterface<Controller>());

public:
    using Ref = typename Controller::Ref;

    /// 连续在线满这么多拍才出力 (motor_task 1 kHz 下为 20 ms)。
    /// 首帧反馈到达前 total_angle 为 0, 角度闭环会甩向错误位置;
    /// 掉线恢复的头几拍, 上游目标还没跟上真实反馈
    static constexpr uint16_t ONLINE_HOLD_TICKS = 20;

    /// 构造：分别传入 Driver 和 Controller 的配置
    template <typename DriverCfg, typename ControllerCfg>
    Motor(const DriverCfg& drv_cfg, const ControllerCfg& ctrl_cfg)
        : driver_(drv_cfg), controller_(ctrl_cfg) {}

    /// 仅 Driver 配置（Controller 使用默认构造，如 MitPassthrough）
    template <typename DriverCfg>
    explicit Motor(const DriverCfg& drv_cfg)
        : driver_(drv_cfg) {}

    // ---- 设定值 ----
    /// 设置目标值 + 环路模式（显式声明意图，防止模式/值错配）
    /// 仅当 Controller 支持 SetLoopMode 时可用（如 CascadePid）
    void SetTarget(uint8_t mode, const Ref& ref) {
        controller_.SetLoopMode(mode);
        ref_ = ref;
    }
    /// 设置目标值（不切换模式，适用于模式固定的电机）
    void SetRef(const Ref& ref) { ref_ = ref; }
    const Ref& GetRef() const { return ref_; }

    // ---- 使能/失能 ----
    void Enable() { enabled_ = true; }
    void Disable() { enabled_ = false; }
    bool IsEnabled() const { return enabled_; }

    // ---- 状态查询 ----
    bool IsOnline() const { return driver_.IsOnline(); }
    /// 最近一次 Update / ComputeOutput 时是否在出力 (使能且在线满保持期)
    bool IsActive() const { return active_; }
    const MotorMeasure& Measure() const { return driver_.Measure(); }

    // ---- 一步更新 ----
    /// Update = ComputeOutput + ApplyOutput
    void Update(float dt) { ApplyOutput(ComputeOutput(dt)); }

    // ---- 两阶段 API（支持功率控制） ----
    /// 推进在线计数并计算 PID 输出，但不写入 Driver; 不出力时返回 0
    float ComputeOutput(float dt) {
        driver_.TickOffline();
        if (!driver_.IsOnline())
            online_ticks_ = 0;
        else if (online_ticks_ < ONLINE_HOLD_TICKS)
            ++online_ticks_;

        const bool active = enabled_ && online_ticks_ >= ONLINE_HOLD_TICKS;
        if (active && !active_)
            controller_.Reset();
        active_ = active;

        if (!active_)
            return 0;
        return controller_.Compute(ref_, driver_.Measure(), dt);
    }

    /// 将输出写入 Driver（可能经过功率缩放后）; 不出力时写 0
    void ApplyOutput(float output) { driver_.SetOutput(active_ ? output : 0); }

    // ---- 底层访问 ----
    Driver& GetDriver() { return driver_; }
    const Driver& GetDriver() const { return driver_; }
    Controller& GetController() { return controller_; }
    const Controller& GetController() const { return controller_; }

private:
    Driver driver_;
    Controller controller_{};
    Ref ref_{};
    bool enabled_ = false;
    bool active_ = false;
    uint16_t online_ticks_ = 0;
};
