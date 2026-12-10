#pragma once

#include <cstdint>

/// 电机上线保持: 连续在线满 HOLD_TICKS 拍才算可上力。
///
/// 两个真实场景需要它: 首帧反馈到达前 total_angle 为 0 (编码器闭环会甩向错误角度);
/// 掉线恢复的那几拍, 上游目标还没同步到真实反馈。每控制周期调用一次 Update。
class OnlineHold {
public:
    static constexpr uint16_t HOLD_TICKS = 20;  // 1 kHz → 20 ms

    /// @param online 本拍电机是否在线
    /// @return 是否已连续在线满保持期
    bool Update(bool online) {
        if (!online) {
            ticks_ = 0;
        } else if (ticks_ < HOLD_TICKS) {
            ++ticks_;
        }
        return ticks_ >= HOLD_TICKS;
    }

private:
    uint16_t ticks_ = 0;
};
