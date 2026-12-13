#include <gtest/gtest.h>

#include "motor.hpp"

namespace {

// 假驱动: 在线与否由测试直接设定, 记录最近一次输出
struct FakeDriverConfig {};
class FakeDriver {
public:
    explicit FakeDriver(const FakeDriverConfig&) {}
    void SetOutput(float out) { last_output = out; }
    const MotorMeasure& Measure() const { return measure_; }
    bool IsOnline() const { return online; }
    void TickOffline() {}

    bool online = false;
    float last_output = -1.0f;  // -1 = 从未写过

private:
    MotorMeasure measure_{};
};

// 假控制器: 输出 = ref, 记录 Reset 次数
struct FakeControllerConfig {};
class FakeController {
public:
    using Ref = float;
    FakeController() = default;
    explicit FakeController(const FakeControllerConfig&) {}
    float Compute(const float& ref, const MotorMeasure&, float) { return ref; }
    void Reset() { ++resets; }

    int resets = 0;
};

using M = Motor<FakeDriver, FakeController>;
constexpr int HOLD = M::ONLINE_HOLD_TICKS;

M MakeMotor() { return M(FakeDriverConfig{}, FakeControllerConfig{}); }

TEST(Motor, NoOutputUntilOnlineForHoldTicks) {
    M m = MakeMotor();
    m.Enable();
    m.SetRef(1.0f);
    m.GetDriver().online = true;
    for (int i = 0; i < HOLD - 1; ++i) {
        m.Update(0.001f);
        EXPECT_FLOAT_EQ(m.GetDriver().last_output, 0.0f) << "tick " << i;
        EXPECT_FALSE(m.IsActive());
    }
    m.Update(0.001f);
    EXPECT_FLOAT_EQ(m.GetDriver().last_output, 1.0f);
    EXPECT_TRUE(m.IsActive());
}

TEST(Motor, HoldCountsWhileDisabled) {
    // 失能期间也在计数: 已在线满保持期的电机一使能当拍就出力
    M m = MakeMotor();
    m.SetRef(1.0f);
    m.GetDriver().online = true;
    for (int i = 0; i < HOLD; ++i) m.Update(0.001f);
    EXPECT_FLOAT_EQ(m.GetDriver().last_output, 0.0f);
    m.Enable();
    m.Update(0.001f);
    EXPECT_FLOAT_EQ(m.GetDriver().last_output, 1.0f);
}

TEST(Motor, ResetOnceOnEnableEdge) {
    M m = MakeMotor();
    m.GetDriver().online = true;
    for (int i = 0; i < HOLD; ++i) m.Update(0.001f);
    EXPECT_EQ(m.GetController().resets, 0);
    m.Enable();
    m.Update(0.001f);
    m.Update(0.001f);
    EXPECT_EQ(m.GetController().resets, 1);
    m.Disable();
    m.Update(0.001f);
    m.Enable();
    m.Update(0.001f);
    EXPECT_EQ(m.GetController().resets, 2);
}

TEST(Motor, OfflineStopsAndRecoveryResetsAfterHold) {
    M m = MakeMotor();
    m.Enable();
    m.SetRef(1.0f);
    m.GetDriver().online = true;
    for (int i = 0; i < HOLD; ++i) m.Update(0.001f);
    ASSERT_TRUE(m.IsActive());
    ASSERT_EQ(m.GetController().resets, 1);

    m.GetDriver().online = false;
    m.Update(0.001f);
    EXPECT_FALSE(m.IsActive());
    EXPECT_FLOAT_EQ(m.GetDriver().last_output, 0.0f);

    // 恢复在线: 保持期内不出力, 满保持期那拍清状态并出力
    m.GetDriver().online = true;
    for (int i = 0; i < HOLD - 1; ++i) m.Update(0.001f);
    EXPECT_FALSE(m.IsActive());
    EXPECT_EQ(m.GetController().resets, 1);
    m.Update(0.001f);
    EXPECT_TRUE(m.IsActive());
    EXPECT_EQ(m.GetController().resets, 2);
    EXPECT_FLOAT_EQ(m.GetDriver().last_output, 1.0f);
}

TEST(Motor, ApplyOutputWritesZeroWhenInactive) {
    // 两阶段 API: 不出力时 ApplyOutput 忽略传入值 (例如外部乘了方向系数)
    M m = MakeMotor();
    m.Enable();
    m.GetDriver().online = true;
    const float out = m.ComputeOutput(0.001f);
    EXPECT_FLOAT_EQ(out, 0.0f);
    m.ApplyOutput(5.0f);
    EXPECT_FLOAT_EQ(m.GetDriver().last_output, 0.0f);
}

}  // namespace
