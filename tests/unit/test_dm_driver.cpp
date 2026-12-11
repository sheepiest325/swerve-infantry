#include <gtest/gtest.h>

#include "can.h"
#include "dm_driver.hpp"
#include "fake_sal_test_api.hpp"

#include <cstdint>
#include <cstring>

// DM 位置速度模式帧格式 (DM-J4310-2EC 手册 P7):
//   帧 ID 0x100 + CAN_ID, 8 字节, D[0..3] = float p_des (rad), D[4..7] = float v_des (rad/s), 低位在前

namespace {

constexpr uint32_t CAN_ID = 0x05;
constexpr uint32_t TX_ID  = 0x105;  // 位置速度模式: 0x100 + CAN_ID

DmDriver& PosVelDriver() {
    static DmDriver drv([] {
        DmDriverConfig cfg{};
        cfg.can_handle = &hcan1;
        cfg.can_id     = CAN_ID;
        cfg.rx_id      = 0x15;
        cfg.mode       = DmControlMode::POSITION_VELOCITY;
        cfg.v_max      = 30.0f;
        return cfg;
    }());
    return drv;
}

// 帧 ID 按手册取值: MIT = CAN_ID, 位置速度 = 0x100 + CAN_ID, 速度 = 0x200 + CAN_ID
TEST(DmFrameId, PerMode) {
    EXPECT_EQ(DmFrameId(DmControlMode::MIT, 0x0A), 0x0Au);
    EXPECT_EQ(DmFrameId(DmControlMode::POSITION_VELOCITY, 0x03), 0x103u);
    EXPECT_EQ(DmFrameId(DmControlMode::VELOCITY, 0x07), 0x207u);
}

const test::CanFrame* LastFrame(uint32_t std_id) {
    for (auto it = test::SentCanFrames().rbegin(); it != test::SentCanFrames().rend(); ++it)
        if (it->std_id == std_id) return &*it;
    return nullptr;
}

TEST(DmDriverPosVel, EnableFrameGoesToPosVelId) {
    test::ResetFakeRecords();
    PosVelDriver();  // 构造即发使能帧 FF..FC
    const auto* f = LastFrame(TX_ID);
    ASSERT_NE(f, nullptr);
    EXPECT_EQ(f->data[7], 0xFC);
}

TEST(DmDriverPosVel, PackFloatsLittleEndian) {
    auto& drv = PosVelDriver();
    test::ResetFakeRecords();
    drv.SetPosVelOutput(1.25f, -3.0f);  // 速度取绝对值
    DmDriver::FlushAll();
    const auto* f = LastFrame(TX_ID);
    ASSERT_NE(f, nullptr);
    float pos = 0, vel = 0;
    std::memcpy(&pos, f->data, 4);
    std::memcpy(&vel, f->data + 4, 4);
    EXPECT_FLOAT_EQ(pos, 1.25f);
    EXPECT_FLOAT_EQ(vel, 3.0f);
}

TEST(DmDriverPosVel, VelocityClampedToVmax) {
    auto& drv = PosVelDriver();
    test::ResetFakeRecords();
    drv.SetPosVelOutput(0.0f, 100.0f);
    DmDriver::FlushAll();
    const auto* f = LastFrame(TX_ID);
    ASSERT_NE(f, nullptr);
    float vel = 0;
    std::memcpy(&vel, f->data + 4, 4);
    EXPECT_FLOAT_EQ(vel, 30.0f);
}

TEST(DmDriverPosVel, SetOutputSendsNothing) {
    // Motor::Update 失能时调 SetOutput(0): 位置速度模式下不能变成"转到 0 rad"
    auto& drv = PosVelDriver();
    test::ResetFakeRecords();
    drv.SetOutput(0.0f);
    DmDriver::FlushAll();
    EXPECT_EQ(LastFrame(TX_ID), nullptr);
}

}  // namespace
