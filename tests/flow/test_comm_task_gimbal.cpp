#include <gtest/gtest.h>

#include "TaskManager.hpp"
#include "can.h"
#include "comm_task.hpp"
#include "daemon_task.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"
#include "fake_sal_test_api.hpp"

#include <cstdint>
#include <cstring>

// GIMBAL_BOARD 构建 (CMake 注入): comm_task 把 chassis_cmd_topic 发给底盘板,
// 底盘板发来的 Chassis2GimbalData 发布到 board_comm_topic
#if !defined(GIMBAL_BOARD)
#error "test_comm_task_gimbal must be built with -DGIMBAL_BOARD"
#endif

namespace {

// flow 测试约束: 单二进制单次 init, 用例按声明顺序执行

// CanComm 按 8 字节切片, 帧 ID 从基础 ID 起连续
constexpr int kToChassisFrames   = (sizeof(Gimbal2ChassisData) + 7) / 8;
constexpr int kFromChassisFrames = (sizeof(Chassis2GimbalData) + 7) / 8;

TopicReader<Chassis2GimbalData>* board_out = nullptr;

void StepComm()   { test::StepTask("comm"); }
void StepDaemon() { test::StepTask("daemon"); }

// fake CAN 发送记录里每个切片 ID 取最近一帧, 拼回 Gimbal2ChassisData
Gimbal2ChassisData LastSentToChassis() {
    uint8_t raw[kToChassisFrames * 8] = {};
    bool found[kToChassisFrames] = {};
    for (auto it = test::SentCanFrames().rbegin();
         it != test::SentCanFrames().rend(); ++it) {
        if (it->handle != &COMM_CAN_HANDLE) continue;
        if (it->std_id < COMM_BASE_TX_ID || it->std_id >= COMM_BASE_TX_ID + kToChassisFrames) continue;
        const int i = static_cast<int>(it->std_id - COMM_BASE_TX_ID);
        if (found[i]) continue;
        std::memcpy(raw + i * 8, it->data, 8);
        found[i] = true;
    }
    for (int i = 0; i < kToChassisFrames; ++i)
        if (!found[i]) ADD_FAILURE() << "no frame std_id=0x" << std::hex << COMM_BASE_TX_ID + i;
    Gimbal2ChassisData d{};
    std::memcpy(&d, raw, sizeof(d));
    return d;
}

// 底盘板发来切片 [first, last)
void InjectChassisFrames(const Chassis2GimbalData& d, int first, int last) {
    uint8_t raw[kFromChassisFrames * 8] = {};
    std::memcpy(raw, &d, sizeof(d));
    for (int i = first; i < last; ++i) {
        uint8_t frame[8];
        std::memcpy(frame, raw + i * 8, 8);
        test::InjectCanRx(&COMM_CAN_HANDLE, COMM_BASE_RX_ID + i, frame);
    }
}

Chassis2GimbalData RefereeSample() {
    Chassis2GimbalData d{};
    d.buffer_energy         = 42;
    d.shooter_17mm_heat     = 100;
    d.shooter_heat_limit    = 240;
    d.shooter_cooling_value = 40;
    d.robot_id              = 103;
    d.bullet_speed          = 15.5f;
    d.sentry_info           = 0xDEADBEEF;
    d.sentry_info_2         = 7;
    d.referee_online        = 1;
    return d;
}

TEST(GimbalComm, StartRegisters) {
    board_out = board_comm_topic.Subscribe();
    ASSERT_NE(board_out, nullptr);
    CommTaskStart();
    DaemonTaskStart();
    for (const char* name : {"comm", "daemon"}) {
        bool found = false;
        for (auto& t : test::TaskRegistry()) found |= (t.name == name);
        ASSERT_TRUE(found) << name;
        test::RunTaskInit(name);
    }
    EXPECT_FALSE(CommIsOnline());
}

TEST(GimbalComm, ChassisCmdSentToChassisBoard) {
    ChassisCmdData c{};
    c.mode             = ChassisMode::FOLLOW_GIMBAL_YAW;
    c.vx               = 1.5f;
    c.vy               = -0.25f;
    c.small_yaw_rel    = -30.0f;
    c.small_yaw_online = true;
    chassis_cmd_topic.Publish(c);

    test::ResetFakeRecords();
    StepComm();
    EXPECT_EQ(test::SentCanFrames().size(), static_cast<size_t>(kToChassisFrames));
    const Gimbal2ChassisData tx = LastSentToChassis();
    EXPECT_EQ(tx.chassis_mode, ChassisMode::FOLLOW_GIMBAL_YAW);
    EXPECT_FLOAT_EQ(tx.vx, 1.5f);
    EXPECT_FLOAT_EQ(tx.vy, -0.25f);
    EXPECT_FLOAT_EQ(tx.small_yaw_rel, -30.0f);
    EXPECT_EQ(tx.small_yaw_online, 1);
}

TEST(GimbalComm, NoNewCmdResendsLast) {
    // 本拍 chassis_cmd_topic 无新数据: 发送缓冲是 static, 重发上一次的内容
    test::ResetFakeRecords();
    StepComm();
    const Gimbal2ChassisData tx = LastSentToChassis();
    EXPECT_EQ(tx.chassis_mode, ChassisMode::FOLLOW_GIMBAL_YAW);
    EXPECT_FLOAT_EQ(tx.vx, 1.5f);
}

TEST(GimbalComm, SmallYawOfflineSentAsZero) {
    ChassisCmdData c{};
    c.mode             = ChassisMode::NO_FOLLOW;
    c.small_yaw_online = false;
    chassis_cmd_topic.Publish(c);
    test::ResetFakeRecords();
    StepComm();
    const Gimbal2ChassisData tx = LastSentToChassis();
    EXPECT_EQ(tx.chassis_mode, ChassisMode::NO_FOLLOW);
    EXPECT_EQ(tx.small_yaw_online, 0);
}

TEST(GimbalComm, ChassisFramesPublishBoardComm) {
    const Chassis2GimbalData d = RefereeSample();
    InjectChassisFrames(d, 0, kFromChassisFrames);
    StepComm();
    Chassis2GimbalData got{};
    ASSERT_TRUE(board_out->Read(got));
    // 整组字节原样到达. 结构体是 pack(1), EXPECT_EQ 按引用接收参数, 逐字段比较会绑定未对齐地址 (UBSan 报错)
    EXPECT_EQ(std::memcmp(&got, &d, sizeof(d)), 0);

    // 双板通信在线要等 daemon 跑一拍
    EXPECT_FALSE(CommIsOnline());
    StepDaemon();
    EXPECT_TRUE(CommIsOnline());
}

TEST(GimbalComm, IncompleteFrameSetKeepsPreviousSnapshot) {
    Chassis2GimbalData d = RefereeSample();
    d.buffer_energy = 7;
    // 最后一片没到: CanComm 不提交, comm_task 发布的仍是上一组完整数据
    InjectChassisFrames(d, 0, kFromChassisFrames - 1);
    StepComm();
    EXPECT_EQ(static_cast<int>(board_out->Latest().buffer_energy), 42);

    InjectChassisFrames(d, kFromChassisFrames - 1, kFromChassisFrames);
    StepComm();
    EXPECT_EQ(static_cast<int>(board_out->Latest().buffer_energy), 7);
}

}  // namespace
