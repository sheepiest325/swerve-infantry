#include <gtest/gtest.h>

#include "TaskManager.hpp"
#include "can.h"
#include "usart.h"
#include "comm_task.hpp"
#include "daemon_task.hpp"
#include "motor_task.hpp"
#include "referee_task.hpp"
#include "referee_protocol.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"
#include "motor.hpp"
#include "dji_driver.hpp"
#include "cascade_pid.hpp"
#include "sal_dwt.h"
#include "fake_sal_test_api.hpp"

#include <cstdint>
#include <cstring>
#include <vector>

// CHASSIS_BOARD 构建 (CMake 注入): motor_task 跑底盘 + 大 Yaw, chassis_cmd_topic 由 comm_task
// 把云台板发来的 Gimbal2ChassisData 还原后发布; 裁判系统走真 referee_task + fake 串口
#if !defined(CHASSIS_BOARD)
#error "test_topic_wiring_chassis must be built with -DCHASSIS_BOARD"
#endif

namespace {

// flow 测试约束: 单二进制单次 init, 用例按声明顺序执行.
// 时间推进: comm_task / daemon_task 各 10 ms 一拍, 测试按需手动交替步进

// CanComm 按 8 字节切片, 帧 ID 从基础 ID 起连续
constexpr int kFromGimbalFrames = (sizeof(Gimbal2ChassisData) + 7) / 8;
constexpr int kToGimbalFrames   = (sizeof(Chassis2GimbalData) + 7) / 8;

constexpr int kCommTimeoutTicks    = COMM_TIMEOUT_TICKS;
constexpr int kRefereeTimeoutTicks = REFEREE_TIMEOUT_TICKS;

// 电机连续在线满这么多拍才出力
constexpr int kHoldTicks = Motor<DjiDriver, CascadePid>::ONLINE_HOLD_TICKS;

TopicReader<ChassisCmdData>* cmd_out = nullptr;

ChassisCmdData Cmd() { return cmd_out->Latest(); }

void StepComm()   { test::StepTask("comm"); }
void StepDaemon() { test::StepTask("daemon"); }

// 云台板发来一整组切片
void InjectGimbalFrames(const Gimbal2ChassisData& d) {
    uint8_t raw[kFromGimbalFrames * 8] = {};
    std::memcpy(raw, &d, sizeof(d));
    for (int i = 0; i < kFromGimbalFrames; ++i) {
        uint8_t frame[8];
        std::memcpy(frame, raw + i * 8, 8);
        test::InjectCanRx(&COMM_CAN_HANDLE, COMM_BASE_RX_ID + i, frame);
    }
}

// fake CAN 发送记录里每个切片 ID 取最近一帧, 拼回 Chassis2GimbalData
Chassis2GimbalData LastSentToGimbal() {
    uint8_t raw[kToGimbalFrames * 8] = {};
    bool found[kToGimbalFrames] = {};
    for (auto it = test::SentCanFrames().rbegin();
         it != test::SentCanFrames().rend(); ++it) {
        if (it->handle != &COMM_CAN_HANDLE) continue;
        if (it->std_id < COMM_BASE_TX_ID || it->std_id >= COMM_BASE_TX_ID + kToGimbalFrames) continue;
        const int i = static_cast<int>(it->std_id - COMM_BASE_TX_ID);
        if (found[i]) continue;
        std::memcpy(raw + i * 8, it->data, 8);
        found[i] = true;
    }
    for (int i = 0; i < kToGimbalFrames; ++i)
        if (!found[i]) ADD_FAILURE() << "no frame std_id=0x" << std::hex << COMM_BASE_TX_ID + i;
    Chassis2GimbalData d{};
    std::memcpy(&d, raw, sizeof(d));
    return d;
}

// 组一条裁判系统帧: [SOF][len(2)][seq][CRC8][cmd(2)][payload][CRC16], 从常规链路串口注入
template <typename Wire>
void InjectReferee(uint16_t cmd_id, const Wire& payload) {
    const uint16_t len = sizeof(Wire);
    std::vector<uint8_t> f(referee::HEADER_LEN + referee::CMD_ID_LEN + len + referee::CRC16_LEN);
    f[0] = referee::SOF;
    f[1] = len & 0xFF;
    f[2] = (len >> 8) & 0xFF;
    f[3] = 0;
    f[4] = referee::Crc8Calc(f.data(), 4);
    f[5] = cmd_id & 0xFF;
    f[6] = (cmd_id >> 8) & 0xFF;
    std::memcpy(f.data() + 7, &payload, len);
    referee::Crc16Append(f.data(), static_cast<uint16_t>(f.size()));
    test::InjectUartRx(&REFEREE_UART_HANDLE, f.data(), static_cast<uint16_t>(f.size()));
}

int16_t LastOutput(CAN_HandleTypeDef* handle, uint32_t std_id, uint8_t byte_offset) {
    for (auto it = test::SentCanFrames().rbegin();
         it != test::SentCanFrames().rend(); ++it) {
        if (it->handle == handle && it->std_id == std_id)
            return static_cast<int16_t>((it->data[byte_offset] << 8) |
                                        it->data[byte_offset + 1]);
    }
    ADD_FAILURE() << "no frame handle=" << handle->id << " std_id=0x" << std::hex
                  << std_id;
    return 0;
}

// 舵向 GM6020 反馈 (rx 0x204+id): 编码器停在该轮零位 → heading 0°
void InjectSteersAtZero() {
    const uint16_t offs[4] = {STEER_LF_OFFSET_ECD, STEER_RF_OFFSET_ECD,
                              STEER_LB_OFFSET_ECD, STEER_RB_OFFSET_ECD};
    const uint8_t ids[4] = {STEER_LF_MOTOR_ID, STEER_RF_MOTOR_ID,
                            STEER_LB_MOTOR_ID, STEER_RB_MOTOR_ID};
    for (int i = 0; i < 4; ++i) {
        const uint8_t frame[8] = {static_cast<uint8_t>(offs[i] >> 8),
                                  static_cast<uint8_t>(offs[i] & 0xFF), 0, 0, 0, 0, 0, 0};
        test::InjectCanRx(&STEER_CAN_HANDLE, 0x204u + ids[i], frame);
    }
}

// 驱动 M3508 反馈 (rx 0x200+id): 全零 = 静止
void InjectDrivesStopped() {
    const uint8_t zero[8] = {};
    for (uint8_t id : {DRIVE_LF_MOTOR_ID, DRIVE_RF_MOTOR_ID, DRIVE_LB_MOTOR_ID, DRIVE_RB_MOTOR_ID})
        test::InjectCanRx(&CHASSIS_CAN_HANDLE, 0x200u + id, zero);
}

// motor_task 步进 n 拍 (1 ms/拍), 每拍注入舵向与驱动反馈, 保持在线
void StepMotorsOnline(int n) {
    for (int i = 0; i < n; ++i) {
        InjectSteersAtZero();
        InjectDrivesStopped();
        test::AdvanceTimeMs(1);
        test::StepTask("motor");
    }
}

void ExpectDrivesZero() {
    for (uint8_t off : {0, 2, 4, 6})
        EXPECT_EQ(LastOutput(&CHASSIS_CAN_HANDLE, 0x200, off), 0) << "wheel offset " << int(off);
}

Gimbal2ChassisData Forward() {
    Gimbal2ChassisData g{};
    g.chassis_mode     = ChassisMode::NO_FOLLOW;
    g.vx               = 1.0f;
    g.small_yaw_online = 1;
    return g;
}

TEST(ChassisWiring, StartRegistersAndInits) {
    DwtInstance::DwtInit(168);
    cmd_out = chassis_cmd_topic.Subscribe();
    ASSERT_NE(cmd_out, nullptr);

    // 与 robot.cpp CHASSIS_BOARD 分支同序
    MotorTaskStart();
    CommTaskStart();
    RefereeInit();
    DaemonTaskStart();

    for (const char* name : {"motor", "comm", "daemon"}) {
        bool found = false;
        for (auto& t : test::TaskRegistry()) found |= (t.name == name);
        EXPECT_TRUE(found) << name;
        test::RunTaskInit(name);
    }
}

TEST(ChassisWiring, NoGimbalFramesMeansZeroForce) {
    // 双板通信 Daemon 未上线: comm_task 发布默认 ChassisCmdData (ZERO_FORCE)
    StepComm();
    EXPECT_EQ(Cmd().mode, ChassisMode::ZERO_FORCE);
    // 电机在线也不出力
    StepMotorsOnline(kHoldTicks);
    test::ResetFakeRecords();
    StepMotorsOnline(1);
    ExpectDrivesZero();
}

TEST(ChassisWiring, GimbalFieldsRestoredAfterDaemonOnline) {
    Gimbal2ChassisData g{};
    g.chassis_mode     = ChassisMode::FOLLOW_GIMBAL_YAW;
    g.vx               = 1.5f;
    g.vy               = -0.25f;
    g.small_yaw_rel    = 12.5f;
    g.small_yaw_online = 1;
    InjectGimbalFrames(g);

    // 帧已到齐, 但 Daemon 要等下一次 TickAll 才从 UNSEEN 转 ONLINE
    StepComm();
    EXPECT_EQ(Cmd().mode, ChassisMode::ZERO_FORCE);

    StepDaemon();
    StepComm();
    const ChassisCmdData c = Cmd();
    EXPECT_EQ(c.mode, ChassisMode::FOLLOW_GIMBAL_YAW);
    EXPECT_FLOAT_EQ(c.vx, 1.5f);
    EXPECT_FLOAT_EQ(c.vy, -0.25f);
    EXPECT_FLOAT_EQ(c.small_yaw_rel, 12.5f);
    EXPECT_TRUE(c.small_yaw_online);
}

TEST(ChassisWiring, GimbalCmdDrivesAllDriveWheels) {
    InjectGimbalFrames(Forward());
    StepDaemon();
    StepComm();
    ASSERT_EQ(Cmd().mode, ChassisMode::NO_FOLLOW);

    StepMotorsOnline(kHoldTicks);
    test::ResetFakeRecords();
    StepMotorsOnline(1);
    // 舵向已对准正前, 四个驱动轮同向同值
    const int16_t lf = LastOutput(&CHASSIS_CAN_HANDLE, 0x200, 0);
    EXPECT_NE(lf, 0);
    for (uint8_t off : {2, 4, 6})
        EXPECT_EQ(LastOutput(&CHASSIS_CAN_HANDLE, 0x200, off), lf) << "wheel offset " << int(off);
}

TEST(ChassisWiring, CommTimeoutZeroForces) {
    // 最后一帧在这里注入, Daemon 从这一拍开始计时
    InjectGimbalFrames(Forward());
    for (int i = 0; i < kCommTimeoutTicks; ++i) {
        StepDaemon();
        StepComm();
    }
    // 距最后一帧 timeout_ticks 拍: 仍在线, 保持最后一帧命令
    EXPECT_EQ(Cmd().mode, ChassisMode::NO_FOLLOW);

    StepDaemon();
    StepComm();
    const ChassisCmdData c = Cmd();
    EXPECT_EQ(c.mode, ChassisMode::ZERO_FORCE);
    EXPECT_FLOAT_EQ(c.vx, 0.0f);
    EXPECT_FALSE(c.small_yaw_online);

    test::ResetFakeRecords();
    StepMotorsOnline(1);
    ExpectDrivesZero();
}

TEST(ChassisWiring, CommRecoversWhenFramesResume) {
    InjectGimbalFrames(Forward());
    // OFFLINE → ONLINE 同样要等 TickAll
    StepComm();
    EXPECT_EQ(Cmd().mode, ChassisMode::ZERO_FORCE);
    StepDaemon();
    StepComm();
    EXPECT_EQ(Cmd().mode, ChassisMode::NO_FOLLOW);
}

TEST(ChassisWiring, RefereeNeverSeenKeepsPowerDefaults) {
    InjectGimbalFrames(Forward());
    StepDaemon();
    test::ResetFakeRecords();
    StepComm();
    const ChassisCmdData defaults{};
    EXPECT_FLOAT_EQ(Cmd().power_limit, defaults.power_limit);
    EXPECT_FLOAT_EQ(Cmd().buffer_energy, defaults.buffer_energy);
    // 还没读到过 referee_topic: 发往云台板的裁判字段保持 0
    const Chassis2GimbalData tx = LastSentToGimbal();
    EXPECT_EQ(static_cast<int>(tx.chassis_power_limit), 0);
    EXPECT_EQ(static_cast<int>(tx.buffer_energy), 0);
    EXPECT_EQ(tx.robot_id, 0);
    EXPECT_EQ(tx.referee_online, 0);
}

TEST(ChassisWiring, RefereeOnlineFillsPowerAndForwardsToGimbal) {
    referee::WireRobotStatus rs{};
    rs.robot_id                        = 3;
    rs.robot_level                     = 2;
    rs.shooter_barrel_cooling_value    = 40;
    rs.shooter_barrel_heat_limit       = 240;
    rs.chassis_power_limit             = 55;
    rs.power_management_gimbal_output  = 1;
    rs.power_management_chassis_output = 1;
    InjectReferee(referee::CMD_ROBOT_STATUS, rs);

    referee::WirePowerHeat ph{};
    ph.buffer_energy            = 42;
    ph.shooter_17mm_barrel_heat = 100;
    InjectReferee(referee::CMD_POWER_HEAT, ph);

    InjectGimbalFrames(Forward());
    test::ResetFakeRecords();
    StepComm();

    // 裁判 Daemon 还没 tick (UNSEEN): 功率字段仍为默认值; 发往云台板的帧已带上新数据
    const ChassisCmdData defaults{};
    EXPECT_FLOAT_EQ(Cmd().power_limit, defaults.power_limit);
    EXPECT_FLOAT_EQ(Cmd().buffer_energy, defaults.buffer_energy);

    // Chassis2GimbalData 是 pack(1): 多字节字段先按值取出, EXPECT_EQ 按引用接收会绑定未对齐地址
    const Chassis2GimbalData tx = LastSentToGimbal();
    EXPECT_EQ(static_cast<int>(tx.buffer_energy), 42);
    EXPECT_EQ(static_cast<int>(tx.shooter_17mm_heat), 100);
    EXPECT_EQ(static_cast<int>(tx.shooter_heat_limit), 240);
    EXPECT_EQ(static_cast<int>(tx.shooter_cooling_value), 40);
    EXPECT_EQ(static_cast<int>(tx.chassis_power_limit), 55);
    EXPECT_EQ(tx.robot_level, 2);
    EXPECT_EQ(tx.robot_id, 3);
    EXPECT_EQ(tx.power_output, 0b011);
    EXPECT_EQ(tx.referee_online, 0);  // 裁判 Daemon 还没 tick

    StepDaemon();
    test::ResetFakeRecords();
    StepComm();
    EXPECT_FLOAT_EQ(Cmd().power_limit, 55.0f);
    EXPECT_FLOAT_EQ(Cmd().buffer_energy, 42.0f);
    EXPECT_EQ(Cmd().mode, ChassisMode::NO_FOLLOW);
    EXPECT_EQ(LastSentToGimbal().referee_online, 1);
}

TEST(ChassisWiring, RefereeTimeoutRestoresPowerDefaults) {
    // 最后一帧裁判数据在这里注入, 裁判 Daemon 从这一拍开始计时
    referee::WirePowerHeat ph{};
    ph.buffer_energy = 42;
    InjectReferee(referee::CMD_POWER_HEAT, ph);
    for (int i = 0; i < kRefereeTimeoutTicks; ++i) {
        InjectGimbalFrames(Forward());  // 双板通信保持在线
        StepDaemon();
        StepComm();
    }
    EXPECT_FLOAT_EQ(Cmd().power_limit, 55.0f);

    InjectGimbalFrames(Forward());
    StepDaemon();
    test::ResetFakeRecords();
    StepComm();
    const ChassisCmdData defaults{};
    EXPECT_FLOAT_EQ(Cmd().power_limit, defaults.power_limit);
    EXPECT_FLOAT_EQ(Cmd().buffer_energy, defaults.buffer_energy);
    EXPECT_EQ(Cmd().mode, ChassisMode::NO_FOLLOW);
    // 发往云台板的帧保持最后一次读到的裁判数据, 不随裁判离线清零; 在线标志变 0
    const Chassis2GimbalData tx = LastSentToGimbal();
    EXPECT_EQ(static_cast<int>(tx.chassis_power_limit), 55);
    EXPECT_EQ(tx.referee_online, 0);
}

}  // namespace
