#include <gtest/gtest.h>

#include "TaskManager.hpp"
#include "can.h"
#include "motor_task.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"
#include "mit_codec.hpp"
#include "sal_dwt.h"
#include "fake_sal_test_api.hpp"

#include <cstdint>

// ONE_BOARD 构建 (CMake 注入): motor_task 跑底盘 (遥控器直读) + 云台 (大 Yaw DM4310 + Pitch)
#if !defined(ONE_BOARD)
#error "test_topic_wiring must be built with -DONE_BOARD"
#endif

bool RemoteIsOnline() { return true; }

namespace {

// 断言意图 (设计 6.2): 每路输入发布后步进消费任务, fake CAN 必须收到
// 非零输出 —— 注释掉 motor_task 里的任一发布/消费即变红 (拦截断头链路)

// flow 测试约束: 单二进制单次 init, 用例按声明顺序执行

// 读取最近一帧 (handle, std_id) 中指定偏移的 int16 输出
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

// 最近一帧大 Yaw MIT 控制帧中的力矩 (N·m); 跳过同 ID 的使能/清错帧 (前 7 字节 0xFF)
float LastYawTorque() {
    for (auto it = test::SentCanFrames().rbegin();
         it != test::SentCanFrames().rend(); ++it) {
        if (it->handle != &YAW_CAN_HANDLE || it->std_id != YAW_DM_TX_ID) continue;
        if (it->data[0] == 0xFF && it->data[1] == 0xFF && it->data[6] == 0xFF) continue;
        const uint16_t t = static_cast<uint16_t>(((it->data[6] & 0x0F) << 8) | it->data[7]);
        return mit_codec::UintToFloat(t, -YAW_DM_T_MAX, YAW_DM_T_MAX, 12);
    }
    ADD_FAILURE() << "no yaw MIT frame";
    return 0;
}

// 12 bit 量化: 零力矩解码后约为 ±T_MAX/4095
constexpr float TORQUE_LSB = 2.0f * YAW_DM_T_MAX / 4095.0f;

void StepMotorTask() {
    test::AdvanceTimeMs(1);  // motor_dwt.DwtGetDeltaT() → 1 ms
    test::StepTask("motor");
}

remote::Dt7Data MakeRc(int16_t ch_l_x, int16_t ch_l_y, int16_t ch_r_x) {
    remote::Dt7Data rc{};
    rc.sw_r   = remote::SwitchPos::MID;
    rc.sw_l   = remote::SwitchPos::MID;
    rc.ch_l_x = ch_l_x;
    rc.ch_l_y = ch_l_y;
    rc.ch_r_x = ch_r_x;
    return rc;
}

TEST(TopicWiring, MotorTaskRegistersAndInits) {
    DwtInstance::DwtInit(168);
    MotorTaskStart();
    bool has_motor = false;
    for (auto& t : test::TaskRegistry()) has_motor |= (t.name == "motor");
    ASSERT_TRUE(has_motor);
    test::RunTaskInit("motor");
}

// 注入大 Yaw DM 反馈 (MIT 帧格式, 按 YAW_DM_P/V/T_MAX 量程): 角度 deg, 速度/力矩 0
void InjectYawFeedback(float deg) {
    const uint16_t p = mit_codec::FloatToUint(deg * 0.01745329252f, -YAW_DM_P_MAX, YAW_DM_P_MAX, 16);
    const uint16_t v = mit_codec::FloatToUint(0.0f, -YAW_DM_V_MAX, YAW_DM_V_MAX, 12);
    const uint16_t t = mit_codec::FloatToUint(0.0f, -YAW_DM_T_MAX, YAW_DM_T_MAX, 12);
    const uint8_t frame[8] = {
        static_cast<uint8_t>(YAW_DM_CAN_ID & 0x0F),
        static_cast<uint8_t>(p >> 8), static_cast<uint8_t>(p & 0xFF),
        static_cast<uint8_t>(v >> 4),
        static_cast<uint8_t>(((v & 0x0F) << 4) | (t >> 8)),
        static_cast<uint8_t>(t & 0xFF), 0, 0};
    test::InjectCanRx(&YAW_CAN_HANDLE, YAW_DM_MST_ID, frame);
}

GimbalCmdData MakeGyroCmd(float yaw, float pitch) {
    GimbalCmdData cmd{};
    cmd.mode  = GimbalMode::GYRO_MODE;
    cmd.yaw   = yaw;
    cmd.pitch = pitch;
    return cmd;
}

TEST(TopicWiring, YawOfflineStaysZeroTorque) {
    // 首帧反馈前 total_angle 无效: 即使 GYRO 命令也不得出力, feed 报离线
    auto* feed_reader = gimbal_feed_topic.Subscribe();
    test::ResetFakeRecords();
    gimbal_cmd_topic.Publish(MakeGyroCmd(10.0f, 0.0f));
    StepMotorTask();
    EXPECT_NEAR(LastYawTorque(), 0.0f, TORQUE_LSB);
    GimbalFeedData feed{};
    ASSERT_TRUE(feed_reader->Read(feed));
    EXPECT_FALSE(feed.yaw_online);
}

TEST(TopicWiring, YawOnlineHoldThenDrives) {
    auto* feed_reader = gimbal_feed_topic.Subscribe();
    gimbal_cmd_topic.Publish(MakeGyroCmd(10.0f, 5.0f));  // 反馈 0° → 正误差
    // 刚上线的保持期内仍零力矩
    InjectYawFeedback(0.0f);
    test::ResetFakeRecords();
    StepMotorTask();
    EXPECT_NEAR(LastYawTorque(), 0.0f, TORQUE_LSB);
    // 连续在线超过保持期后上力
    for (int i = 0; i < 30; ++i) {
        InjectYawFeedback(0.0f);
        StepMotorTask();
    }
    GimbalFeedData feed{};
    ASSERT_TRUE(feed_reader->Read(feed));
    EXPECT_TRUE(feed.yaw_online);
    test::ResetFakeRecords();
    InjectYawFeedback(0.0f);
    StepMotorTask();
    EXPECT_GT(LastYawTorque(), TORQUE_LSB);
    // Pitch GM6020 电压组: CAN1 0x1FF, id2 → 偏移 2
    EXPECT_NE(LastOutput(&PITCH_CAN_HANDLE, 0x1FF, 2), 0);
}

TEST(TopicWiring, GimbalZeroForceSendsZero) {
    test::ResetFakeRecords();
    GimbalCmdData cmd{};
    cmd.mode = GimbalMode::ZERO_FORCE;
    gimbal_cmd_topic.Publish(cmd);
    StepMotorTask();
    EXPECT_NEAR(LastYawTorque(), 0.0f, TORQUE_LSB);
    EXPECT_EQ(LastOutput(&PITCH_CAN_HANDLE, 0x1FF, 2), 0);
}

// 注入舵向 GM6020 反馈 (rx 0x204+id): 编码器停在该轮零位 → heading 0° (朝正前)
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

TEST(TopicWiring, RcForwardDrivesAllDriveWheels) {
    InjectSteersAtZero();
    test::ResetFakeRecords();
    remote_topic.Publish(MakeRc(0, 660, 0));
    StepMotorTask();
    // 驱动 M3508 id1-4: CAN1 0x200, 偏移 0/2/4/6; 舵向已对准, 四轮同向
    const int16_t lf = LastOutput(&CHASSIS_CAN_HANDLE, 0x200, 0);
    EXPECT_NE(lf, 0);
    for (uint8_t off : {2, 4, 6})
        EXPECT_EQ(LastOutput(&CHASSIS_CAN_HANDLE, 0x200, off), lf) << "wheel offset " << int(off);
}

TEST(TopicWiring, RcLateralDrivesAllSteers) {
    InjectSteersAtZero();
    test::ResetFakeRecords();
    remote_topic.Publish(MakeRc(660, 0, 0));
    StepMotorTask();
    // 横移: 各轮目标 ±90°, 舵向 GM6020 电流组 CAN2 0x1FE, id1-4 偏移 0/2/4/6
    for (uint8_t off : {0, 2, 4, 6})
        EXPECT_NE(LastOutput(&STEER_CAN_HANDLE, 0x1FE, off), 0) << "steer offset " << int(off);
}

TEST(TopicWiring, RcRightStickDoesNotRotateChassis) {
    // 右摇杆左右给大 Yaw: 底盘不旋转, 驱动轮零输出
    InjectSteersAtZero();
    test::ResetFakeRecords();
    remote_topic.Publish(MakeRc(0, 0, 660));
    StepMotorTask();
    for (uint8_t off : {0, 2, 4, 6})
        EXPECT_EQ(LastOutput(&CHASSIS_CAN_HANDLE, 0x200, off), 0) << "wheel offset " << int(off);
}

// 让大 Yaw 进入闭环 (在线满保持期 + GYRO 命令), 编码器停在车头逆时针 rel_deg 处
void HoldYawAt(float rel_deg) {
    GimbalCmdData cmd{};
    cmd.mode = GimbalMode::GYRO_MODE;
    cmd.yaw  = YAW_ZERO_DEG + YAW_ENCODER_DIR * rel_deg;
    gimbal_cmd_topic.Publish(cmd);
    for (int i = 0; i < 30; ++i) {
        InjectYawFeedback(cmd.yaw);
        StepMotorTask();
    }
}

TEST(TopicWiring, FollowRotatesChassisTowardGimbal) {
    auto* cf_reader = chassis_feed_topic.Subscribe();
    InjectSteersAtZero();
    HoldYawAt(30.0f);  // 云台在车头逆时针 30°

    remote::Dt7Data rc = MakeRc(0, 0, 0);
    rc.sw_r = remote::SwitchPos::UP;  // 跟随
    remote_topic.Publish(rc);
    InjectYawFeedback(YAW_ZERO_DEG + YAW_ENCODER_DIR * 30.0f);
    StepMotorTask();
    ChassisFeedData cf{};
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_GT(cf.wz, 0.0f);  // 底盘逆时针转去对齐
    EXPECT_LE(cf.wz, CHASSIS_FOLLOW_MAX_WZ);

    rc.sw_r = remote::SwitchPos::MID;  // 不跟随: wz 斜坡回零
    remote_topic.Publish(rc);
    for (int i = 0; i < 10; ++i) {
        InjectYawFeedback(YAW_ZERO_DEG + YAW_ENCODER_DIR * 30.0f);
        StepMotorTask();
    }
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_EQ(cf.wz, 0.0f);
}

TEST(TopicWiring, SpinRampsToFixedWzAndBack) {
    auto* cf_reader = chassis_feed_topic.Subscribe();
    HoldYawAt(0.0f);
    remote::Dt7Data rc = MakeRc(0, 0, 0);
    rc.sw_l = remote::SwitchPos::UP;  // 小陀螺
    remote_topic.Publish(rc);

    // 斜坡: 第一拍只走一个加速度步长
    InjectYawFeedback(YAW_ZERO_DEG);
    StepMotorTask();
    ChassisFeedData cf{};
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_GT(cf.wz, 0.0f);
    EXPECT_LT(cf.wz, 0.1f);

    // 0.6 s 后到达固定转速 (3 rad/s / 8 rad/s² ≈ 0.375 s)
    for (int i = 0; i < 600; ++i) {
        InjectYawFeedback(YAW_ZERO_DEG);
        StepMotorTask();
    }
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_NEAR(cf.wz, CHASSIS_SPIN_WZ, 1e-3f);

    // 关小陀螺: 斜坡减速回零
    rc.sw_l = remote::SwitchPos::MID;
    remote_topic.Publish(rc);
    for (int i = 0; i < 600; ++i) {
        InjectYawFeedback(YAW_ZERO_DEG);
        StepMotorTask();
    }
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_EQ(cf.wz, 0.0f);
}

TEST(TopicWiring, FollowNeedsYawClosedLoop) {
    // 大 Yaw 卸力 (ZERO_FORCE) 时上位也不跟随, 防止拖着软云台原地打转
    auto* cf_reader = chassis_feed_topic.Subscribe();
    GimbalCmdData cmd{};
    cmd.mode = GimbalMode::ZERO_FORCE;
    gimbal_cmd_topic.Publish(cmd);
    remote::Dt7Data rc = MakeRc(0, 0, 0);
    rc.sw_r = remote::SwitchPos::UP;
    remote_topic.Publish(rc);
    for (int i = 0; i < 2; ++i) {
        InjectYawFeedback(YAW_ZERO_DEG + YAW_ENCODER_DIR * 30.0f);
        StepMotorTask();
    }
    ChassisFeedData cf{};
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_EQ(cf.wz, 0.0f);
}

TEST(TopicWiring, RcSwitchDownZerosChassis) {
    test::ResetFakeRecords();
    remote::Dt7Data rc = MakeRc(0, 660, 660);
    rc.sw_r = remote::SwitchPos::DOWN;
    remote_topic.Publish(rc);
    StepMotorTask();
    for (uint8_t off : {0, 2, 4, 6}) {
        EXPECT_EQ(LastOutput(&CHASSIS_CAN_HANDLE, 0x200, off), 0) << "wheel offset " << int(off);
        EXPECT_EQ(LastOutput(&STEER_CAN_HANDLE, 0x1FE, off), 0) << "steer offset " << int(off);
    }
}

}  // namespace
