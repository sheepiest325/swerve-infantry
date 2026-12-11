#include <gtest/gtest.h>

#include "TaskManager.hpp"
#include "can.h"
#include "motor_task.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"
#include "mit_codec.hpp"
#include "motor.hpp"
#include "dji_driver.hpp"
#include "cascade_pid.hpp"
#include "sal_dwt.h"
#include "fake_sal_test_api.hpp"

#include <cstdint>

// ONE_BOARD 构建 (CMake 注入): motor_task 跑底盘 + 大 Yaw + 云台.
// 本二进制测底盘 / 大 Yaw 这一侧 (与 CHASSIS_BOARD 同代码); 云台侧见 test_topic_wiring_gimbal
#if !defined(ONE_BOARD)
#error "test_topic_wiring must be built with -DONE_BOARD"
#endif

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
        if (it->handle != &YAW_CAN_HANDLE || it->std_id != YAW_DM_CAN_ID) continue;  // MIT 帧 ID = CAN_ID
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

// 大 Yaw 编码器停在车头逆时针 rel_deg 处
float BigYawEcdAt(float rel_deg) { return YAW_ZERO_DEG + YAW_ENCODER_DIR * rel_deg; }

ChassisCmdData MakeCmd(ChassisMode mode, float vx = 0, float vy = 0,
                       float small_rel = 0, bool small_online = true) {
    ChassisCmdData c{};
    c.mode             = mode;
    c.vx               = vx;
    c.vy               = vy;
    c.small_yaw_rel    = small_rel;
    c.small_yaw_online = small_online;
    return c;
}

// 发布命令并步进 n 拍, 每拍注入大 Yaw 反馈 (保持在线)
void StepWithYaw(const ChassisCmdData& cmd, float big_rel_deg, int n) {
    chassis_cmd_topic.Publish(cmd);
    for (int i = 0; i < n; ++i) {
        InjectYawFeedback(BigYawEcdAt(big_rel_deg));
        StepMotorTask();
    }
}

TEST(TopicWiring, MotorTaskRegistersAndInits) {
    DwtInstance::DwtInit(168);
    MotorTaskStart();
    bool has_motor = false;
    for (auto& t : test::TaskRegistry()) has_motor |= (t.name == "motor");
    ASSERT_TRUE(has_motor);
    test::RunTaskInit("motor");
}

TEST(TopicWiring, BigYawOfflineStaysZeroTorque) {
    // 首帧反馈前 total_angle 无效: 即使小 Yaw 闭环、命令非零也不得出力
    test::ResetFakeRecords();
    chassis_cmd_topic.Publish(MakeCmd(ChassisMode::NO_FOLLOW, 0, 0, 10.0f));
    StepMotorTask();
    EXPECT_NEAR(LastYawTorque(), 0.0f, TORQUE_LSB);
}

TEST(TopicWiring, BigYawHoldThenFollowsSmallYaw) {
    // 小 Yaw 逆时针偏 10° → 大 Yaw 目标逆时针 10° (编码器方向 YAW_ENCODER_DIR)
    const auto cmd = MakeCmd(ChassisMode::NO_FOLLOW, 0, 0, 10.0f);
    chassis_cmd_topic.Publish(cmd);
    // 刚上线的保持期内仍零力矩
    InjectYawFeedback(BigYawEcdAt(0.0f));
    test::ResetFakeRecords();
    StepMotorTask();
    EXPECT_NEAR(LastYawTorque(), 0.0f, TORQUE_LSB);
    // 连续在线超过保持期后上力, 力矩朝编码器 YAW_ENCODER_DIR × 10° 的方向
    StepWithYaw(cmd, 0.0f, 30);
    test::ResetFakeRecords();
    StepWithYaw(cmd, 0.0f, 1);
    EXPECT_GT(YAW_ENCODER_DIR * LastYawTorque(), TORQUE_LSB);
}

TEST(TopicWiring, BigYawUnloadsWhenSmallYawOffline) {
    // 小 Yaw 不在闭环 (或双板通信断开): small_yaw_rel 无效, 大 Yaw 必须卸力
    test::ResetFakeRecords();
    StepWithYaw(MakeCmd(ChassisMode::NO_FOLLOW, 0, 0, 10.0f, false), 0.0f, 1);
    EXPECT_NEAR(LastYawTorque(), 0.0f, TORQUE_LSB);
}

TEST(TopicWiring, BigYawUnloadsOnZeroForce) {
    test::ResetFakeRecords();
    StepWithYaw(MakeCmd(ChassisMode::ZERO_FORCE, 0, 0, 10.0f), 0.0f, 1);
    EXPECT_NEAR(LastYawTorque(), 0.0f, TORQUE_LSB);
}

// 注入舵向 GM6020 反馈 (rx 0x204+id): 编码器停在该轮零位 → heading 0° (朝正前)
// skip: 不注入的轮组下标 (顺序 LF, RF, LB, RB), -1 表示全部注入
void InjectSteersAtZero(int skip = -1) {
    const uint16_t offs[4] = {STEER_LF_OFFSET_ECD, STEER_RF_OFFSET_ECD,
                              STEER_LB_OFFSET_ECD, STEER_RB_OFFSET_ECD};
    const uint8_t ids[4] = {STEER_LF_MOTOR_ID, STEER_RF_MOTOR_ID,
                            STEER_LB_MOTOR_ID, STEER_RB_MOTOR_ID};
    for (int i = 0; i < 4; ++i) {
        if (i == skip) continue;
        const uint8_t frame[8] = {static_cast<uint8_t>(offs[i] >> 8),
                                  static_cast<uint8_t>(offs[i] & 0xFF), 0, 0, 0, 0, 0, 0};
        test::InjectCanRx(&STEER_CAN_HANDLE, 0x204u + ids[i], frame);
    }
}

// 注入驱动 M3508 反馈 (rx 0x200+id): 全零 = 静止
void InjectDrivesStopped() {
    const uint8_t zero[8] = {};
    for (uint8_t id : {DRIVE_LF_MOTOR_ID, DRIVE_RF_MOTOR_ID, DRIVE_LB_MOTOR_ID, DRIVE_RB_MOTOR_ID})
        test::InjectCanRx(&CHASSIS_CAN_HANDLE, 0x200u + id, zero);
}

// 发布命令并步进 n 拍, 每拍注入舵向 (停在零位) 与驱动 (静止) 反馈, 保持在线
void StepChassisOnline(const ChassisCmdData& cmd, int n) {
    chassis_cmd_topic.Publish(cmd);
    for (int i = 0; i < n; ++i) {
        InjectSteersAtZero();
        InjectDrivesStopped();
        StepMotorTask();
    }
}

// 电机连续在线满这么多拍才出力
constexpr int kHoldTicks = Motor<DjiDriver, CascadePid>::ONLINE_HOLD_TICKS;

TEST(TopicWiring, ForwardCmdDrivesAllDriveWheels) {
    const auto cmd = MakeCmd(ChassisMode::NO_FOLLOW, 1.0f, 0);
    StepChassisOnline(cmd, kHoldTicks);
    test::ResetFakeRecords();
    StepChassisOnline(cmd, 1);
    // 驱动 M3508 id1-4: CAN1 0x200, 偏移 0/2/4/6; 舵向已对准, 四轮同向
    const int16_t lf = LastOutput(&CHASSIS_CAN_HANDLE, 0x200, 0);
    EXPECT_NE(lf, 0);
    for (uint8_t off : {2, 4, 6})
        EXPECT_EQ(LastOutput(&CHASSIS_CAN_HANDLE, 0x200, off), lf) << "wheel offset " << int(off);
}

TEST(TopicWiring, SteerOfflineStopsOnlyItsDrive) {
    // 上一用例结束时四组都在出力. 右后 (下标 3) 舵向停发反馈直到离线, 其余照常
    constexpr int kRb = 3;
    constexpr uint8_t kRbDriveOffset = 6;  // 驱动 id4 在 0x200 帧里的偏移
    const auto cmd = MakeCmd(ChassisMode::NO_FOLLOW, 1.0f, 0);
    chassis_cmd_topic.Publish(cmd);
    for (int i = 0; i <= DjiDriver::OFFLINE_THRESHOLD; ++i) {
        if (i == DjiDriver::OFFLINE_THRESHOLD) test::ResetFakeRecords();
        InjectSteersAtZero(kRb);
        InjectDrivesStopped();
        StepMotorTask();
    }
    EXPECT_EQ(LastOutput(&CHASSIS_CAN_HANDLE, 0x200, kRbDriveOffset), 0);
    for (uint8_t off : {0, 2, 4})
        EXPECT_NE(LastOutput(&CHASSIS_CAN_HANDLE, 0x200, off), 0) << "wheel offset " << int(off);

    // 舵向恢复反馈, 连续在线满保持期后这一组驱动重新出力
    StepChassisOnline(cmd, kHoldTicks);
    test::ResetFakeRecords();
    StepChassisOnline(cmd, 1);
    EXPECT_NE(LastOutput(&CHASSIS_CAN_HANDLE, 0x200, kRbDriveOffset), 0);
}

TEST(TopicWiring, LateralCmdDrivesAllSteers) {
    const auto cmd = MakeCmd(ChassisMode::NO_FOLLOW, 0, 1.0f);
    StepChassisOnline(cmd, kHoldTicks);
    test::ResetFakeRecords();
    StepChassisOnline(cmd, 1);
    // 横移: 各轮目标 ±90°, 舵向 GM6020 电流组 CAN2 0x1FE, id1-4 偏移 0/2/4/6
    for (uint8_t off : {0, 2, 4, 6})
        EXPECT_NE(LastOutput(&STEER_CAN_HANDLE, 0x1FE, off), 0) << "steer offset " << int(off);
}

TEST(TopicWiring, FollowUsesBigPlusSmallYawAngle) {
    auto* cf_reader = chassis_feed_topic.Subscribe();
    InjectSteersAtZero();
    // 大 Yaw 正对车头, 小 Yaw 逆时针 30°: 云台相对车头 = 0 + 30
    StepWithYaw(MakeCmd(ChassisMode::NO_FOLLOW, 0, 0, 30.0f), 0.0f, 30);
    StepWithYaw(MakeCmd(ChassisMode::FOLLOW_GIMBAL_YAW, 0, 0, 30.0f), 0.0f, 1);
    ChassisFeedData cf{};
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_GT(cf.wz, 0.0f);  // 底盘逆时针转去对齐
    EXPECT_LE(cf.wz, CHASSIS_FOLLOW_MAX_WZ);

    // 不跟随: wz 斜坡回零
    StepWithYaw(MakeCmd(ChassisMode::NO_FOLLOW, 0, 0, 30.0f), 0.0f, 10);
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_EQ(cf.wz, 0.0f);

    // 夹角也可以全在大 Yaw 上: 大 Yaw 逆时针 30°, 小 Yaw 居中
    StepWithYaw(MakeCmd(ChassisMode::FOLLOW_GIMBAL_YAW, 0, 0, 0.0f), 30.0f, 1);
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_GT(cf.wz, 0.0f);
    StepWithYaw(MakeCmd(ChassisMode::NO_FOLLOW), 0.0f, 10);
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_EQ(cf.wz, 0.0f);
}

TEST(TopicWiring, SpinRampsToFixedWzAndBack) {
    auto* cf_reader = chassis_feed_topic.Subscribe();

    // 斜坡: 第一拍只走一个加速度步长
    StepWithYaw(MakeCmd(ChassisMode::ROTATE), 0.0f, 1);
    ChassisFeedData cf{};
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_GT(cf.wz, 0.0f);
    EXPECT_LT(cf.wz, 0.1f);

    // 0.6 s 后到达固定转速 (3 rad/s / 8 rad/s² ≈ 0.375 s)
    StepWithYaw(MakeCmd(ChassisMode::ROTATE), 0.0f, 600);
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_NEAR(cf.wz, CHASSIS_SPIN_WZ, 1e-3f);

    // 关小陀螺: 斜坡减速回零
    StepWithYaw(MakeCmd(ChassisMode::NO_FOLLOW), 0.0f, 600);
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_EQ(cf.wz, 0.0f);
}

TEST(TopicWiring, FollowNeedsGimbalClosedLoop) {
    // 小 Yaw 不在闭环 → 大 Yaw 卸力 → 跟随退化为不跟随, 防止拖着软云台原地打转
    auto* cf_reader = chassis_feed_topic.Subscribe();
    StepWithYaw(MakeCmd(ChassisMode::FOLLOW_GIMBAL_YAW, 0, 0, 30.0f, false), 0.0f, 2);
    ChassisFeedData cf{};
    ASSERT_TRUE(cf_reader->Read(cf));
    EXPECT_EQ(cf.wz, 0.0f);
}

TEST(TopicWiring, ZeroForceZerosChassis) {
    test::ResetFakeRecords();
    chassis_cmd_topic.Publish(MakeCmd(ChassisMode::ZERO_FORCE, 1.0f, 1.0f));
    StepMotorTask();
    for (uint8_t off : {0, 2, 4, 6}) {
        EXPECT_EQ(LastOutput(&CHASSIS_CAN_HANDLE, 0x200, off), 0) << "wheel offset " << int(off);
        EXPECT_EQ(LastOutput(&STEER_CAN_HANDLE, 0x1FE, off), 0) << "steer offset " << int(off);
    }
}

}  // namespace
