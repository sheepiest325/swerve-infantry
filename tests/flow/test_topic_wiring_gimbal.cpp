#include <gtest/gtest.h>

#include "TaskManager.hpp"
#include "can.h"
#include "motor_task.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"
#include "mit_codec.hpp"
#include "dm_driver.hpp"
#include "dji_driver.hpp"
#include "motor.hpp"
#include "cascade_pid.hpp"
#include "sal_dwt.h"
#include "fake_sal_test_api.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>

// GIMBAL_BOARD 构建 (CMake 注入): motor_task 跑云台 (小 Yaw + 两级 Pitch) + 发射
#if !defined(GIMBAL_BOARD)
#error "test_topic_wiring_gimbal must be built with -DGIMBAL_BOARD"
#endif

namespace {

// flow 测试约束: 单二进制单次 init, 用例按声明顺序执行

// 达妙发送帧 ID (手册 P7/P8): MIT = CAN_ID, 位置速度 = 0x100 + CAN_ID, 速度 = 0x200 + CAN_ID
constexpr uint32_t SMALL_YAW_FRAME_ID = SMALL_YAW_DM_CAN_ID;
constexpr uint32_t PITCH_FRAME_ID     = PITCH_DM_CAN_ID;
constexpr uint32_t PITCH1_FRAME_ID    = 0x100 + PITCH1_DM_CAN_ID;
constexpr uint32_t LOADER_FRAME_ID    = 0x200 + LOADER_DM_CAN_ID;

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

// 达妙特殊帧 (使能/失能/清错): 前 7 字节 0xFF
bool IsModeFrame(const test::CanFrame& f) {
    for (int i = 0; i < 7; ++i)
        if (f.data[i] != 0xFF) return false;
    return true;
}

// 拨弹盘 DM 速度帧 (4 字节 float rad/s)
float LastLoaderVel() {
    for (auto it = test::SentCanFrames().rbegin();
         it != test::SentCanFrames().rend(); ++it) {
        if (it->handle == &LOADER_CAN_HANDLE && it->std_id == LOADER_FRAME_ID &&
            !(it->data[0] == 0xFF && it->data[1] == 0xFF)) {
            float v = 0;
            std::memcpy(&v, it->data, sizeof(float));
            return v;
        }
    }
    ADD_FAILURE() << "no DM loader frame";
    return 0;
}

// 最近一帧 MIT 控制帧中的力矩 (N·m), 跳过特殊帧
float LastMitTorque(CAN_HandleTypeDef* handle, uint32_t tx_id, float t_max) {
    for (auto it = test::SentCanFrames().rbegin();
         it != test::SentCanFrames().rend(); ++it) {
        if (it->handle != handle || it->std_id != tx_id || IsModeFrame(*it)) continue;
        const uint16_t t = static_cast<uint16_t>(((it->data[6] & 0x0F) << 8) | it->data[7]);
        return mit_codec::UintToFloat(t, -t_max, t_max, 12);
    }
    ADD_FAILURE() << "no MIT frame std_id=0x" << std::hex << tx_id;
    return 0;
}
float SmallYawTorque() {
    return LastMitTorque(&SMALL_YAW_CAN_HANDLE, SMALL_YAW_FRAME_ID, SMALL_YAW_DM_T_MAX);
}
float PitchTorque() {
    return LastMitTorque(&PITCH_CAN_HANDLE, PITCH_FRAME_ID, PITCH_DM_T_MAX);
}
constexpr float TORQUE_LSB = 2.0f * SMALL_YAW_DM_T_MAX / 4095.0f;
static_assert(SMALL_YAW_DM_T_MAX == PITCH_DM_T_MAX, "TORQUE_LSB 两轴共用");

// 注入 DM 反馈 (MIT 帧格式): 位置 deg, 速度/力矩 0
void InjectDmFeedback(CAN_HandleTypeDef* handle, uint32_t can_id, uint32_t mst_id,
                      float p_max, float v_max, float t_max, float deg) {
    const uint16_t p = mit_codec::FloatToUint(deg * 0.01745329252f, -p_max, p_max, 16);
    const uint16_t v = mit_codec::FloatToUint(0.0f, -v_max, v_max, 12);
    const uint16_t t = mit_codec::FloatToUint(0.0f, -t_max, t_max, 12);
    const uint8_t frame[8] = {
        static_cast<uint8_t>(can_id & 0x0F),
        static_cast<uint8_t>(p >> 8), static_cast<uint8_t>(p & 0xFF),
        static_cast<uint8_t>(v >> 4),
        static_cast<uint8_t>(((v & 0x0F) << 4) | (t >> 8)),
        static_cast<uint8_t>(t & 0xFF), 0, 0};
    test::InjectCanRx(handle, mst_id, frame);
}
void InjectSmallYaw(float deg) {
    InjectDmFeedback(&SMALL_YAW_CAN_HANDLE, SMALL_YAW_DM_CAN_ID, SMALL_YAW_DM_MST_ID,
                     SMALL_YAW_DM_P_MAX, SMALL_YAW_DM_V_MAX, SMALL_YAW_DM_T_MAX, deg);
}
void InjectPitch() {
    InjectDmFeedback(&PITCH_CAN_HANDLE, PITCH_DM_CAN_ID, PITCH_DM_MST_ID,
                     PITCH_DM_P_MAX, PITCH_DM_V_MAX, PITCH_DM_T_MAX, 0.0f);
}

void InjectPitch1(float rad) {
    InjectDmFeedback(&PITCH_CAN_HANDLE, PITCH1_DM_CAN_ID, PITCH1_DM_MST_ID,
                     PITCH1_DM_P_MAX, PITCH1_DM_V_MAX, PITCH1_DM_T_MAX, rad * 57.29577951f);
}

uint16_t LastPitchKpRaw() {
    for (auto it = test::SentCanFrames().rbegin(); it != test::SentCanFrames().rend(); ++it)
        if (it->handle == &PITCH_CAN_HANDLE && it->std_id == PITCH_FRAME_ID && !IsModeFrame(*it))
            return static_cast<uint16_t>(((it->data[3] & 0x0F) << 8) | it->data[4]);
    ADD_FAILURE() << "no pitch MIT frame";
    return 0;
}

void StepMotorTask() {
    test::AdvanceTimeMs(1);
    test::StepTask("motor");
}

// 每拍注入两个 MIT 轴的反馈 (保持在线) 后步进
void StepOnline(int n, float small_yaw_deg = 0.0f) {
    for (int i = 0; i < n; ++i) {
        InjectSmallYaw(small_yaw_deg);
        InjectPitch();
        StepMotorTask();
    }
}

// 注入发射电机反馈: 摩擦轮 M3508 (rx 0x200+id, 全零 = 静止), 拨弹盘 DM (角度 0)
void InjectShootFeedback() {
    const uint8_t zero[8] = {};
    test::InjectCanRx(&FRICTION_CAN_HANDLE, 0x200u + FRICTION_L_MOTOR_ID, zero);
    test::InjectCanRx(&FRICTION_CAN_HANDLE, 0x200u + FRICTION_R_MOTOR_ID, zero);
    InjectDmFeedback(&LOADER_CAN_HANDLE, LOADER_DM_CAN_ID, LOADER_DM_MST_ID,
                     dm_motor::P_MAX, dm_motor::V_MAX, dm_motor::T_MAX, 0.0f);
}

GimbalCmdData MakeGyroCmd(float yaw, float pitch) {
    GimbalCmdData cmd{};
    cmd.mode   = GimbalMode::GYRO_MODE;
    cmd.yaw    = yaw;
    cmd.pitch  = pitch;
    cmd.pitch1 = Pitch1Pos::RAISED;
    return cmd;
}

TEST(TopicWiringGimbal, MotorTaskRegistersAndInits) {
    DwtInstance::DwtInit(168);
    MotorTaskStart();  // GIMBAL_BOARD: 小 Yaw / 两级 Pitch + 发射, CAN ID 无冲突
    bool has_motor = false;
    for (auto& t : test::TaskRegistry()) has_motor |= (t.name == "motor");
    ASSERT_TRUE(has_motor);
    test::RunTaskInit("motor");
}

TEST(TopicWiringGimbal, Pitch1SendsRaisedPositionFrame) {
    // 已标定: 每拍发位置帧, D[0..3] = 抬起位置, D[4..7] = 限速 (float, 小端)
    static_assert(PITCH1_CALIBRATED, "未标定时一级 Pitch 不发位置帧");
    test::ResetFakeRecords();
    gimbal_cmd_topic.Publish(MakeGyroCmd(0.0f, 0.0f));
    StepOnline(5);
    bool found = false;
    for (const auto& f : test::SentCanFrames()) {
        if (f.handle != &PITCH_CAN_HANDLE || f.std_id != PITCH1_FRAME_ID || IsModeFrame(f)) continue;
        float pos = 0, vel = 0;
        std::memcpy(&pos, f.data, sizeof(float));
        std::memcpy(&vel, f.data + 4, sizeof(float));
        EXPECT_FLOAT_EQ(pos, PITCH1_RAISED_RAD);
        EXPECT_FLOAT_EQ(vel, PITCH1_SPEED);
        found = true;
    }
    EXPECT_TRUE(found) << "calibrated pitch1 sent no position frame";
}

TEST(TopicWiringGimbal, Pitch1OffDisablesAndStopsPositionFrames) {
    // OFF: 进入时发一次失能帧, 期间不发位置帧; 离开时发使能帧并恢复位置帧
    GimbalCmdData cmd = MakeGyroCmd(0.0f, 0.0f);
    cmd.mode   = GimbalMode::ZERO_FORCE;
    cmd.pitch1 = Pitch1Pos::OFF;
    test::ResetFakeRecords();
    gimbal_cmd_topic.Publish(cmd);
    StepOnline(5);
    int reset_frames = 0;
    for (const auto& f : test::SentCanFrames()) {
        if (f.handle != &PITCH_CAN_HANDLE || f.std_id != PITCH1_FRAME_ID) continue;
        ASSERT_TRUE(IsModeFrame(f)) << "pitch1 OFF still sent a position frame";
        if (f.data[7] == static_cast<uint8_t>(DmModeCmd::RESET_MODE)) ++reset_frames;
        EXPECT_NE(f.data[7], static_cast<uint8_t>(DmModeCmd::MOTOR_MODE));
    }
    EXPECT_EQ(reset_frames, 1);

    test::ResetFakeRecords();
    gimbal_cmd_topic.Publish(MakeGyroCmd(0.0f, 0.0f));
    StepOnline(2);
    bool enabled = false, pos_frame = false;
    for (const auto& f : test::SentCanFrames()) {
        if (f.handle != &PITCH_CAN_HANDLE || f.std_id != PITCH1_FRAME_ID) continue;
        if (IsModeFrame(f)) enabled |= f.data[7] == static_cast<uint8_t>(DmModeCmd::MOTOR_MODE);
        else                pos_frame = true;
    }
    EXPECT_TRUE(enabled);
    EXPECT_TRUE(pos_frame);
}

TEST(TopicWiringGimbal, StowedPitchHoldsEncoderPosition) {
    // 趴下命令下立即切 MIT 位置保持 (Kp/Kd 非零, 力矩 0), 不看 IMU, 不等一级到位;
    // 目标从当前位置限速移向保持位置; 抬起后回到纯力矩
    GimbalCmdData cmd = MakeGyroCmd(0.0f, 30.0f);  // IMU 目标差很大, 若走 IMU 环会出大力矩
    cmd.pitch1 = Pitch1Pos::STOW;
    gimbal_cmd_topic.Publish(cmd);

    test::ResetFakeRecords();
    InjectPitch1(PITCH1_RAISED_RAD);  // 一级还没动
    StepOnline(1);
    const test::CanFrame* last = nullptr;
    for (const auto& f : test::SentCanFrames())
        if (f.handle == &PITCH_CAN_HANDLE && f.std_id == PITCH_FRAME_ID && !IsModeFrame(f)) last = &f;
    ASSERT_NE(last, nullptr);
    const uint16_t p  = static_cast<uint16_t>((last->data[0] << 8) | last->data[1]);
    const uint16_t kp = static_cast<uint16_t>(((last->data[3] & 0x0F) << 8) | last->data[4]);
    const uint16_t t  = static_cast<uint16_t>(((last->data[6] & 0x0F) << 8) | last->data[7]);
    // 切换首拍从当前位置 (注入反馈 0) 起步, 不突跳
    EXPECT_NEAR(mit_codec::UintToFloat(p, -PITCH_DM_P_MAX, PITCH_DM_P_MAX, 16), 0.0f, 1e-3f);
    EXPECT_NEAR(mit_codec::UintToFloat(kp, dm_motor::KP_MIN, dm_motor::KP_MAX, 12),
                PITCH_STOW_HOLD_KP, 0.2f);
    EXPECT_NEAR(mit_codec::UintToFloat(t, -PITCH_DM_T_MAX, PITCH_DM_T_MAX, 12), 0.0f, TORQUE_LSB);

    // 2 s 后目标已限速到保持位置
    StepOnline(2000);
    last = nullptr;
    for (const auto& f : test::SentCanFrames())
        if (f.handle == &PITCH_CAN_HANDLE && f.std_id == PITCH_FRAME_ID && !IsModeFrame(f)) last = &f;
    ASSERT_NE(last, nullptr);
    const uint16_t p2 = static_cast<uint16_t>((last->data[0] << 8) | last->data[1]);
    const float expect_pos = PITCH_STOW_HOLD_CALIBRATED ? PITCH_STOW_HOLD_RAD : 0.0f;
    EXPECT_NEAR(mit_codec::UintToFloat(p2, -PITCH_DM_P_MAX, PITCH_DM_P_MAX, 16), expect_pos, 1e-3f);

    // 抬起: 回到 IMU 级联纯力矩
    test::ResetFakeRecords();
    gimbal_cmd_topic.Publish(MakeGyroCmd(0.0f, 0.0f));
    StepOnline(30);
    EXPECT_EQ(LastPitchKpRaw(), 0);
}

TEST(TopicWiringGimbal, SmallYawOfflineStaysZeroTorque) {
    // 小 Yaw 从未上线 (只注入 Pitch): GYRO 命令也不得出力, feed 报离线
    auto* feed_reader = gimbal_feed_topic.Subscribe();
    // 等前一用例注入的反馈超时离线
    for (int i = 0; i < 2 * DmDriver::OFFLINE_THRESHOLD; ++i) StepMotorTask();
    test::ResetFakeRecords();
    gimbal_cmd_topic.Publish(MakeGyroCmd(10.0f, 0.0f));
    StepMotorTask();
    EXPECT_NEAR(SmallYawTorque(), 0.0f, TORQUE_LSB);
    GimbalFeedData feed{};
    ASSERT_TRUE(feed_reader->Read(feed));
    EXPECT_FALSE(feed.yaw_online);
    EXPECT_FALSE(feed.pitch_online);
}

TEST(TopicWiringGimbal, SmallYawAndPitchDriveTowardImuTarget) {
    auto* feed_reader = gimbal_feed_topic.Subscribe();
    InsData ins{};  // yaw_total 0, pitch 0
    ins_topic.Publish(ins);
    gimbal_cmd_topic.Publish(MakeGyroCmd(10.0f, 5.0f));

    // 刚上线的保持期内零力矩
    test::ResetFakeRecords();
    StepOnline(1);
    EXPECT_NEAR(SmallYawTorque(), 0.0f, TORQUE_LSB);

    StepOnline(30);
    GimbalFeedData feed{};
    ASSERT_TRUE(feed_reader->Read(feed));
    EXPECT_TRUE(feed.yaw_online);
    EXPECT_TRUE(feed.pitch_online);

    test::ResetFakeRecords();
    StepOnline(1);
    // 目标在 IMU 正方向: 力矩 × 方向系数为正
    EXPECT_GT(SMALL_YAW_MOTOR_DIR * SmallYawTorque(), TORQUE_LSB);
    EXPECT_GT(PITCH_MOTOR_DIR * PitchTorque(), TORQUE_LSB);
}

TEST(TopicWiringGimbal, PitchGravityFeedforwardAtTarget) {
    // 误差为 0 时只剩重力前馈 PITCH_GRAVITY_FF × cos(0)
    InsData ins{};
    ins_topic.Publish(ins);
    // 先卸力一拍, 上力边沿清掉上一用例积累的速度环积分
    gimbal_cmd_topic.Publish(GimbalCmdData{});
    StepOnline(1);
    gimbal_cmd_topic.Publish(MakeGyroCmd(0.0f, 0.0f));
    StepOnline(50);
    test::ResetFakeRecords();
    StepOnline(1);
    EXPECT_NEAR(PITCH_MOTOR_DIR * PitchTorque(), PITCH_GRAVITY_FF, 3 * TORQUE_LSB);
}

TEST(TopicWiringGimbal, FeedReportsSmallYawEncoderRel) {
    // 小 Yaw 编码器在中位逆时针 20° 处
    auto* feed_reader = gimbal_feed_topic.Subscribe();
    StepOnline(1, SMALL_YAW_ZERO_DEG + SMALL_YAW_ENCODER_DIR * 20.0f);
    GimbalFeedData feed{};
    ASSERT_TRUE(feed_reader->Read(feed));
    EXPECT_NEAR(feed.small_yaw_rel, 20.0f, 0.05f);
}

TEST(TopicWiringGimbal, ZeroForceSendsZeroTorque) {
    test::ResetFakeRecords();
    GimbalCmdData cmd{};
    gimbal_cmd_topic.Publish(cmd);
    StepOnline(1);
    EXPECT_NEAR(SmallYawTorque(), 0.0f, TORQUE_LSB);
    EXPECT_NEAR(PitchTorque(), 0.0f, TORQUE_LSB);
}

TEST(TopicWiringGimbal, ShootCmdDrivesFrictionAndLoader) {
    test::ResetFakeRecords();
    ShootCmdData cmd{};
    cmd.friction_mode = FrictionMode::ON;
    cmd.load_mode     = LoaderMode::BURST;
    cmd.rest_heat     = 255;
    shoot_cmd_topic.Publish(cmd);
    // 发射电机连续在线满保持期后才出力
    for (uint16_t i = 0; i < Motor<DjiDriver, CascadePid>::ONLINE_HOLD_TICKS; ++i) {
        InjectShootFeedback();
        StepMotorTask();
    }
    test::ResetFakeRecords();
    InjectShootFeedback();
    StepMotorTask();
    // 摩擦轮 M3508 id5/6 → CAN2 0x1FF 偏移 0/2 (对转)
    EXPECT_GT(LastOutput(&FRICTION_CAN_HANDLE, 0x1FF, 0), 0);
    EXPECT_LT(LastOutput(&FRICTION_CAN_HANDLE, 0x1FF, 2), 0);
    // 拨弹盘 DM4310 速度模式: 连发正速度
    EXPECT_GT(LastLoaderVel(), 0.0f);
}

TEST(TopicWiringGimbal, ShootOffSendsZero) {
    test::ResetFakeRecords();
    ShootCmdData cmd{};
    shoot_cmd_topic.Publish(cmd);
    StepMotorTask();
    EXPECT_EQ(LastOutput(&FRICTION_CAN_HANDLE, 0x1FF, 0), 0);
    EXPECT_EQ(LastOutput(&FRICTION_CAN_HANDLE, 0x1FF, 2), 0);
}

}  // namespace
