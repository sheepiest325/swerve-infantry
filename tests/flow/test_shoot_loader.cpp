#include <gtest/gtest.h>

#include "shoot_motors.hpp"
#include "robot_def.hpp"
#include "dji_driver.hpp"
#include "dm_driver.hpp"
#include "fake_sal_test_api.hpp"

#include <cstring>
#include <cstdint>

namespace {

// 摩擦轮 M3508 挂在 CAN2 高位组 (0x1FF): id5/6 → 帧内偏移 0/2
// 拨弹盘已改为 DM4310 独立实例: 速度帧 0x207 (4 字节 float rad/s), 反馈 0x17
constexpr uint8_t FRICTION_L_OFF = 0;
constexpr uint8_t FRICTION_R_OFF = 2;

// flow 测试约束 (设计 6.2): 单二进制单次 Init, 用例按声明顺序构成时间线
ShootMotors& Shoot() {
    static ShootMotors s;
    return s;
}

// 读取最近一次摩擦轮 CAN2 0x1FF 帧中指定偏移的 int16 输出
int16_t LastFrictionOutput(uint8_t byte_offset) {
    for (auto it = test::SentCanFrames().rbegin();
         it != test::SentCanFrames().rend(); ++it) {
        if (it->handle == &hcan2 && it->std_id == 0x1FF)
            return static_cast<int16_t>((it->data[byte_offset] << 8) |
                                        it->data[byte_offset + 1]);
    }
    ADD_FAILURE() << "no CAN2 0x1FF frame recorded";
    return 0;
}

// 读取最近一次拨弹盘 DM 速度帧 (0x207) 的速度设定值 (rad/s, float 小端)
float LastLoaderVel() {
    for (auto it = test::SentCanFrames().rbegin();
         it != test::SentCanFrames().rend(); ++it) {
        if (it->handle == &hcan2 && it->std_id == 0x200u + LOADER_DM_CAN_ID) {
            float v = 0;
            std::memcpy(&v, it->data, sizeof(float));
            return v;
        }
    }
    ADD_FAILURE() << "no CAN2 DM loader (0x207) frame recorded";
    return 0;
}

// 拨弹盘输出轴当前角度 (deg), 每拍随反馈注入
float g_loader_deg = 0.0f;

// 注入拨弹盘 DM 反馈: 输出轴绝对角度 deg → ±12.5rad 量程 16bit POS → D[1..2]
// D[0]=状态|CAN_ID (高4位状态=0 正常, 低4位=0x7), 速度/扭矩/温度置零
void InjectLoaderFeedback() {
    float rad = g_loader_deg * 0.01745329252f;  // DEGREE_2_RAD
    uint16_t pos = mit_codec::FloatToUint(rad, dm_motor::P_MIN, dm_motor::P_MAX, 16);
    uint8_t frame[8] = {0x07,
                        static_cast<uint8_t>(pos >> 8),
                        static_cast<uint8_t>(pos & 0xFF),
                        0, 0, 0, 0, 0};
    test::InjectCanRx(&hcan2, LOADER_DM_MST_ID, frame);
}

// 每拍注入摩擦轮 (rx 0x200+id, 全零 = 静止) 与拨弹盘反馈, 保持电机在线后步进
void PublishAndTick(const ShootCmdData& cmd) {
    const uint8_t zero[8] = {};
    test::InjectCanRx(&hcan2, 0x200u + FRICTION_L_MOTOR_ID, zero);
    test::InjectCanRx(&hcan2, 0x200u + FRICTION_R_MOTOR_ID, zero);
    InjectLoaderFeedback();
    shoot_cmd_topic.Publish(cmd);
    Shoot().Tick(0.001f);
    DjiDriver::FlushAll();
    DmDriver::FlushAll();
}

ShootCmdData MakeCmd(FrictionMode friction, LoaderMode load, uint8_t rest_heat = 255) {
    ShootCmdData cmd{};
    cmd.friction_mode = friction;
    cmd.load_mode     = load;
    cmd.rest_heat     = rest_heat;
    return cmd;
}

TEST(ShootLoader, InitAndAllStopSendsZero) {
    Shoot().Init();
    // 电机连续在线满保持期, 后续用例一使能即出力
    for (uint16_t i = 0; i < Motor<DjiDriver, CascadePid>::ONLINE_HOLD_TICKS; ++i)
        PublishAndTick(MakeCmd(FrictionMode::OFF, LoaderMode::STOP));
    test::ResetFakeRecords();
    PublishAndTick(MakeCmd(FrictionMode::OFF, LoaderMode::STOP));
    EXPECT_EQ(LastFrictionOutput(FRICTION_L_OFF), 0);
    EXPECT_EQ(LastFrictionOutput(FRICTION_R_OFF), 0);
    EXPECT_NEAR(LastLoaderVel(), 0.0f, 1e-3f);  // STOP → 速度设定 0
}

TEST(ShootLoader, FrictionOnSpinsOpposite) {
    test::ResetFakeRecords();
    PublishAndTick(MakeCmd(FrictionMode::ON, LoaderMode::STOP));
    EXPECT_GT(LastFrictionOutput(FRICTION_L_OFF), 0);
    EXPECT_LT(LastFrictionOutput(FRICTION_R_OFF), 0);
    EXPECT_NEAR(LastLoaderVel(), 0.0f, 1e-3f);  // STOP 时拨弹盘零速
}

TEST(ShootLoader, ReverseSpinsLoaderNegative) {
    test::ResetFakeRecords();
    PublishAndTick(MakeCmd(FrictionMode::ON, LoaderMode::REVERSE));
    EXPECT_LT(LastLoaderVel(), 0.0f);  // 反转: 速度设定为负
}

TEST(ShootLoader, SingleShotArmsOnEdgeOnly) {
    // REVERSE → STOP 建立边沿基线 (反馈角度仍为 0)
    PublishAndTick(MakeCmd(FrictionMode::ON, LoaderMode::STOP));

    // STOP → SINGLE 边沿: 目标 = 当前(0) + 36°×1, 角度环输出正速度推进
    test::ResetFakeRecords();
    PublishAndTick(MakeCmd(FrictionMode::ON, LoaderMode::SINGLE));
    EXPECT_GT(LastLoaderVel(), 0.0f);

    // 电机转过一发还多 (50° > 36°), 继续保持 SINGLE:
    // 目标只在边沿设定一次, 不得随电机转动被推高 (回归: 单发变无限连转)
    g_loader_deg = 50.0f;
    test::ResetFakeRecords();
    PublishAndTick(MakeCmd(FrictionMode::ON, LoaderMode::SINGLE));
    EXPECT_LT(LastLoaderVel(), 0.0f)
        << "SINGLE 持续期间目标被重设, 单发退化为连转";
}

TEST(ShootLoader, HeatZeroStopsLoaderAndDropsQueuedShot) {
    // 剩余热量 0: 拨弹盘立即停转 (SINGLE 仍在保持)
    test::ResetFakeRecords();
    PublishAndTick(MakeCmd(FrictionMode::ON, LoaderMode::SINGLE, 0));
    EXPECT_NEAR(LastLoaderVel(), 0.0f, 1e-3f);

    // 热量恢复: 锁定期间滞留的角度目标必须已被丢弃(目标=当前位置), 不允许补射
    // total_angle 停在 50°, 目标已收敛到此, 误差≈0 → 速度≈0
    test::ResetFakeRecords();
    PublishAndTick(MakeCmd(FrictionMode::ON, LoaderMode::SINGLE, 255));
    EXPECT_NEAR(LastLoaderVel(), 0.0f, 0.5f)
        << "热量恢复瞬间补射了锁定期间排队的弹丸";
}

TEST(ShootLoader, BurstSpinsLoaderPositive) {
    test::ResetFakeRecords();
    PublishAndTick(MakeCmd(FrictionMode::ON, LoaderMode::BURST));
    EXPECT_GT(LastLoaderVel(), 0.0f);
}

TEST(ShootLoader, ReverseAllowedEvenAtZeroHeat) {
    // 退弹不受热量保护限制 (rest_heat==0 && mode!=REVERSE 才停转)
    test::ResetFakeRecords();
    PublishAndTick(MakeCmd(FrictionMode::ON, LoaderMode::REVERSE, 0));
    EXPECT_LT(LastLoaderVel(), 0.0f);
}

}  // namespace
