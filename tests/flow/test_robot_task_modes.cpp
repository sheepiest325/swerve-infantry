#include <gtest/gtest.h>

#include "TaskManager.hpp"
#include "robot_task.hpp"
#include "robot_topics.hpp"
#include "math.hpp"
#include "robot_def.hpp"

#include "remote_task.hpp"
#include "vision_task.hpp"
#include "ins_task.hpp"
#include "comm_task.hpp"

#include <cstdint>

// 云台板构建: 裁判数据来自底盘板经双板通信转发的 board_comm_topic
#if !defined(GIMBAL_BOARD)
#error "test_robot_task_modes must be built with -DGIMBAL_BOARD"
#endif

// ======================== 联机状态桩 ========================
// robot_task.cpp 引用的跨 TU helper 在此用可控开关替换 (链接期替换真 task 实现)

static bool g_remote_online  = false;
static bool g_ins_ready      = true;
static bool g_vision_online  = false;
static bool g_comm_online    = false;

bool RemoteIsOnline() { return g_remote_online; }
bool InsIsReady() { return g_ins_ready; }
bool VisionIsOnline() { return g_vision_online; }
bool CommIsOnline() { return g_comm_online; }

namespace {

using remote::SwitchPos;

// flow 测试约束 (设计 6.2): 单二进制单次 init, 用例按声明顺序构成时间线

TopicReader<GimbalCmdData>*  gimbal_out  = nullptr;
TopicReader<ChassisCmdData>* chassis_out = nullptr;
TopicReader<ShootCmdData>*   shoot_out   = nullptr;
TopicReader<VisionCmdData>*  vision_out  = nullptr;

remote::Dt7Data MakeRc(SwitchPos sw_r, SwitchPos sw_l = SwitchPos::MID) {
    remote::Dt7Data rc{};
    rc.sw_r = sw_r;
    rc.sw_l = sw_l;
    return rc;
}

void PublishRcAndStep(const remote::Dt7Data& rc) {
    remote_topic.Publish(rc);
    test::StepTask("robot");
}

// Latest(): 非消费式读取, 同一周期可多次断言
GimbalCmdData  Gimbal()    { return gimbal_out->Latest(); }
ChassisCmdData Chassis()   { return chassis_out->Latest(); }
ShootCmdData   ShootCmd()  { return shoot_out->Latest(); }
VisionCmdData  VisionCmd() { return vision_out->Latest(); }

// 底盘板转发来的裁判数据: 热量上限 100、当前 30 (剩余 70), 红方 3 号, 实测弹速 15.5 m/s
Chassis2GimbalData ForwardedReferee(bool referee_online) {
    Chassis2GimbalData d{};
    d.shooter_heat_limit = 100;
    d.shooter_17mm_heat  = 30;
    d.robot_id           = 3;
    d.bullet_speed       = 15.5f;
    d.referee_online     = referee_online ? 1 : 0;
    return d;
}

TEST(RobotTaskModes, StartRegistersAndInits) {
    gimbal_out  = gimbal_cmd_topic.Subscribe();
    chassis_out = chassis_cmd_topic.Subscribe();
    shoot_out   = shoot_cmd_topic.Subscribe();
    vision_out  = vision_cmd_topic.Subscribe();
    ASSERT_NE(gimbal_out, nullptr);
    ASSERT_NE(vision_out, nullptr);

    RobotTaskStart();
    ASSERT_EQ(test::TaskRegistry().size(), 1u);
    EXPECT_EQ(test::TaskRegistry()[0].name, "robot");
    test::RunTaskInit("robot");
    // 小 Yaw、二级 Pitch 在线 (离线时目标跟随反馈, 见 YawOfflineTargetTracksFeed / PitchOfflineTargetTracksFeed)
    GimbalFeedData feed{};
    feed.yaw_online   = true;
    feed.pitch_online = true;
    gimbal_feed_topic.Publish(feed);
}

TEST(RobotTaskModes, RemoteOfflineForcesZeroForce) {
    g_remote_online = false;
    PublishRcAndStep(MakeRc(SwitchPos::MID));
    EXPECT_EQ(Gimbal().mode, GimbalMode::ZERO_FORCE);
    EXPECT_EQ(Chassis().mode, ChassisMode::ZERO_FORCE);
    // 裁判系统从未上线: 视为台架调试, 不限热量; 视觉拿不到颜色, 弹速用默认值
    EXPECT_EQ(ShootCmd().rest_heat, 255);
    EXPECT_EQ(ShootCmd().friction_mode, FrictionMode::OFF);
    EXPECT_EQ(VisionCmd().enemy_color, vision::EnemyColor::UNKNOWN);
    EXPECT_FLOAT_EQ(VisionCmd().bullet_speed, VISION_BULLET_SPEED);
}

TEST(RobotTaskModes, SwitchDownIsZeroForce) {
    g_remote_online = true;
    PublishRcAndStep(MakeRc(SwitchPos::DOWN));
    EXPECT_EQ(Gimbal().mode, GimbalMode::ZERO_FORCE);
    EXPECT_EQ(Chassis().mode, ChassisMode::ZERO_FORCE);
}

TEST(RobotTaskModes, SwitchMidIsGyroNoFollow) {
    PublishRcAndStep(MakeRc(SwitchPos::MID));
    EXPECT_EQ(Gimbal().mode, GimbalMode::GYRO_MODE);
    EXPECT_EQ(Chassis().mode, ChassisMode::NO_FOLLOW);
    EXPECT_EQ(VisionCmd().aim_mode, vision::AimMode::OFF);
}

TEST(RobotTaskModes, InsNotReadyBlocksGyroMode) {
    // IMU 初始化失败时禁止云台上力, 底盘不受影响
    g_ins_ready = false;
    PublishRcAndStep(MakeRc(SwitchPos::MID));
    EXPECT_EQ(Gimbal().mode, GimbalMode::ZERO_FORCE);
    EXPECT_EQ(Chassis().mode, ChassisMode::NO_FOLLOW);
    g_ins_ready = true;
}

TEST(RobotTaskModes, SlowRemoteDoesNotFlapMode) {
    // 遥控 ~70Hz < 任务 200Hz: 只发一帧, 连续步进 4 次, 模式必须保持
    // (回归: 无新数据时若用局部零值会抖回 ZERO_FORCE)
    PublishRcAndStep(MakeRc(SwitchPos::MID));
    test::StepTask("robot", 4);
    EXPECT_EQ(Gimbal().mode, GimbalMode::GYRO_MODE);
    EXPECT_EQ(Chassis().mode, ChassisMode::NO_FOLLOW);
}

TEST(RobotTaskModes, InvalidSwitchValueIsZeroForce) {
    // 非法拨杆原始值 0 (协议层透传) 落入 default 分支
    PublishRcAndStep(MakeRc(static_cast<SwitchPos>(0)));
    EXPECT_EQ(Gimbal().mode, GimbalMode::ZERO_FORCE);
    EXPECT_EQ(Chassis().mode, ChassisMode::ZERO_FORCE);
}

TEST(RobotTaskModes, VisionTakeoverSetsAbsoluteTargets) {
    g_vision_online = true;
    vision::VisionRxData v{};
    v.control = 1;
    v.yaw   = 0.5f;    // rad
    v.pitch = -0.2f;   // rad
    vision_topic.Publish(v);
    PublishRcAndStep(MakeRc(SwitchPos::UP));
    EXPECT_EQ(Gimbal().mode, GimbalMode::GYRO_MODE);
    EXPECT_NEAR(Gimbal().yaw, 0.5f * math::RAD_2_DEGREE, 1e-3f);
    EXPECT_NEAR(Gimbal().pitch, -0.2f * math::RAD_2_DEGREE, 1e-3f);
    EXPECT_EQ(VisionCmd().aim_mode, vision::AimMode::AUTO_AIM);
}

TEST(RobotTaskModes, StickIntegratesTargetWhenNoVision) {
    g_vision_online = false;
    float yaw_before = Gimbal().yaw;
    auto rc = MakeRc(SwitchPos::MID);
    rc.ch_l_x = 660;  // 满杆右推: 俯视顺时针 200 deg/s × 5 ms = 1°/步, IMU yaw 逆时针正
    PublishRcAndStep(rc);
    EXPECT_NEAR(Gimbal().yaw, yaw_before - 1.0f, 1e-3f);
    EXPECT_EQ(VisionCmd().aim_mode, vision::AimMode::OFF);
}

TEST(RobotTaskModes, VisionYawTakesShortArcInMultiTurnFrame) {
    // IMU 多圈 yaw 在 725° (单圈 5°), 视觉给单圈 10°: 目标 730°, 不得回到 10° 转两圈
    GimbalFeedData feed{};
    feed.yaw_total    = 725.0f;
    feed.yaw_online   = true;
    feed.pitch_online = true;
    gimbal_feed_topic.Publish(feed);
    g_vision_online = true;
    vision::VisionRxData v{};
    v.control = 1;
    v.yaw     = 10.0f * math::DEGREE_2_RAD;
    vision_topic.Publish(v);
    PublishRcAndStep(MakeRc(SwitchPos::UP));
    EXPECT_NEAR(Gimbal().yaw, 730.0f, 1e-2f);
    g_vision_online = false;
    feed.yaw_total = 0.0f;
    gimbal_feed_topic.Publish(feed);
}

TEST(RobotTaskModes, YawOfflineTargetTracksFeed) {
    // 大 Yaw 掉线: 目标跟随反馈, 摇杆不累加; 恢复后从当前反馈起步
    GimbalFeedData feed{};
    feed.yaw_total    = 123.0f;
    feed.yaw_online   = false;
    feed.pitch_online = true;
    gimbal_feed_topic.Publish(feed);
    auto rc = MakeRc(SwitchPos::MID);
    rc.ch_l_x = 660;
    PublishRcAndStep(rc);
    EXPECT_NEAR(Gimbal().yaw, 123.0f, 1e-3f);

    feed.yaw_online = true;
    gimbal_feed_topic.Publish(feed);
    PublishRcAndStep(rc);
    EXPECT_NEAR(Gimbal().yaw, 123.0f - 1.0f, 1e-3f);
}

TEST(RobotTaskModes, PitchOfflineTargetTracksFeed) {
    // 二级 Pitch 掉线: 目标跟随 IMU pitch, 摇杆不累加; 恢复后从当前反馈起步
    GimbalFeedData feed{};
    feed.pitch        = 10.0f;
    feed.yaw_online   = true;
    feed.pitch_online = false;
    gimbal_feed_topic.Publish(feed);
    auto rc = MakeRc(SwitchPos::MID);
    rc.ch_l_y = 660;  // 满杆上推: 抬头 PITCH_SENSITIVITY deg/s
    PublishRcAndStep(rc);
    PublishRcAndStep(rc);
    EXPECT_NEAR(Gimbal().pitch, 10.0f, 1e-3f);

    feed.pitch_online = true;
    gimbal_feed_topic.Publish(feed);
    PublishRcAndStep(rc);
    EXPECT_NEAR(Gimbal().pitch, 10.0f + PITCH_SENSITIVITY * 0.005f, 1e-3f);  // robot_task 5 ms 一拍
}

TEST(RobotTaskModes, ChassisCmdCarriesStickAndSmallYaw) {
    // 小 Yaw 相对角与闭环状态原样转给底盘 (双板时经 comm_task 送到底盘板)
    GimbalFeedData feed{};
    feed.small_yaw_rel = 12.5f;
    feed.yaw_online    = true;
    feed.pitch_online  = true;
    gimbal_feed_topic.Publish(feed);

    auto rc = MakeRc(SwitchPos::UP);
    rc.ch_r_y = 660;   // 满杆前推
    rc.ch_r_x = 660;   // 满杆右推 → 底盘 y 左正, 取负
    PublishRcAndStep(rc);
    EXPECT_EQ(Chassis().mode, ChassisMode::FOLLOW_GIMBAL_YAW);
    EXPECT_NEAR(Chassis().vx, CHASSIS_RC_MAX_V, 1e-4f);
    EXPECT_NEAR(Chassis().vy, -CHASSIS_RC_MAX_V, 1e-4f);
    EXPECT_NEAR(Chassis().small_yaw_rel, 12.5f, 1e-4f);
    EXPECT_TRUE(Chassis().small_yaw_online);

    // 左拨杆上 = 小陀螺, 优先于跟随
    PublishRcAndStep(MakeRc(SwitchPos::UP, SwitchPos::UP));
    EXPECT_EQ(Chassis().mode, ChassisMode::ROTATE);

    // 摇杆死区内为 0
    rc.ch_r_y = CHASSIS_RC_DEADBAND - 1;
    rc.ch_r_x = 0;
    PublishRcAndStep(rc);
    EXPECT_EQ(Chassis().vx, 0.0f);

    feed.yaw_online = false;
    gimbal_feed_topic.Publish(feed);
    PublishRcAndStep(MakeRc(SwitchPos::MID));
    EXPECT_FALSE(Chassis().small_yaw_online);
    feed.yaw_online = true;
    gimbal_feed_topic.Publish(feed);
}

TEST(RobotTaskModes, Pitch1StowsOnLeftSwitchDown) {
    // 左拨杆下趴下, 其余抬起; 底盘模式不受影响 (右上 + 左下 = 趴下 + 跟随)
    PublishRcAndStep(MakeRc(SwitchPos::MID, SwitchPos::MID));
    EXPECT_EQ(Gimbal().pitch1, Pitch1Pos::RAISED);
    PublishRcAndStep(MakeRc(SwitchPos::MID, SwitchPos::UP));
    EXPECT_EQ(Gimbal().pitch1, Pitch1Pos::RAISED);
    PublishRcAndStep(MakeRc(SwitchPos::UP, SwitchPos::DOWN));
    EXPECT_EQ(Gimbal().pitch1, Pitch1Pos::STOW);
    EXPECT_EQ(Chassis().mode, ChassisMode::FOLLOW_GIMBAL_YAW);
    PublishRcAndStep(MakeRc(SwitchPos::MID, SwitchPos::DOWN));
    EXPECT_EQ(Gimbal().pitch1, Pitch1Pos::STOW);
    EXPECT_EQ(Chassis().mode, ChassisMode::NO_FOLLOW);
    // 左右都下: 一级 Pitch 也失能, 全车无力
    PublishRcAndStep(MakeRc(SwitchPos::DOWN, SwitchPos::DOWN));
    EXPECT_EQ(Gimbal().pitch1, Pitch1Pos::OFF);
    EXPECT_EQ(Gimbal().mode, GimbalMode::ZERO_FORCE);
    EXPECT_EQ(Chassis().mode, ChassisMode::ZERO_FORCE);
    // 右下 + 左中: 一级 Pitch 仍抬起保持
    PublishRcAndStep(MakeRc(SwitchPos::DOWN, SwitchPos::MID));
    EXPECT_EQ(Gimbal().pitch1, Pitch1Pos::RAISED);

    g_remote_online = false;
    PublishRcAndStep(MakeRc(SwitchPos::MID, SwitchPos::DOWN));
    EXPECT_EQ(Gimbal().pitch1, Pitch1Pos::RAISED);
    g_remote_online = true;
}

TEST(RobotTaskModes, StowedPitchLocksLevel) {
    // 趴下时二级 Pitch 锁水平: 摇杆推满也不动 pitch, yaw 仍可控
    g_vision_online = false;
    auto rc = MakeRc(SwitchPos::UP, SwitchPos::DOWN);
    rc.ch_l_y = 660;
    rc.ch_l_x = 660;
    PublishRcAndStep(rc);
    const float yaw0 = Gimbal().yaw;
    test::StepTask("robot", 20);
    PublishRcAndStep(rc);
    EXPECT_FLOAT_EQ(Gimbal().pitch, 0.0f);
    EXPECT_LT(Gimbal().yaw, yaw0);
}

TEST(RobotTaskModes, DialControlsLoader) {
    auto rc = MakeRc(SwitchPos::MID, SwitchPos::UP);

    rc.dial = -660;  // 下压连发
    PublishRcAndStep(rc);
    EXPECT_EQ(ShootCmd().friction_mode, FrictionMode::ON);
    EXPECT_EQ(ShootCmd().load_mode, LoaderMode::BURST);

    rc.dial = 660;   // 上抬退弹
    PublishRcAndStep(rc);
    EXPECT_EQ(ShootCmd().load_mode, LoaderMode::REVERSE);

    rc.dial = 0;     // 回中停止
    PublishRcAndStep(rc);
    EXPECT_EQ(ShootCmd().load_mode, LoaderMode::STOP);

    rc.sw_l = SwitchPos::MID;  // 摩擦轮关: 全部回默认
    PublishRcAndStep(rc);
    EXPECT_EQ(ShootCmd().friction_mode, FrictionMode::OFF);
    EXPECT_EQ(ShootCmd().load_mode, LoaderMode::STOP);
}

TEST(RobotTaskModes, SwitchDownBlocksShooting) {
    // 右拨杆下位整车卸力: 左拨杆上位、拨轮下压也不开摩擦轮、不拨弹
    auto rc = MakeRc(SwitchPos::DOWN, SwitchPos::UP);
    rc.dial = -660;
    PublishRcAndStep(rc);
    EXPECT_EQ(Gimbal().mode, GimbalMode::ZERO_FORCE);
    EXPECT_EQ(ShootCmd().friction_mode, FrictionMode::OFF);
    EXPECT_EQ(ShootCmd().load_mode, LoaderMode::STOP);

    // 非法拨杆值同样不发射
    rc.sw_r = static_cast<SwitchPos>(0);
    PublishRcAndStep(rc);
    EXPECT_EQ(ShootCmd().friction_mode, FrictionMode::OFF);
}

TEST(RobotTaskModes, ForwardedRefereeNeedsCommAndChassisReferee) {
    // 双板通信在线、但底盘板裁判不在线: 转发来的字段不可用
    g_comm_online = true;
    board_comm_topic.Publish(ForwardedReferee(false));
    PublishRcAndStep(MakeRc(SwitchPos::MID));
    EXPECT_EQ(ShootCmd().rest_heat, 255);
    EXPECT_EQ(VisionCmd().enemy_color, vision::EnemyColor::UNKNOWN);

    // 底盘板裁判在线、但双板通信不在线 (board_comm_topic 里是旧数据)
    g_comm_online = false;
    board_comm_topic.Publish(ForwardedReferee(true));
    PublishRcAndStep(MakeRc(SwitchPos::MID));
    EXPECT_EQ(ShootCmd().rest_heat, 255);
    EXPECT_EQ(VisionCmd().enemy_color, vision::EnemyColor::UNKNOWN);
    EXPECT_FLOAT_EQ(VisionCmd().bullet_speed, VISION_BULLET_SPEED);
}

TEST(RobotTaskModes, HeatLatchSurvivesRefereeDropout) {
    // 两者都在线: rest = heat_limit - heat = 100 - 30 = 70; 红方 → 敌方蓝; 弹速用实测值
    g_comm_online = true;
    board_comm_topic.Publish(ForwardedReferee(true));
    PublishRcAndStep(MakeRc(SwitchPos::MID));
    EXPECT_EQ(ShootCmd().rest_heat, 70);
    EXPECT_EQ(VisionCmd().enemy_color, vision::EnemyColor::BLUE);
    EXPECT_FLOAT_EQ(VisionCmd().bullet_speed, 15.5f);

    // 比赛中底盘板裁判链路闪断: 锁存最后一次真实值, 不得回跳 255 绕过热量保护
    board_comm_topic.Publish(ForwardedReferee(false));
    PublishRcAndStep(MakeRc(SwitchPos::MID));
    EXPECT_EQ(ShootCmd().rest_heat, 70);
    EXPECT_EQ(VisionCmd().enemy_color, vision::EnemyColor::BLUE);
    EXPECT_FLOAT_EQ(VisionCmd().bullet_speed, 15.5f);

    // 双板通信断开同样锁存
    g_comm_online = false;
    board_comm_topic.Publish(ForwardedReferee(true));
    PublishRcAndStep(MakeRc(SwitchPos::MID));
    EXPECT_EQ(ShootCmd().rest_heat, 70);
}

}  // namespace
