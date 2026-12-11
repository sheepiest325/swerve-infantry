#include <gtest/gtest.h>

#include "TaskManager.hpp"
#include "robot_task.hpp"
#include "robot_topics.hpp"
#include "robot_def.hpp"

#include "remote_task.hpp"
#include "vision_task.hpp"
#include "ins_task.hpp"
#include "referee_task.hpp"
#include "comm_task.hpp"

#include <cstdint>

// 单板构建: 裁判数据来自本板 referee_topic (test_robot_task_modes 覆盖云台板的转发路径)
#if !defined(ONE_BOARD)
#error "test_robot_task_referee_one must be built with -DONE_BOARD"
#endif

static bool g_referee_online = false;

bool RemoteIsOnline() { return true; }
bool InsIsReady() { return true; }
bool VisionIsOnline() { return false; }
bool RefereeIsOnline() { return g_referee_online; }
bool CommIsOnline() { return false; }

namespace {

// flow 测试约束: 单二进制单次 init, 用例按声明顺序构成时间线

TopicReader<ShootCmdData>*   shoot_out   = nullptr;
TopicReader<VisionCmdData>*  vision_out  = nullptr;
TopicReader<ChassisCmdData>* chassis_out = nullptr;

void Step() {
    remote::Dt7Data rc{};
    rc.sw_r = remote::SwitchPos::MID;
    rc.sw_l = remote::SwitchPos::MID;
    remote_topic.Publish(rc);
    test::StepTask("robot");
}

// 蓝方 103 号, 热量上限 240、当前 40, 功率上限 55 W, 缓冲 42 J
referee::RefereeData BlueReferee(float bullet_speed) {
    referee::RefereeData d{};
    d.robot_status.robot_id                  = 103;
    d.robot_status.shooter_barrel_heat_limit = 240;
    d.robot_status.chassis_power_limit       = 55;
    d.power_heat.shooter_17mm_barrel_heat    = 40;
    d.power_heat.buffer_energy               = 42;
    d.shoot_data.initial_speed               = bullet_speed;
    return d;
}

TEST(RobotTaskRefereeOne, StartRegistersAndInits) {
    shoot_out   = shoot_cmd_topic.Subscribe();
    vision_out  = vision_cmd_topic.Subscribe();
    chassis_out = chassis_cmd_topic.Subscribe();
    ASSERT_NE(chassis_out, nullptr);
    RobotTaskStart();
    test::RunTaskInit("robot");
}

TEST(RobotTaskRefereeOne, OfflineDataIgnored) {
    // 裁判离线时 referee_topic 里的数据不用
    referee_topic.Publish(BlueReferee(0.0f));
    Step();
    EXPECT_EQ(shoot_out->Latest().rest_heat, 255);
    EXPECT_EQ(vision_out->Latest().enemy_color, vision::EnemyColor::UNKNOWN);
    EXPECT_FLOAT_EQ(chassis_out->Latest().power_limit, ChassisCmdData{}.power_limit);
}

TEST(RobotTaskRefereeOne, OnlineFillsHeatColorPower) {
    g_referee_online = true;
    // 还没发过弹 (实测弹速 0): 弹速保持默认值
    referee_topic.Publish(BlueReferee(0.0f));
    Step();
    EXPECT_EQ(shoot_out->Latest().rest_heat, 200);
    EXPECT_EQ(vision_out->Latest().enemy_color, vision::EnemyColor::RED);
    EXPECT_FLOAT_EQ(vision_out->Latest().bullet_speed, VISION_BULLET_SPEED);
    EXPECT_FLOAT_EQ(chassis_out->Latest().power_limit, 55.0f);
    EXPECT_FLOAT_EQ(chassis_out->Latest().buffer_energy, 42.0f);

    referee_topic.Publish(BlueReferee(16.2f));
    Step();
    EXPECT_FLOAT_EQ(vision_out->Latest().bullet_speed, 16.2f);
}

TEST(RobotTaskRefereeOne, DropoutKeepsLastValues) {
    g_referee_online = false;
    Step();
    EXPECT_EQ(shoot_out->Latest().rest_heat, 200);
    EXPECT_EQ(vision_out->Latest().enemy_color, vision::EnemyColor::RED);
    EXPECT_FLOAT_EQ(vision_out->Latest().bullet_speed, 16.2f);
    // 功率字段不锁存, 离线回到 ChassisCmdData 默认值 (与底盘板 comm_task 一致)
    EXPECT_FLOAT_EQ(chassis_out->Latest().power_limit, ChassisCmdData{}.power_limit);
}

}  // namespace
