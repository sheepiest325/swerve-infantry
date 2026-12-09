#include <gtest/gtest.h>

#include "TaskManager.hpp"
#include "can.h"
#include "motor_task.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"
#include "sal_dwt.h"
#include "fake_sal_test_api.hpp"

#include <cstdint>
#include <cstring>

// GIMBAL_BOARD 构建 (CMake 注入): motor_task 跑云台 + 发射
#if !defined(GIMBAL_BOARD)
#error "test_topic_wiring_gimbal must be built with -DGIMBAL_BOARD"
#endif

namespace {

// flow 测试约束: 单二进制单次 init, 用例按声明顺序执行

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

// 拨弹盘 DM 速度帧 (4 字节 float rad/s)
float LastLoaderVel() {
    for (auto it = test::SentCanFrames().rbegin();
         it != test::SentCanFrames().rend(); ++it) {
        if (it->handle == &LOADER_CAN_HANDLE && it->std_id == LOADER_DM_TX_ID &&
            !(it->data[0] == 0xFF && it->data[1] == 0xFF)) {
            float v = 0;
            std::memcpy(&v, it->data, sizeof(float));
            return v;
        }
    }
    ADD_FAILURE() << "no DM loader frame";
    return 0;
}

void StepMotorTask() {
    test::AdvanceTimeMs(1);
    test::StepTask("motor");
}

TEST(TopicWiringGimbal, MotorTaskRegistersAndInits) {
    DwtInstance::DwtInit(168);
    MotorTaskStart();  // GIMBAL_BOARD: 云台 (大 Yaw DM4310 + Pitch) + 发射, CAN ID 无冲突
    bool has_motor = false;
    for (auto& t : test::TaskRegistry()) has_motor |= (t.name == "motor");
    ASSERT_TRUE(has_motor);
    test::RunTaskInit("motor");
}

TEST(TopicWiringGimbal, ShootCmdDrivesFrictionAndLoader) {
    test::ResetFakeRecords();
    ShootCmdData cmd{};
    cmd.friction_mode = FrictionMode::ON;
    cmd.load_mode     = LoaderMode::BURST;
    cmd.rest_heat     = 255;
    shoot_cmd_topic.Publish(cmd);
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
