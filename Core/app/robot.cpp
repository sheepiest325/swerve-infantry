#include "log.h"

#include "robot_def.hpp"
#include "ins_task.hpp"
#include "remote_task.hpp"
#include "motor_task.hpp"
#include "daemon_task.hpp"
#include "comm_task.hpp"
#include "vision_task.hpp"
#include "referee_task.hpp"
#include "robot_task.hpp"
#include "vofa_task.hpp"

// ============================================================
// RobotInit — C++ 侧唯一入口, 由 main.c 在 osKernelStart() 前调用
// ============================================================

extern "C" void RobotInit() {
    BSPLogInit();

#if defined(ONE_BOARD)
    // 单板: 全部任务, 无需双板通信
    InsTaskStart();
    RemoteInit();
    MotorTaskStart();
    VisionTaskStart();
    RefereeInit();
    VideoLinkInit();
    RobotTaskStart();
#elif defined(GIMBAL_BOARD)
    // 云台板: IMU + 遥控器 + 云台/发射电机 + 双板通信 + 视觉 + 图传
    InsTaskStart();
    RemoteInit();
    MotorTaskStart();
    CommTaskStart();
    VisionTaskStart();
    VideoLinkInit();
    RobotTaskStart();
#elif defined(CHASSIS_BOARD)
    // 底盘板: 底盘电机 + 双板通信 + 裁判系统 (IMU/遥控器数据由云台板转发)
    MotorTaskStart();
    CommTaskStart();
    RefereeInit();
#endif
    DaemonTaskStart();
    VofaTaskStart();
}
