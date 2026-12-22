#include "motor_task.hpp"
#include "robot_def.hpp"
#include "TaskManager.hpp"
#include "sal_dwt.h"

// 按板型条件编译子系统
// CHASSIS_BOARD: 底盘 + 大 Yaw; GIMBAL_BOARD: 小 Yaw / 两级 Pitch + 发射
// ONE_BOARD (无云台时的架空调试): 底盘 + 大 Yaw + 云台; 发射与舵向 GM6020 在 CAN2 上 ID 冲突, 不运行
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#include "chassis_motors.hpp"
#include "big_yaw_motors.hpp"
static ChassisMotors chassis;
static BigYawMotors  big_yaw;
#endif

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
#include "gimbal_motors.hpp"
static GimbalMotors gimbal;
#endif

#if defined(GIMBAL_BOARD)
#include "shoot_motors.hpp"
static ShootMotors  shoot;
#endif

// driver 头文件 (FlushAll 调用)
#include "dji_driver.hpp"
#include "dm_driver.hpp"
#include "ht_driver.hpp"
#include "lk_driver.hpp"

static DwtInstance motor_dwt;

void MotorTaskStart() {
    // Pre-scheduler: Subscribe + 创建电机 (满足 Topic 时序约束)
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    chassis.Init();
    big_yaw.Init();
#endif
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    gimbal.Init();
#endif
#if defined(GIMBAL_BOARD)
    shoot.Init();
#endif

    static TaskManager motor_task({
        .name       = "motor",
        .stack_size = 2048,
        .priority   = osPriorityNormal,
        .period_ms  = 1,

        .init_func = []() {
            motor_dwt.DwtGetDeltaT();
        },

        .task_func = []() {
            float dt = motor_dwt.DwtGetDeltaT();

            // 全部 1kHz 更新
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
            gimbal.Tick(dt);
#endif
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
            // 大 Yaw 先跑: 底盘本拍要用它的夹角与闭环状态
            big_yaw.Tick(dt, chassis.Wz());
            chassis.Tick(dt, big_yaw.RelDeg(), big_yaw.IsClosedLoop());
#endif
#if defined(GIMBAL_BOARD)
            shoot.Tick(dt);
#endif

            // DM 使能维护 (掉使能后自愈), 再统一 flush 所有驱动类型 (无实例时立即返回)
            DmDriver::MaintainAll();
            DjiDriver::FlushAll();
            DmDriver::FlushAll();
            HtDriver::FlushAll();
            LkDriver::FlushAll();
        },
    });
}
