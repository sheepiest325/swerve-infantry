#include "motor_task.hpp"
#include "robot_def.hpp"
#include "TaskManager.hpp"
#include "sal_dwt.h"

// 拨盘台架测试 (仅 test/loader-spin 分支): ONE_BOARD 下只创建拨盘 DM4310,
// 上电即按 LOADER_SPIN_TEST_SPEED 恒速转, 不看遥控器; 底盘 / 大 Yaw / 云台电机不创建, 不会动
#if defined(ONE_BOARD)
#define LOADER_SPIN_TEST
#endif

#if defined(LOADER_SPIN_TEST)
#include "dm_driver.hpp"
// 输出轴速度 (deg/s), 360 = 1 圈/秒; 正常连发为 LOADER_BURST_SPEED
static constexpr float LOADER_SPIN_TEST_SPEED = 360.0f;
static DmDriver* loader_test = nullptr;
#else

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

#endif // LOADER_SPIN_TEST

// driver 头文件 (FlushAll 调用)
#include "dji_driver.hpp"
#include "dm_driver.hpp"
#include "ht_driver.hpp"
#include "lk_driver.hpp"

static DwtInstance motor_dwt;

void MotorTaskStart() {
    // Pre-scheduler: Subscribe + 创建电机 (满足 Topic 时序约束)
#if defined(LOADER_SPIN_TEST)
    {
        DmDriverConfig cfg{};
        cfg.can_handle = &LOADER_CAN_HANDLE;
        cfg.tx_id      = LOADER_DM_TX_ID;   // 0x207 速度帧
        cfg.rx_id      = LOADER_DM_MST_ID;  // 0x17 反馈
        cfg.cmd_id     = LOADER_DM_CMD_ID;
        cfg.mode       = DmControlMode::VELOCITY;
        loader_test = new DmDriver(cfg);    // 构造即发使能帧
    }
#else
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
#endif

    static TaskManager motor_task({
        .name       = "motor",
        .stack_size = 512,
        .priority   = osPriorityNormal,
        .period_ms  = 1,

        .init_func = []() {
            motor_dwt.DwtGetDeltaT();
        },

        .task_func = []() {
            float dt = motor_dwt.DwtGetDeltaT();

#if defined(LOADER_SPIN_TEST)
            (void)dt;
            loader_test->TickOffline();
            // 每拍都发: 达妙通讯丢失保护收不到指令会退出使能
            loader_test->SetOutput(LOADER_SPIN_TEST_SPEED);
#else
            // 全部 1kHz 更新
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
            gimbal.Tick(dt);
#endif
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
            // 大 Yaw 先跑: 底盘本拍要用它的夹角与闭环状态
            big_yaw.Tick(dt);
            chassis.Tick(dt, big_yaw.RelDeg(), big_yaw.IsClosedLoop());
#endif
#if defined(GIMBAL_BOARD)
            shoot.Tick(dt);
#endif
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
