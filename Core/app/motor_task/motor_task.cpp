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
#include "math.hpp"
#include <cmath>
// 输出轴速度 (deg/s), 360 = 1 圈/秒; 正常连发为 LOADER_BURST_SPEED
// 2026-12-10 手转实测: 顺时针转时编码器角减小, 故负速度 = 顺时针
static constexpr float LOADER_SPIN_TEST_SPEED = -720.0f;
// 0 = 失能只读编码器 (手转查方向), 1 = 恒速转
#define LOADER_SPIN_TEST_RUN 1
static DmDriver* loader_test = nullptr;

// 堵转判定: 电机在线满 STALL_GRACE_MS 后, 实测速度连续 STALL_TIME_MS 低于目标的 STALL_RATIO
// 用比例判定: 反馈速度量程 (v_max) 若与电机设置不符只会整体缩放, 不至于误判
// 判为堵转或电机报故障 (过温/过流等) → 失能并锁存到复位, 蜂鸣器响一声
// 卡死 0.5 s 才断: 短暂卡顿 (弹丸挤压) 不误触发, 又不至于长时间堵转发热
static constexpr uint16_t STALL_GRACE_MS = 500;
static constexpr uint16_t STALL_TIME_MS  = 500;
static constexpr float    STALL_RATIO    = 0.1f;
static uint16_t online_ms = 0;
static uint16_t stall_ms  = 0;

// 蜂鸣器 TIM4 CH3: 定时器 1 MHz (PSC 167 @ 168 MHz), ARR 369 → 约 2.7 kHz
#include "sal_pwm.h"
static constexpr uint32_t BUZZER_PERIOD  = 369;
static constexpr uint16_t BUZZER_BEEP_MS = 200;
static sal::PwmInstance* buzzer = nullptr;
static uint16_t beep_ms = 0;

// 调试器观测 (运行中直接读内存): 反馈原始位置 rad / 速度 rad/s / 多圈角 deg / 在线 / 堵转锁存
extern "C" {
volatile float    loader_dbg_pos_rad   = 0;
volatile float    loader_dbg_vel_rad_s = 0;
volatile float    loader_dbg_total_deg = 0;
volatile uint32_t loader_dbg_online    = 0;
volatile uint32_t loader_dbg_stalled   = 0;  // 1 = 堵转, 2 = 电机故障
}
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
#if !LOADER_SPIN_TEST_RUN
        loader_test->SendModeCmd(DmModeCmd::RESET_MODE);  // 立即失能, 不转
#endif
        buzzer = new sal::PwmInstance({&htim4, TIM_CHANNEL_3});
        buzzer->SetPeriod(BUZZER_PERIOD);
        buzzer->SetCompare(0);
        buzzer->Start();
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
#if LOADER_SPIN_TEST_RUN
            if (loader_dbg_stalled == 0) {
                const bool online = loader_test->IsOnline();
                online_ms = online ? (online_ms < STALL_GRACE_MS ? online_ms + 1 : online_ms) : 0;
                const float target_rad_s = LOADER_SPIN_TEST_SPEED * math::DEGREE_2_RAD;
                const bool slow = std::fabs(loader_test->DmMeasure().velocity) <
                                  STALL_RATIO * std::fabs(target_rad_s);
                stall_ms = (online_ms >= STALL_GRACE_MS && slow)
                         ? (stall_ms < STALL_TIME_MS ? stall_ms + 1 : stall_ms) : 0;

                if (online && loader_test->IsFaulted())
                    loader_dbg_stalled = 2;
                else if (stall_ms >= STALL_TIME_MS)
                    loader_dbg_stalled = 1;

                if (loader_dbg_stalled != 0) {
                    // RESET 同时清 want_enable_, MaintainAll 不会再自动重使能
                    loader_test->SendModeCmd(DmModeCmd::RESET_MODE);
                    beep_ms = BUZZER_BEEP_MS;
                } else {
                    // 每拍都发: 达妙通讯丢失保护收不到指令会退出使能
                    loader_test->SetOutput(LOADER_SPIN_TEST_SPEED);
                }
            }
            // 蜂鸣器: 50% 占空比响 BUZZER_BEEP_MS
            if (beep_ms > 0) {
                buzzer->SetCompare(--beep_ms > 0 ? BUZZER_PERIOD / 2 : 0);
            }
#else
            // 只读编码器: 每 10 ms 发一次失能帧, 电机回一帧反馈; 失能后可手转
            static uint16_t poll_cnt = 0;
            if (++poll_cnt >= 10) {
                poll_cnt = 0;
                loader_test->SendModeCmd(DmModeCmd::RESET_MODE);
            }
#endif
            loader_dbg_pos_rad   = loader_test->DmMeasure().position;
            loader_dbg_vel_rad_s = loader_test->DmMeasure().velocity;
            loader_dbg_total_deg = loader_test->Measure().total_angle;
            loader_dbg_online    = loader_test->IsOnline() ? 1u : 0u;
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
