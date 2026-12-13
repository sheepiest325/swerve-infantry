#include "comm_task.hpp"
#include "robot_def.hpp"

#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD)

#include "can_comm.hpp"
#include "robot_topics.hpp"
#include "referee_task.hpp"
#include "TaskManager.hpp"
#include "xTools.hpp"

static CanComm<BoardCommTxData, BoardCommRxData>* comm;

// Topic readers (各板按需订阅)
#if defined(CHASSIS_BOARD)
static TopicReader<referee::RefereeData>* ref_reader;
#elif defined(GIMBAL_BOARD)
static TopicReader<ChassisCmdData>*       chassis_cmd_reader;
#endif

void CommTaskStart() {
    // 调度器启动前创建实例并订阅 (Topic 时序约束; new 不在多任务并发时调用)
    CanCommConfig cfg{};
    cfg.can_handle     = &COMM_CAN_HANDLE;
    cfg.base_tx_id     = COMM_BASE_TX_ID;
    cfg.base_rx_id     = COMM_BASE_RX_ID;
    cfg.daemon_timeout = COMM_TIMEOUT_TICKS;
    comm = new CanComm<BoardCommTxData, BoardCommRxData>(cfg);

#if defined(CHASSIS_BOARD)
    ref_reader = referee_topic.Subscribe();
    if (!ref_reader) DEBUG_DEADLOCK("[comm_task] referee_topic subscribers full");
#elif defined(GIMBAL_BOARD)
    chassis_cmd_reader = chassis_cmd_topic.Subscribe();
    if (!chassis_cmd_reader) DEBUG_DEADLOCK("[comm_task] chassis_cmd_topic subscribers full");
#endif

    static TaskManager comm_task({
        .name       = "comm",
        .stack_size = 1024,
        .priority   = osPriorityNormal,
        .period_ms  = 10,   // 100Hz 通信频率

        .task_func = []() {
            // static 保持上次有效值, 避免 SeqLock 碰撞时发送全零帧
            static BoardCommTxData tx{};

#if defined(CHASSIS_BOARD)
            // 底盘板 → 云台板: 裁判系统数据转发
            // static: 保留最近一帧, 下面还原底盘命令时取功率数据
            static referee::RefereeData ref{};
            if (ref_reader->Read(ref)) {
                // 功率热量
                tx.buffer_energy          = ref.power_heat.buffer_energy;
                tx.shooter_17mm_heat      = ref.power_heat.shooter_17mm_barrel_heat;
                tx.shooter_42mm_heat      = ref.power_heat.shooter_42mm_barrel_heat;
                // 机器人状态
                tx.shooter_heat_limit     = ref.robot_status.shooter_barrel_heat_limit;
                tx.shooter_cooling_value  = ref.robot_status.shooter_barrel_cooling_value;
                tx.chassis_power_limit    = ref.robot_status.chassis_power_limit;
                tx.robot_level            = ref.robot_status.robot_level;
                tx.robot_id               = ref.robot_status.robot_id;
                tx.power_output           = ref.robot_status.power_management_output;
                // 允许发弹量
                tx.projectile_allowance_17mm = ref.projectile_allowance.projectile_allowance_17mm;
                tx.projectile_allowance_42mm = ref.projectile_allowance.projectile_allowance_42mm;
                tx.remaining_gold_coin       = ref.projectile_allowance.remaining_gold_coin;
                // 射击信息
                tx.bullet_speed           = ref.shoot_data.initial_speed;
                // 比赛状态
                tx.game_progress          = ref.game_status.game_progress;
                // 增益
                tx.recovery_buff          = ref.buff.recovery_buff;
                tx.cooling_buff           = ref.buff.cooling_buff;
                tx.attack_buff            = ref.buff.attack_buff;
                // 哨兵信息
                tx.sentry_info            = ref.sentry_info.sentry_info;
                tx.sentry_info_2          = ref.sentry_info.sentry_info_2;
            }
            tx.referee_online = RefereeIsOnline() ? 1 : 0;
#elif defined(GIMBAL_BOARD)
            // 云台板 → 底盘板: robot_task 的底盘命令 (含小 Yaw 相对角)
            ChassisCmdData cmd{};
            if (chassis_cmd_reader->Read(cmd)) {
                tx.chassis_mode     = cmd.mode;
                tx.vx               = cmd.vx;
                tx.vy               = cmd.vy;
                tx.small_yaw_rel    = cmd.small_yaw_rel;
                tx.small_yaw_online = cmd.small_yaw_online ? 1 : 0;
            }
#endif
            comm->Send(tx);

            // 接收: SeqLock 一致时才发布
            BoardCommRxData rx{};
            const bool got = comm->Recv(rx);
            if (got)
                board_comm_topic.Publish(rx);

#if defined(CHASSIS_BOARD)
            // 底盘板 chassis_cmd_topic 的唯一发布者. 通信断开 → ZERO_FORCE (底盘与大 Yaw 卸力);
            // 在线但本拍 SeqLock 碰撞 → 保持上一帧
            static ChassisCmdData from_gimbal{};
            if (!comm->IsOnline()) {
                from_gimbal = ChassisCmdData{};
            } else if (got) {
                from_gimbal.mode             = rx.chassis_mode;
                from_gimbal.vx               = rx.vx;
                from_gimbal.vy               = rx.vy;
                from_gimbal.small_yaw_rel    = rx.small_yaw_rel;
                from_gimbal.small_yaw_online = (rx.small_yaw_online != 0);
            }
            // 功率数据不经双板通信, 取本板裁判系统; 裁判离线时保持 ChassisCmdData 默认值 (同 robot_task)
            ChassisCmdData ccmd = from_gimbal;
            if (RefereeIsOnline()) {
                ccmd.power_limit   = static_cast<float>(ref.robot_status.chassis_power_limit);
                ccmd.buffer_energy = static_cast<float>(ref.power_heat.buffer_energy);
            }
            chassis_cmd_topic.Publish(ccmd);
#endif
        },
    });
}

bool CommIsOnline() {
    return comm && comm->IsOnline();
}

#else // ONE_BOARD — 不需要双板通信

void CommTaskStart() {}
bool CommIsOnline() { return false; }

#endif
