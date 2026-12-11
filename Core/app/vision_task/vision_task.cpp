#include "vision_task.hpp"
#include "vision_comm.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"
#include "math.hpp"
#include "TaskManager.hpp"
#include "daemon.hpp"
#include "xTools.hpp"

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)

static vision::VisionComm* vis = nullptr;
static daemon::DaemonInstance* vis_daemon = nullptr;
static TopicReader<InsData>* ins_reader = nullptr;
static TopicReader<VisionCmdData>* cmd_reader = nullptr;

// 发送缓冲: 本拍没有新命令或新姿态时保持上次的值
static vision::VisionTxData tx_state{};

void VisionTaskStart() {
    // 调度器启动前订阅、创建实例 (红线 4)
    ins_reader = ins_topic.Subscribe();
    cmd_reader = vision_cmd_topic.Subscribe();
    if (!ins_reader || !cmd_reader) DEBUG_DEADLOCK("[vision_task] topic subscribers full");

    // Daemon 先建: VisionComm 构造完接收回调就可能触发, 回调里要喂 Daemon
    vis_daemon = new daemon::DaemonInstance({
        .timeout_ticks = VISION_TIMEOUT_TICKS,
        .on_offline = [](void*) { if (vis) vis->RestartRx(); },
    });

    vision::VisionConfig cfg{};
#ifdef VISION_USE_VCP
    cfg.transport = vision::VisionTransport::USB_VCP;
#else
    cfg.transport = vision::VisionTransport::UART;
    cfg.uart_handle = &VISION_UART_HANDLE;
#endif

    vis = new vision::VisionComm(
        cfg,
        [](const vision::VisionRxData& d) {
            vision_topic.Publish(d);
            vis_daemon->Reload();
        });

    static TaskManager vision_task({
        .name       = "vision",
        .stack_size = 1024,
        .priority   = osPriorityAboveNormal,
        .period_ms  = 1,

        .task_func = []() {
            VisionCmdData cmd{};
            if (cmd_reader->Read(cmd)) {
                tx_state.aim_mode     = cmd.aim_mode;
                tx_state.enemy_color  = cmd.enemy_color;
                tx_state.bullet_speed = cmd.bullet_speed;
            }

            InsData ins{};
            if (ins_reader->Read(ins)) {
                tx_state.yaw   = ins.euler[0] * math::DEGREE_2_RAD;
                tx_state.pitch = ins.euler[1] * math::DEGREE_2_RAD;
                tx_state.roll  = ins.euler[2] * math::DEGREE_2_RAD;
            }

            vis->Send(tx_state);
        },
    });
}

bool VisionIsOnline() {
    return vis_daemon && vis_daemon->IsOnline();
}

#else // CHASSIS_BOARD

void VisionTaskStart() {}
bool VisionIsOnline() { return false; }

#endif
