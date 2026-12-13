#include "daemon_task.hpp"
#include "daemon.hpp"
#include "robot_def.hpp"
#include "sal_iwdg.h"
#include "TaskManager.hpp"

void DaemonTaskStart() {
    static TaskManager daemon_task({
        .name       = "daemon",
        .stack_size = 512,
        .priority   = osPriorityNormal,
        .period_ms  = 10,

        // 看门狗在这里启动而不在调度器启动前: 调度器启动时所有任务同时就绪, 比 daemon 优先级高的任务
        // (ins_task 的 100 ms 忙等预热等) 的 init_func 都先跑完, daemon 才第一次拿到 CPU,
        // 所以这些初始化不计入看门狗超时. 高优先级任务的 init_func 若中途阻塞让出 CPU, 剩下部分会计入.
        .init_func = []() {
            sal::Iwdg::Start<IWDG_MIN_TIMEOUT_MS>();
        },

        .task_func = []() {
            daemon::DaemonInstance::TickAll();
            sal::Iwdg::Feed();
        },
    });
}
