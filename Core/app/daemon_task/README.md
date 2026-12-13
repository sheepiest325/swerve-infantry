# daemon_task

Daemon 看门狗 tick 任务, 100 Hz FreeRTOS 任务。

## 工作流程

每 10ms 调用 `daemon::DaemonInstance::TickAll()`, 遍历所有已注册的 `DaemonInstance`, 驱动 FSM 状态迁移并触发离线/恢复回调。

同时负责硬件看门狗 (IWDG, `sal::Iwdg`): `init_func` 里启动, 每次 tick 后喂狗。超时见 `robot_def.hpp` 的 `IWDG_MIN_TIMEOUT_MS`。daemon_task 被优先级更高的任务占住 CPU 超过这个时间, 整片复位; 只有 daemon_task 自己卡住或饿死才会触发, 别的同级或低优先级任务卡住不会触发。

## 代码结构

| 文件 | 说明 |
|---|---|
| `daemon_task.hpp` | `DaemonTaskStart()` 声明 |
| `daemon_task.cpp` | TaskManager 包装, 128 字栈 |

## 条件编译

所有板型 (`ONE_BOARD` / `GIMBAL_BOARD` / `CHASSIS_BOARD`) 均启动此任务。

## 参数计算

`DaemonInstance` 的 `timeout_ticks` 基于此任务的 100 Hz 频率:

| timeout_ticks | 实际超时 |
|---|---|
| 10 | 100 ms |
| 50 | 500 ms |
| 100 | 1 s |

详见 [daemon 模块文档](../../module/daemon/README.md)。
