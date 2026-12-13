# comm_task

双板通信任务, 100 Hz FreeRTOS 任务。

## 工作流程

### 初始化 (在 `CommTaskStart()` 里, 调度器启动前)

1. 根据 `robot_def.hpp` 中的 `COMM_CAN_HANDLE`, `COMM_BASE_TX_ID`, `COMM_BASE_RX_ID` 创建 `CanComm` 实例
2. 配置 Daemon 超时 (`robot_def.hpp` 的 `COMM_TIMEOUT_TICKS`; 底盘板据此判断控制输入丢失)
3. 订阅本板需要的 Topic (底盘板 `referee_topic`, 云台板 `chassis_cmd_topic`)

### 循环 (100 Hz)

1. 组装 `BoardCommTxData` 并通过 `comm->Send()` 发送
   - 云台板: 从 `chassis_cmd_topic` 取模式、vx/vy (m/s)、小 Yaw 相对角与闭环状态
   - 底盘板: 转发裁判系统数据, 并带上本板裁判是否在线 (`referee_online`)
2. `comm->Recv()` 读到一致快照时发布 `board_comm_topic`. 收到第一组完整帧之前发布的是全零,
   读的一方用 `CommIsOnline()` 判断是否有效 (云台板 robot_task 从这里取热量、机器人 ID、实测弹速)
3. 底盘板额外发布 `chassis_cmd_topic` (该板唯一发布者): 通信在线时由接收数据还原,
   断开时发 ZERO_FORCE 默认值, 底盘与大 Yaw 卸力; 功率上限与缓冲能量取本板裁判系统 (不经双板通信)

### 条件编译

| 板型 | 行为 |
|---|---|
| `ONE_BOARD` | `CommTaskStart()` 为空函数, 不创建任务 |
| `GIMBAL_BOARD` | 运行完整通信任务 |
| `CHASSIS_BOARD` | 运行完整通信任务 |

## 数据类型

按物理方向定义在 `robot_topics.hpp`, 两板共用同一份定义, 改一边等于改两边:

- `Gimbal2ChassisData` (云台→底盘): 底盘模式、vx/vy、小 Yaw 相对角、小 Yaw 闭环标志
- `Chassis2GimbalData` (底盘→云台): 裁判系统数据转发, 末尾 `referee_online` 表示底盘板裁判是否在线

`BoardCommTxData` / `BoardCommRxData` 按板型自动别名到上面两个结构体。

## 代码结构

| 文件 | 说明 |
|---|---|
| `comm_task.hpp` | `CommTaskStart()`、`CommIsOnline()` 声明 |
| `comm_task.cpp` | TaskManager + CanComm 实例化 |

## 配置 (robot_def.hpp)

```cpp
#define COMM_CAN_HANDLE  hcan1
inline constexpr uint16_t COMM_BASE_TX_ID = 0x100;
inline constexpr uint16_t COMM_BASE_RX_ID = 0x110;
```

双板配置时, A 板的 `BASE_TX_ID` 应等于 B 板的 `BASE_RX_ID`, 反之亦然。
