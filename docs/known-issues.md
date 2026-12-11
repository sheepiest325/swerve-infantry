# 已知问题

现有代码里查到、还没处理的问题。修掉一条就删一条；新查到的问题按同样格式加在对应分组里。

每条写清：现象、位置、依据（核实到哪一步）。"已核实"指对照代码确认过，不等于上板测过。

最近更新：2026-12-10，依据是对 `main`（e4e6cc0）及架构重构分支的代码审查。

## 影响实车行为

### 双板实车上拨盘热量保护不生效（已核实）

- 云台板 robot_task 只在 `RefereeIsOnline()` 为真时更新剩余热量，云台板没有裁判系统，这个函数恒为 false，`rest_heat` 恒为 255，ShootMotors 的 `rest_heat == 0` 停转判断永远不成立。
- 底盘板把热量经 `Chassis2GimbalData` 发到云台板，云台板 comm_task 只发布到 `board_comm_topic`，没有订阅者。
- ONE_BOARD 有裁判数据但不跑发射，所以任何实车配置下这段保护都不起作用。
- 同一原因：发给视觉的敌方颜色恒为 UNKNOWN、弹速恒为 `VISION_BULLET_SPEED`。
- `test_robot_task_modes` 把 `RefereeIsOnline()` 换成了可控桩，它通过不代表云台板上成立。
- 待定：数据有效性怎么判断（双板通信在线、底盘板裁判在线），从未收到数据时是否按"台架调试不限制"处理。

### 右拨杆下位卸力时摩擦轮和拨盘仍能开（已核实，是否有意待确认）

- `robot_task.cpp` 发射命令只判断 `rc_online && sw_l == UP`，不看右拨杆。
- 左拨杆上位同时是小陀螺和开摩擦轮，开摩擦轮必然进小陀螺。

### 舵向电机掉线时同一轮组的驱动电机照常出力（已核实）

- ChassisMotors 不看舵向是否在出力，与设计哲学第 6 条"只停它和与它耦合的部分"不符。

### 底盘没有接功率控制（已核实）

- `PowerLimiter` 只在 `robot.cpp` 的 `sizeof` 断言和单测里出现，底盘不经过它。
- `ChassisCmdData` 的 `power_limit`、`buffer_energy` 有写入没有读取；`measured_power` 没有写入也没有读取。
- `robot_def.hpp` 的 `CHASSIS_OUTPUT_TO_TORQUE = 0.3f * (3591.0f / 187.0f)` 方向写反：0.3 N·m/A 是输出轴值，转子侧应为 0.3 × 187 / 3591。目前没有使用方。
- 接功率控制时注意：裁判任何一帧都会让 `RefereeIsOnline()` 变 true，而 0x0201 到达前 `chassis_power_limit` 为 0（评审指出，未核实）。

### 没有看门狗和栈溢出检查（已核实）

- 没有启用 IWDG；`FreeRTOSConfig.h` 没有定义 `configCHECK_FOR_STACK_OVERFLOW`。
- robot_task、daemon_task 的栈是 128 words，实际水位未测（评审指出）。

## 违反 CLAUDE.md 规范

- robot_task 调用 `VisionSetMode()` 跨任务写视觉发送参数，不属于"不走 Topic 的两类例外"（红线第 2 条，已核实）。
- vision_task、ins_task、vofa_task 在 `init_func` 里 `new` 实例（红线第 4 条，已核实）。
- app 里 12 处 `Subscribe()` 都没有检查返回值（"并发与内存约束"，已核实）。
- Daemon 超时写成字面量：`comm_task.cpp`、`vision_task.cpp`、`referee_task.cpp`（两处）、`remote_task.cpp`（红线第 10 条，已核实）。

## 评审指出、尚未核实

以下来自 2026-12-10 的代码评审，我没有逐条对照代码或上板确认。

- CAN 总线无应答时，`sal_can.cc` 的 `CanTransmit` 在 FIFO 满后每次忙等 300 µs 再返回 false，云台板每拍发 4 次约 1.2 ms，超过 1 ms 周期；返回值所有调用方都不看，`busy_cnt_` 从不递增。
- `sal_can.cc` 先 `push` 再写 `back().instance`，发送完成中断落在两句之间会取到空 `instance`；`LoopQueue::size_` 在任务和中断里都改，没有互斥。
- `Src/can.c` 里 `AutoBusOff = DISABLE`，也没有 CAN 错误回调，bus-off 后不会自动恢复。
- `CanComm` 接收回调没有判断 `instances_[i]` 是否已赋值（`can_comm.hpp`）。
- `robot_topics.hpp` 用了板型宏却没有 include `robot_def.hpp`；不加 `-D` 构建时，不同编译单元看到的 `BoardCommRxData` 类型不同。
- `robot_def.hpp` 开头注释写"默认 ONE_BOARD"，实际默认 `CHASSIS_BOARD`（这一条已核实）。
- `DmDriver` 实例超过 4 个时，多出的不进 `instances_`，不动也不报错。
- 底盘板 comm_task 每 10 ms 无条件发布 `chassis_cmd_topic`，BigYawMotors 把每次发布都当成新命令重算目标，两板周期不同步时目标可能多走约 2.3°。
- `dji_driver.cpp`、`lk_driver.cpp` 在 module 里用 `extern` 引用 CubeMX 的 `hcan1`。

## 没有使用方的代码

- 模块：`HtDriver`、`LkDriver`、`MpcTracker`、`MitPassthrough`、`PowerLimiter` 和 `Rls2`、`KalmanFilter`、`RefereeUi` 在 app 里没有实例；motor_task 每拍仍调用 Ht、Lk 的 `FlushAll`。
- Topic：`shoot_feed_topic` 没有发布者；`chassis_feed_topic`、`board_comm_topic` 没有订阅者。
- 字段：`ShootCmdData` 的 `shoot_mode`、`lid_mode`、`bullet_speed`、`shoot_rate`；`Chassis2GimbalData` 云台板一个字段都没读。
- `robot_def.hpp` 常量：`YAW_CHASSIS_ALIGN_ECD`、`YAW_ECD_GREATER_THAN_4096`、`CENTER_GIMBAL_OFFSET_X/Y`、`CHASSIS_RC_MAX_WZ`、`CHASSIS_OUTPUT_TO_TORQUE`（已核实）。

## 文档与代码不一致

- `Core/app/ARCHITECTURE.md`、`Core/app/README.md` 大面积过时（`cmd_task`、麦轮 `chassis.cpp`、双板通信"未来扩展"等）。
- `Core/module/can_comm/can_comm.md` 示例用 `chassis2gimbal_topic`，`Core/module/topic.md` 示例用 `imu_topic`，代码里都不存在（已核实）。
- `Core/module/module.md` 是空文件（已核实）。
- 大多数 module 目录同时有 `README.md` 和 `xxx.md`，内容重叠。
- `robot_topics.hpp` 写反馈 200 Hz，实际 motor_task 1 kHz 发布；`motor_task/README.md` 写拨盘切换 SPEED / ANGLE_SPEED，代码是 OPEN / ANGLE；`remote_task.hpp` 还写 `cmd_task`（评审指出）。
