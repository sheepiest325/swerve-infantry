# 已知问题

现有代码里查到、还没处理的问题。修掉一条就删一条；新查到的问题按同样格式加在对应分组里。

每条写清：现象、位置、依据（核实到哪一步）。"已核实"指对照代码确认过，不等于上板测过。

最近更新：2026-12-11，依据是对 `main`（e4e6cc0）及架构重构分支的代码审查、CI 加固分支新增的测试和栈检查、已知问题修复分支，以及 CAN 发送与配置检查分支。

## 影响实车行为

### 左拨杆上位同时开小陀螺和摩擦轮（已核实，是否改由操作手定）

- `robot_task.cpp` 里左拨杆上位既把底盘设成 ROTATE，又开摩擦轮，开摩擦轮必然进小陀螺。

### 底盘没有接功率控制（已核实）

- `PowerLimiter` 只在 `robot.cpp` 的 `sizeof` 断言和单测里出现，底盘不经过它。
- `ChassisCmdData` 的 `power_limit`、`buffer_energy` 有写入没有读取。
- 接功率控制时注意：裁判任何一帧都会让 `RefereeIsOnline()` 变 true，而 0x0201 到达前 `chassis_power_limit` 为 0（评审指出，未核实）。
- M3508 转矩常数 0.3 N·m/A 是输出轴值，换到转子侧是 0.3 × 187 / 3591。原来 `robot_def.hpp` 的 `CHASSIS_OUTPUT_TO_TORQUE` 写反了，没有使用方，已删除；接功率控制时按这个换算重新写。

### 看门狗只能发现 daemon_task 停摆（已核实，未上板）

- IWDG 只由 daemon_task 喂。比 daemon 优先级高的任务占住 CPU 超过超时才会复位；motor_task、comm_task 这类同级或更低优先级的任务卡住，不会复位。
- 看门狗启动后，比 daemon 优先级高的任务里执行 `DEBUG_DEADLOCK` 会饿死 daemon，约 100～280 ms 后复位，不再停在死循环里打日志。初始化阶段的 `DEBUG_DEADLOCK` 发生在看门狗启动之前，不受影响。
- 运行时栈水位没测过。CI 的静态栈检查只算调用图能看到的部分，不含库函数和函数指针调用。

### 任务栈实际是 `stack_size` 标注值的 4 倍（已核实，未上板测）

- `TaskConfig::stack_size` 注释写单位是 word，`TaskManager` 乘 4 当字节数填进 `osThreadDef_t.stacksize`。
- 本工程的 `cmsis_os.c` 把这个值原样作为 `xTaskCreate` 的 `usStackDepth`，FreeRTOS 按 word 分配（`tasks.c` 乘 `sizeof(StackType_t)` = 4）。
- 结果：实际栈 = `stack_size` × 4 word = `stack_size` × 16 字节。robot_task 标 128，实际 2048 字节。
- 云台板 6 个任务的 `stack_size` 合计 1792，实际栈合计 28672 字节，都从 FreeRTOS 堆分配，堆总大小 40960 字节。
- `.github/scripts/check_stack_usage.py` 按实际分配值比较。改 `TaskManager` 换算时要同步改脚本，脚本会核对 `TaskManager.hpp` 里那一行。

### CAN bus-off 后不恢复（评审指出，未核实）

- `Src/can.c` 里 `AutoBusOff = DISABLE`，也没有 CAN 错误回调，bus-off 后不会自动恢复。这时 3 个发送邮箱一直占着，`CanTransmit` 队列满后返回 false 并计入 `tx_drop_cnt_`，不再阻塞控制周期。

## SAL 内部

- UART、SPI、I2C、GPIO、PWM 的实例表是 `std::vector`，构造时 `push_back` 和中断回调遍历之间没有互斥，扩容时中断可能读到已释放的内存。按 `robot.cpp` 现在的初始化顺序，这几类实例都在第一个任务创建之后才建（那时中断已被屏蔽到调度器启动），推断不会触发；CAN 的实例在底盘板上是第一个任务创建前建的，已改成定长数组（已核实代码，未上板）。
- `sal_can.cc` 的 `CanFifoxCallback` 不检查 `HAL_CAN_GetRxMessage` 的返回值，失败时用未初始化的帧头匹配实例（已核实代码；正常情况下 FIFO 非空才进这个中断，未见触发）。

## 评审指出、尚未核实

以下来自 2026-12-10 的代码评审，我没有逐条对照代码或上板确认。

- 底盘板 comm_task 每 10 ms 无条件发布 `chassis_cmd_topic`，BigYawMotors 把每次发布都当成新命令重算目标，两板周期不同步时目标可能多走约 2.3°。

## 没有使用方的代码

- 模块：`HtDriver`、`LkDriver`、`MpcTracker`、`MitPassthrough`、`PowerLimiter` 和 `Rls2`、`KalmanFilter`、`RefereeUi` 在 app 里没有实例；motor_task 每拍仍调用 Ht、Lk 的 `FlushAll`。
- Topic：`chassis_feed_topic` 固件里没有订阅者，宿主机测试 `test_topic_wiring` 靠它观察小陀螺和跟随的 `wz`；`board_comm_topic` 在底盘板上没有订阅者。
- 字段：`Chassis2GimbalData` 里云台板只读热量、热量上限、机器人 ID、实测弹速、功率上限、缓冲能量和 `referee_online`，其余字段（42mm 热量、冷却值、等级、`power_output`、允许发弹量、金币、比赛阶段、增益、哨兵信息）没有读取方。删字段要两板同步重烧，按 CLAUDE.md 不为删单个字段改线协议，等有别的协议改动时一起删。

## 文档与代码不一致

- `Core/app/ARCHITECTURE.md`、`Core/app/README.md` 大面积过时（`cmd_task`、麦轮 `chassis.cpp`、双板通信"未来扩展"、已删除的 `ShootFeedData` 和 `GetRemote()` 等）。
- `Core/module/can_comm/can_comm.md` 示例用 `chassis2gimbal_topic`，`Core/module/topic.md` 示例用 `imu_topic`，`Core/module/vision/vision.md` 示例用已删除的 `VisionSetMode()` / `VisionSetAimingLock()` / `VisionComm::Recv()`，`Core/module/remote/remote.md` 示例用已删除的 `Remote::ReadSnapshot()`，代码里都不存在（已核实）。
- `CLAUDE.md`"并发与内存约束"第 3 条还写"回调里先判断持有的指针是否已赋值（见 `DjiDriver` 构造函数）"；CAN 接收回调现在直接传帧数据，驱动里已没有这个判断。
- `Core/module/module.md` 是空文件（已核实）。
- 大多数 module 目录同时有 `README.md` 和 `xxx.md`，内容重叠。
- `motor_task/README.md` 写拨盘切换 SPEED / ANGLE_SPEED，代码是 OPEN / ANGLE（评审指出）。

## 开发环境

- `Core/module/daemon/daemon.hpp` 的 `namespace daemon` 和 libc 声明的 `daemon()` 函数同名，同一个编译单元里两者都可见时报重定义（已核实）：
  - macOS 上 `<stdlib.h>` 就声明了 `daemon()`，编译宿主机测试要在 `CMAKE_CXX_FLAGS` 里加 `-D_POSIX_C_SOURCE=200809L`。
  - Linux 上 `<unistd.h>` 声明它，gtest 会带进 `<unistd.h>`，所以测试文件不能直接 include `daemon.hpp`；要驱动 daemon 就起 daemon_task，用 `test::StepTask("daemon")`。这个约束 macOS 本机编译发现不了，只有 CI 会报。
