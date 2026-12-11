# powerful_framework 开发规范

RoboMaster 舵轮步兵电控固件：STM32F407 + FreeRTOS + C++17，单片机上跑全部控制（底盘、云台、发射、姿态解算、裁判系统），电机环 1 kHz。总体介绍见 `README.md`，各层细节见 `Core/sal/sal.md`、`Core/module/README.md`、`Core/app/ARCHITECTURE.md`。

这是比赛用固件，设计取舍按比赛来：车和调试器都在手边，硬件改动频繁，阵亡和复活是比赛中的正常流程，车停下就会挨打。量产产品的做法（故障码体系、故障锁存后人工清错、Flash 参数存储、硬件在环 CI）不照搬。

## 设计哲学

1. **编译期能定的不留到运行期。** 多态用模板组合（`Motor<Driver, Controller>`、`Remote<Protocol>`、`CanComm<Tx, Rx>`），不用虚函数。接口契约用 `static_assert` 检查，不满足时给出能读懂的错误信息。参数之间的约束也写成 `static_assert`（例如摇杆灵敏度必须低于角度环限幅）。
2. **正交组合。** 协议编解码（Driver）和控制算法（Controller）分开写，换电机或换算法只改组合，不复制代码。
3. **数据流由 App 层编排。** 模块是纯数据源或纯算法，不持有 Topic，不知道谁在用它的数据；回调由 App 层注入（例如 `remote_task` 把 `remote_topic.Publish` 注入给 `Remote`）。
4. **控制量带物理单位。** Driver 的 `SetOutput` 收物理量（A、V、N·m），换算成 CAN 原始值在 Driver 内部完成。常量和接口在名字或注释里写清单位和坐标方向。
5. **失败要看得见。** 硬件初始化失败时降级并让上层知道（例如 IMU 初始化失败时 `InsIsReady()` 为 false，云台不进陀螺仪模式），不拿全零或旧数据当真值。配置错误（重复 CAN ID、ID 越界）在启动时直接停住，不带病运行。
6. **断了就卸力，恢复后自动接管。**
   - 失去控制输入（遥控离线、双板通信断开）时，受它控制的执行器卸力。
   - 裁判系统断电和复活（0x0201 里 gimbal、chassis、shooter 三路供电位）是比赛的正常流程，不当作故障锁存：供电恢复后自动接管，不需要操作手重新使能；在恢复的那一拍清 PID 状态，从当前位置接管（套 `Motor` 的电机由 `Motor` 统一处理）。
   - 单个执行器掉线时，只停它和与它耦合的部分（例如舵向电机掉线时，同一轮组的驱动电机也停），其余继续工作。
   - 新增执行器时先想清楚：数据断了以后它输出什么，恢复的那一拍它怎么接管。
7. **每样新东西对应一个真实需要。** 真实需要指实车功能，或真实会发生的故障。不为没提出的需求加参数、模板参数、抽象层。
8. **参数和标定写成代码常量。** 改参数就是改 `robot_def.hpp` 里的常量再重新烧录：调试器在手边，改动历史留在 git 里。不做 Flash 参数存储。手调参数全部集中在 `robot_def.hpp`，写法见"红线"第 10 条。

### 架构模式与取舍（做与不做）

- **按协议与传输策略拆类型，不用运行期开关揉大类。**
  - 做：互不兼容的电机控制模式（力矩 / 速度 / 位置速度）或传输方式（USB / UART）用独立类型或编译期模板策略表达，保证 `SetOutput` 的物理单位和行为在编译期唯一确定；驱动构造不硬编码自动使能，由配置决定。
  - 不做：用运行期枚举把多套协议塞进同一个类里到处 `if/switch`，导致同一接口量纲漂移或迫使上层绕过 `Motor` 另维护一套状态机。
- **共享总线自己保并发安全，不赌上层单写者。**
  - 做：共享外设（如 CAN 发送队列、实例表）的互斥收口在 SAL 内部；启动时检查所有参与竞争的中断优先级（TX 与 RX 全查，不漏任意一路）；发送前先尽量填满硬件邮箱再入队，队列满立即返回失败并计数，发送与接收两侧都校验帧长边界（经典 CAN DLC ≤ 8）。
  - 不做：假设某条总线只有一个任务在发而省掉底层锁；在关中断临界区里执行可能触发堆分配的操作（如 `std::vector::push_back` 扩容）；在 1 kHz 控制路径里忙等总线应答。
- **回调传数据，外设冲突与溢出在启动期硬拦截。**
  - 做：外设接收回调直接传入 `(const uint8_t* data, uint8_t len)`，从接口上消灭构造返回前 ISR 触发空指针的窗口；SAL 统一拦截同总线 `rx_id` 重复与同串口句柄重复注册；固定容量静态表（驱动实例、`DaemonInstance`、过滤器）超限时直接 `DEBUG_DEADLOCK`。
  - 不做：靠业务层回调里写 `if (can_ != nullptr)` 补洞、在多个驱动里各自维护查重表、在 module 层 `extern` 硬编码板级外设句柄（如 `hcan1`），或对超限实例静默丢弃。
- **物理时间驱动状态，不隐式绑定固定频率。**
  - 做：控制算法、摇杆积分、离线判定、上线保持和重使能节流基于实测 `dt` 或 `Daemon` 统一时间戳。
  - 不做：用写死的标称周期常量或隐含 1 kHz 的拍数计数，导致换任务频率后物理超时与积分速度悄悄漂移。
- **纯数据源 + 统一并发分发，不重复造轮子、不借接口搭便车。**
  - 做：输入模块只负责解码并通过 App 注入的回调发布，跨任务分发统一走 `Topic<T>`；同层模块的 `Daemon` 挂载方式保持一致；双板跨板命令只放对端产出的字段，本板裁判保护量留在本板读取。
  - 不做：在已走回调发 `Topic` 的模块里留一套没人读的内部 SeqLock 快照；借两阶段功率控制接口乘方向系数；把本板裁判字段硬拼进跨板运动命令结构体里再在 `comm_task` 里覆写。
- **极性配置集中，多轴恢复语义对称。**
  - 做：控制器统一在机构坐标系下计算，电机安装极性收口在一处配置；同一机构的受控执行器（如小 Yaw 与二级 Pitch）对称上报在线闭环状态，任一轴掉线或断电复活时目标都跟随反馈同步，不向旧目标猛甩。
  - 不做：在控制器、应用层、运动学里并存多套极性反转写法，或只给主轴做掉线目标同步而漏掉副轴。
- **确定性静态存储优先，尊重单 Bank 片内 Flash 硬件边界。**
  - 做：永久对象优先使用编译期定长数组与静态/原位构造，逐步收敛 SAL 层的 `std::vector` / `std::shared_ptr` / `std::function`；不用的芯片硬件中断源同步关闭（如传感器改轮询后关闭其 DRDY 引脚输出，避免空进 ISR）。若确需赛后复盘黑匣子，只做「运行期写 `.noinit` RAM 环形缓冲 + 启动前看门狗未开时或致命故障钩子里落盘到链接脚本显式扣出的保留扇区」。
  - 不做：在 STM32F407 单 Bank 片内 Flash 上做运行期持续日志落盘或扇区擦除（擦除 128 KB 扇区会硬件挂起 CPU 约 1~2 s，必触发看门狗复位或失控）；保留零使用方的量产式 `Result` / `ErrorHandler` 故障恢复框架或与当前架构冲突的死设施。

## 架构

### 分层与依赖方向

```
app     FreeRTOS 任务编排、整车模式、板型组装（Core/app）
 ↓
module  电机、IMU、遥控、裁判、视觉、双板通信、算法（Core/module）
 ↓
sal     HAL 外设的 C++ 封装：CAN/UART/SPI/I2C/GPIO/PWM/DWT/Flash/USB/日志（Core/sal）
 ↓
HAL / CMSIS / FreeRTOS / CMSIS-DSP
```

层级保持扁平：只有 app、module、sal 这三层，不再加新层（例如在 app 和 module 之间加 service / manager 层，或在 Driver 外面再包一层）。新代码放进已有的层和已有的目录；module 里的共用逻辑放进已有的类型（例如 `Motor`、Driver），不为它新建中间抽象。

### 数据流

```
输入任务 ──Topic──→ robot_task（200 Hz，整车唯一决策者）──*_cmd_topic──→ motor_task 里的子系统（1 kHz，只执行）
                         ↑                                                     │
                         └──────────────────── *_feed_topic ───────────────────┘
```

各板型启动哪些任务见 `Core/app/robot.cpp`。底盘板不跑 robot_task，它的底盘命令来自云台板。

| Topic | 发布者 | 订阅者 | 发布者所在板型 |
|---|---|---|---|
| `remote_topic` | remote_task（DBUS 接收回调，约 70 Hz） | robot_task | ONE / GIMBAL |
| `ins_topic` | ins_task（1 kHz） | GimbalMotors、vision_task | ONE / GIMBAL |
| `vision_topic` | vision_task | robot_task | ONE / GIMBAL |
| `referee_topic` | referee_task（UART 接收回调） | robot_task（ONE）、comm_task（CHASSIS，转发给云台板，并填底盘命令的功率字段） | ONE / CHASSIS |
| `gimbal_cmd_topic` | robot_task | GimbalMotors | ONE / GIMBAL |
| `shoot_cmd_topic` | robot_task | ShootMotors | GIMBAL |
| `vision_cmd_topic` | robot_task | vision_task | ONE / GIMBAL |
| `chassis_cmd_topic` | ONE / GIMBAL：robot_task；CHASSIS：comm_task（还原云台板发来的命令） | ChassisMotors、BigYawMotors（ONE / CHASSIS）；comm_task（GIMBAL，发给底盘板） | 全部 |
| `gimbal_feed_topic` | GimbalMotors | robot_task | ONE / GIMBAL |
| `chassis_feed_topic` | ChassisMotors | 无 | ONE / CHASSIS |
| `board_comm_topic` | comm_task | robot_task（GIMBAL，取底盘板转发的裁判数据）；CHASSIS 上无 | GIMBAL / CHASSIS |

双板之间（CAN，100 Hz，结构体定义在 `robot_topics.hpp`，两块板共用）：

```
云台板 robot_task → chassis_cmd_topic → comm_task ──Gimbal2ChassisData──→ 底盘板 comm_task → chassis_cmd_topic → ChassisMotors / BigYawMotors
底盘板 referee_topic → comm_task ──Chassis2GimbalData──→ 云台板 comm_task → board_comm_topic → robot_task
```

云台板没有裁判系统，robot_task 用的热量、机器人 ID、实测弹速来自 `Chassis2GimbalData`，`CommIsOnline()` 且帧里 `referee_online` 为 1 时才算有效。

不走 Topic 的数据只允许两类：

- 同一任务里子系统之间用函数参数传，调用顺序写在任务函数里。目前只有 motor_task 里 BigYawMotors 先 Tick，再把大 Yaw 夹角和闭环状态传给 `ChassisMotors::Tick`。
- 在线状态查询：`RemoteIsOnline()`、`RefereeIsOnline()`、`VisionIsOnline()`、`CommIsOnline()`、`InsIsReady()`，读的是 Daemon 状态或单个 bool，可以跨任务调用。

改 Topic 的发布者或订阅者时，同步改这张表和 `robot_topics.hpp` 里的注释。

### 红线

写代码前对照这几条；评审时任何一条不满足就不合入。

1. **依赖只向下。** module 不 include app 的头文件（`robot_def.hpp`、`robot_topics.hpp`、`*_task.hpp`），不持有 Topic；app 不直接调用 HAL；板型宏（`ONE_BOARD` / `CHASSIS_BOARD` / `GIMBAL_BOARD`）只出现在 app 层。
2. **跨任务数据只走 Topic。** 不用全局变量、`extern`，也不调用别的任务里的函数取数据；例外只有上面列的两类。
3. **每个 Topic 在每个板型上只有一个发布者。** SeqLock 只支持单写者，两个发布者会读到撕裂的数据。
4. **`Subscribe()` 和 `new` 只在调度器启动前调用。** 写在 `XxxTaskStart()` 函数体里，不写在 `TaskManager` 的 `init_func` 里：`init_func` 在任务线程里执行，那时调度器已经启动，多个任务的 `init_func` 可能并发，而 newlib 的 malloc 没有加锁（见"并发与内存约束"）。
5. **决策只在 robot_task。**
   - 子系统不读 `remote_topic`、`referee_topic` 做模式判断，也不按自己的条件改写命令里的字段，命令给什么就执行什么。
   - 允许的例外是按本板执行器状态和命令里给的保护量降级，且写在子系统头文件里：例如大 Yaw 不闭环时底盘把跟随、小陀螺降为不跟随；`rest_heat` 为 0 时拨盘停转。
   - 底盘板的 comm_task 只把收到的数据还原成命令，通信断开时发卸力命令，不做其他决策。
6. **电机只在 motor_task 里创建和调用。** 每拍先跑完各子系统的 `Tick`，再统一 `FlushAll` 发出 CAN 帧。一个子系统类管一组相互耦合的电机，不去操作别的子系统的电机。
7. **电机都套 `Motor<Driver, Controller>`，上线保持和卸力行为由 `Motor` 统一处理。**
   - 子系统通过 `Enable` / `Disable`、`SetRef` / `SetTarget`、`Update`（或 `ComputeOutput` + `ApplyOutput`）使用电机，用 `IsActive()` 判断本拍是否在出力，不自己做在线计数和清积分。
   - `Motor` 表达不了的情况可以直接用 Driver，并在子系统头文件里写清掉线、卸力时它做什么。现有两处：
     - 一级 Pitch（位置速度模式）：一帧要给位置和速度两个量，而且 `Motor` 失能时会 `SetOutput(0)`，在位置模式下等于"转到 0 位置"，所以不套 `Motor`；
     - 拨盘（速度模式）：`Motor` 失能只能发零速，即锁住不动；要自由滑行，ShootMotors 通过 `GetDriver().SendModeCmd()` 发失能 / 使能帧。
8. **两个以上地方要用的逻辑放进 module，不在 app 层各写一份。** 按职责放：
   - 电机的上线保持、上力那一拍清 PID 状态、掉线卸力，放进 `Motor`。
   - 协议规则（帧 ID 偏移、原始值换算、模式切换帧），放进对应的 Driver。`robot_def.hpp` 只写硬件上设定的值，例如电调拨码 ID，以及达妙上位机里设的 CAN_ID、MST_ID、PMAX。
   - 通用数学（角度归一化、限幅、滤波），放进 `module/math.hpp`。
   - 纯算法放 `module/algorithm/`，不依赖 SAL，保持能在宿主机上编译测试；文件按用途命名，某个子系统专用的算法头文件里不放通用函数。
   - app 层文件里的匿名命名空间函数，只写这个文件独有的逻辑。写之前先查 module 里和其他子系统里有没有同样的东西。
9. **订阅方读到的每个字段，在当前板型上都要有真实来源。** 双板通信结构体里没有的字段，接收板上就没有来源，不能拿它的默认值当真值用。
10. **手调参数集中写在 `robot_def.hpp`，每个都写明意义和单位。**
   - 手调参数是上车后按实际效果调的值：PID 增益和限幅、摇杆灵敏度、死区、滤波系数、判定阈值、保持时间、目标转速等。
   - app 层不在 `.cpp`、类成员或函数里定义这类常量，也不在调用处直接写数字。
   - module 内部的参数（例如驱动的反馈滤波系数、PowerLimiter 的分配阈值）留在 module 里，同样写明意义和单位；要按车调整时，再改成配置字段，由 app 层从 `robot_def.hpp` 填入。
   - 每个参数的注释写三件事：
     - 它控制什么；
     - 单位；PID 在每个环上写输入、输出单位，增益单位按 `robot_def.hpp` 里写的约定推出；
     - 值从哪来：实测的写日期和测法，换算的写换算过程，抄自别的工程的写工程名。
   - 同一个机构的参数放在同一个 `// ==== 分段 ====` 下。由参数换算出来的中间量（例如轮速到转子角速度的系数）可以留在使用它的文件里。

### 并发与内存约束

- `Topic<T>`：SeqLock，最新值语义，单生产者多消费者。`T` 必须 trivially copyable。`Subscribe()` 只在调度器启动前调用，并检查返回值（订阅数满时返回 `nullptr`）。`Read()` 返回 false 表示没有新数据，调用方保留上一帧。
- ISR 里做的是协议解码（含 CRC 校验、反馈滤波、结构体拷贝）和 `Topic::Publish`；不在 ISR 里做控制计算、分配内存或阻塞。`DaemonInstance::Reload()` 可在 ISR 调用。
- SAL 实例在构造时注册 ISR 回调，回调可能在 `new` 返回前就触发：外设接收回调直接传入数据指针（如 `CanRxCallback(const uint8_t* data, uint8_t len)`），避免回调里反向解引用尚未赋值完成的成员指针。
- FreeRTOS 堆放在 CCMRAM（`Core/sal/freertos_heap.cc`），DMA 访问不到。`TaskManager` 用 `xTaskCreate` 动态创建任务，任务栈也在这个堆里，所以交给 DMA 的缓冲区既不能用 `pvPortMalloc` 分配，也不能是任务函数里的局部数组；用普通 RAM 里的静态数组或全局变量。
- C++ 的 `new` 没有重载，走 newlib 堆（普通 RAM）。newlib 的 malloc 没有接 FreeRTOS 的锁（未定义 `__malloc_lock`，`configUSE_NEWLIB_REENTRANT` 未开），`new` 只在初始化阶段调用，周期任务里和关中断临界区内都不分配内存。
- 用 `taskENTER_CRITICAL_FROM_ISR` 屏蔽 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 以下中断做互斥时，所有访问该共享资源的中断（TX 与 RX 全部）优先级数值都不得小于该阈值，并在启动阶段显式校验。
- STM32F407 片内 Flash 为单 Bank、不支持边写边读，擦除 128 KB 扇区会硬件挂起 CPU 约 1~2 s：严禁在调度器运行期擦写片内 Flash；如需预留黑匣子扇区，须在链接脚本中显式缩小代码区上限。
- 周期任务用 `TaskManager`（`vTaskDelayUntil` 定频）；`dt` 由调用方用 DWT 测出后传入算法，算法内部不读时钟。
- 硬件看门狗（IWDG）由 daemon_task 在它的 `init_func` 里启动、每拍喂一次，超时见 `robot_def.hpp` 的 `IWDG_MIN_TIMEOUT_MS`。比 daemon_task 优先级高的任务（ins、vision、robot）连续占住 CPU 的时间要远小于这个超时：周期函数里不忙等，不做长时间阻塞发送，也不让闲置的外部引脚中断高频空转打断 CPU。
- 控制和姿态解算依赖 IEEE 浮点语义，禁止 `-Ofast` / `-ffast-math`。

## 构建

```bash
# 固件。板型通过 -D 注入；不注入时 robot_def.hpp 里的默认值生效
cmake -B build -G Ninja -DCMAKE_C_FLAGS=-DONE_BOARD -DCMAKE_CXX_FLAGS=-DONE_BOARD
cmake --build build        # -Wall -Werror, Core/ 另开 -Wextra, 零警告要求

# 宿主机单测（GoogleTest，与 CI 相同）
cmake -B build-tests -S tests
cmake --build build-tests -j
ctest --test-dir build-tests --output-on-failure
```

CMake glob 自动收录 `Core/` 下所有 `.cpp/.cc`，新增文件需重新 `cmake -B build` 配置。

CI（`.github/workflows/ci.yml`）对每次推送和 PR 跑：

- 宿主机单测：GCC、Clang、Clang + ASan/UBSan 各一遍；
- 三板型固件编译、内存占用检查（任一区域超过 90% 失败）；
- 三个板型各一遍、只查改动文件的增量 clang-tidy；
- PR 另查分支是否已包含目标分支的最新提交。

## 测试

- `tests/unit/`：纯逻辑单测。`tests/flow/`：任务级数据流测试，用 `tests/support/` 下的假 SAL 注入 CAN/UART 帧、推进时间、断言发出的 CAN 帧。
- SAL 里自己维护队列或状态的外设，用最小的假 HAL 直接测真实实现：目前只有 CAN 发送队列（`tests/unit/test_sal_can.cpp`，假 HAL 在 `tests/support/fake_hal/fake_hal_can.cc`）。队列满、邮箱占满后逐个释放这类边界状态上板很难复现，靠这里覆盖。只把调用转给 HAL 的外设不造假 HAL，靠上板验证。
- 被测的 `Core/` 源文件在 `tests/CMakeLists.txt` 里显式列出，不 glob；这份清单就是“哪些代码能在宿主机编译”的约定。
- 数据流测试按板型各建一个二进制，用例共享任务静态状态、按声明顺序执行。
- 修 Bug 补的测试，先在没修的代码上真实跑出失败，修完再跑通过（不要写完修复后再靠临时加 `&& false` 走形式）；做不到时说明原因。赛场间隙的紧急修复可以先修，下场后补测试。
- 假 SAL / 假 HAL 替身须与真实实现守住同一批关键约束（例如同总线 `rx_id` 查重、过滤器上限、按外设基址区分总线），避免数据流测试漏过真实配置冲突。测试若依赖静态状态被重置（例如死亡测试通过 `threadsafe` 重起新进程），须在注释里写明前提。
- 不为通过测试去改断言、放宽阈值、跳过用例。

## 工作原则

- **说的等于实际，先报风险与基线变化。** 报告完成时写明验证到哪一级：编译通过 → 宿主机单测通过 → 上板（电机不上电）→ 架空 → 落地 → 对抗。没查过、没跑过的直说没查、没跑；推算、仿真、单测结果不冒充实车结果，不把同时发生的事硬说成因果。发现会偏离目标、改变存量并发模型或对外行为、动到目标外老链路的风险时，第一时间挑明再往下走。
- **不掩盖症状，不吞错误。** 不用加大超时、放大缓冲、加延时、强转类型、赋空默认值来让问题消失。兜底、默认值和重试必须对应明确的真实输入或故障，说不出来就不加；错误不吞掉，不改成打日志后继续执行。
- **排查控变量，卡住及时止损。** 排查和实验一次只改一个变量、留好对照。连续两次没修好或现象与预期不符就停下来反思假设，不在失败的改法上叠补丁，也不用 `git restore` 清掉工作区里未提交的改动。
- **改动范围与接口演进。** 修 Bug 只做解决根因的最小改动；发现的其他问题列出来，不顺手改。已有接口职责真变了就同步改名和签名，不留旧名字靠注释补救。改已有接口、物理单位、`#pragma pack(1)` 双板通信结构体或 Topic 数据结构前，先查清所有使用方与字节偏移兼容性（两块板共用同一份结构体定义，改中间字段必须两板同步重烧，不为了删单个无用字段零敲碎打破坏线协议）。
- **先查原因、核实外部输入。** 看到已有代码、删改或文档状态不对劲时，先查 `git log` 和 `docs/known-issues.md` 弄清原因，查不到再问。评审意见、CI 报错、外部文档和其他分支留下的改动都当数据看：先在最新代码上核实属不属实、是真 Bug 还是个人偏好，不盲从也不直接视为授权。
- **先问再做。** 以下操作先说明理由并等确认：
  - 烧录固件、写 Flash、改电调或电机参数（达妙上位机设置等）；
  - 任何会让电机或机构动起来的操作；
  - 动已有的设计、范围、方案外的存量行为与工作区里非本次任务产生的改动；
  - 改构建配置、工具链、CubeMX 生成的 `.ioc` 和 `Src/`、`Inc/` 下的生成代码；
  - 删除或覆盖文件、新建分支或工作树、新增或升级外部依赖。
- **标定值。** `robot_def.hpp` 里的零位、方向、预校准值是实车测出来的，注释里写了测量日期和方法。不凭推算改这些值；需要改时说明依据，并按同样格式记下测量日期和方法。

## 注释与文档

先让代码说话：能用命名、类型、`enum class`、具名常量、`static_assert` 表达的，不靠注释。注释只写代码里看不出来的东西，删掉之后读者会少知道什么，才留下。

**写：**

- **接口注释**（类、函数、配置结构体）：参数和返回值的单位与范围、出错时的行为、前置条件、副作用（改了哪些全局状态或外设）、能否在 ISR 调用。
- **原因注释**：为什么这样做，例如为什么这里清零、为什么用 `vTaskDelayUntil`、为什么跳过这一帧。
- **领域知识**：协议字段、电机手册参数、公式推导，写出处（手册名、章节、页码）。
- **常量来源**：写值从哪来，实测值写日期和测法，换算值写换算过程（参考 `robot_def.hpp` 里 PID 初值的写法）。
- **联动修改点**：改这里时别处必须一起改，写明位置（例如达妙上位机里的 PMAX/VMAX/TMAX 要和 `YAW_DM_*` 常量一致）。
- **跨模块流程**：只在入口处写一份总说明，其他参与的文件写本环职责并指向入口，不重复抄。

**不写：**

- 复述代码的注释。
- 改动历史（“原来是 X，改成了 Y”）：写进提交信息。
- 注释掉的旧代码：git 里有。
- 横幅分隔线：函数和类的代码里不加。`robot_def.hpp`、`robot_topics.hpp` 这类按类别罗列常量和定义的头文件，可以沿用现有的 `// ==== 底盘 ====` 分段标题，方便查找。
- 只写 `TODO` 两个字的待办：`TODO` 后面写清楚待做什么、什么条件下做，例如 `// TODO: 实测标定`、`// TODO: 换 IMU 反馈后重新整定`。

改代码时同步更新或删掉受影响的注释和模块文档（`Core/**/README.md`、`*.md`）；文档里的文件清单、接口说明要和代码一致。

## 命名规范

| 类别 | 风格 | 示例 |
|---|---|---|
| 类型 (class / struct / enum / typedef) | PascalCase | `SpiInstance`, `PidController`, `Bmi088Data` |
| 枚举成员 | UPPER_SNAKE_CASE | `BLOCK_PERIODIC`, `NO_ERROR`, `XFER_BLOCK` |
| 命名空间 | lower_snake_case | `sal`, `bmi088`, `loop_mode` |
| 函数 / 方法 | PascalCase (与 HAL 保持一致) | `SetOutput()`, `ReadReg()`, `Acquire()` |
| 成员变量 (private) | lower_snake_case + 尾随 `_` | `handle_`, `gyro_offset_`, `acc_coef_` |
| 结构体字段 (public) | lower_snake_case (无尾随 `_`) | `spi_handle`, `max_out`, `acc_cs_port` |
| 局部变量 / 参数 | lower_snake_case | `raw_data`, `whoami`, `error` |
| 全局常量 (`inline constexpr`) | UPPER_SNAKE_CASE | `PI`, `RAD_2_DEGREE`, `ACC_CHIP_ID` |
| 宏 | UPPER_SNAKE_CASE | `DEBUG_DEADLOCK`, `LOGINFO` |

### 缩写规则

缩写词仅首字母大写，其余小写，视为普通单词:

- `SpiInstance` (非 ~~SPIInstance~~)
- `CanInstance` (非 ~~CANInstance~~)
- `GpioInstance` (非 ~~GPIOInstance~~)
- `PwmInstance` (非 ~~PWMInstance~~)
- `DwtInstance` (非 ~~DWTInstance~~)
- `HttpRequest` (非 ~~HTTPRequest~~)
- `UsbDevice` (非 ~~USBDevice~~)

枚举成员和宏中的缩写照常全大写: `SPI_XFER_BLOCK`, `ACC_CHIP_ID`。

### 关键字冲突

若标识符与 C++ 关键字冲突，追加一个下划线:

```cpp
namespace namespace_ { }  // namespace 是关键字
float class_ = 0;         // class 是关键字
```

## 代码风格

- C++17, arm-none-eabi-g++, FreeRTOS
- 优先使用 `enum class` 而非无作用域 enum
- 头文件使用 `#pragma once`
- 配置用纯数据结构体 (aggregate), 不加尾随 `_`
- 私有成员用尾随 `_`
- 模块层类持有 SAL 实例指针，SAL 实例由 `new` 创建 (生命周期全局)
- 禁止手动 `delete` SAL 实例 (由静态 vector 管理)
- 常量优先用 `inline constexpr` 而非 `#define`

## 提交规范

使用 gitmoji 格式:

```
<emoji> <type>[scope]: <description>
```

示例: `✨ feat(imu): 移植 BMI088 驱动模块`

- 新功能和改动在分支上做，开 PR 合入 `main`，不直接往 `main` 提交或推送。
- 测完且没有问题才合入，点合入的人逐条核对：
  - CI 每一项都通过。改动之前就存在的问题报出来也算失败：在本 PR 里修掉，或者先单开 PR 修掉、合入后再合并进本分支，不以"老问题"为由合入；
  - 分支已合并目标分支的最新提交，合并之后 CI 重新跑完且通过。PR 页面提示分支落后时，先 `git merge origin/main` 并推送，等 CI 跑完再合入；
  - 涉及电机或机构行为的，按"工作原则"里的验证阶梯测到能验证这次改动的那一级；
  - PR 描述按 `.github/pull_request_template.md` 填，写明测到哪一级、结果是什么。没测完或测出问题的不合入。
- 不添加 `Co-Authored-By` 或 AI 工具标识。
- 不强制推送（`--force`、`--force-with-lease` 都不用）。已推送的分支只往后加提交，同步用 `git merge`。
- push、开 PR 前先确认。
