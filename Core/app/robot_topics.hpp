#pragma once

// 下面的 BoardCommTxData / BoardCommRxData 按板型宏选择, 板型宏的默认值在 robot_def.hpp
#include "robot_def.hpp"
#include "topic.hpp"
#include "ins_data.hpp"
#include "dt7_data.hpp"
#include "vision_data.hpp"
#include "referee_def.hpp"

#include <cstdint>
#include <type_traits>

// ======================== 子系统模式 ========================

enum class ChassisMode : uint8_t {
    ZERO_FORCE,
    FOLLOW_GIMBAL_YAW,
    NO_FOLLOW,
    ROTATE,
};

enum class GimbalMode : uint8_t {
    ZERO_FORCE,
    FREE_MODE,
    GYRO_MODE,
};

enum class FrictionMode : uint8_t { OFF, ON };
enum class LoaderMode   : uint8_t {
    STOP,
    REVERSE,
    SINGLE,
    TRIPLE,
    BURST,
};

// ======================== CMD → 子系统 命令 ========================

/// 一级 Pitch 位置 (位置速度模式, 绝对位置见 robot_def.hpp PITCH1_*_RAD)
/// OFF: 失能卸力 (不发位置帧)
enum class Pitch1Pos : uint8_t { STOW, RAISED, OFF };

struct ChassisCmdData {
    // 摇杆平移 (m/s): 跟随 / 小陀螺时在云台系, 不跟随时在车头系; x 前正, y 左正
    float vx             = 0;
    float vy             = 0;
    ChassisMode mode     = ChassisMode::ZERO_FORCE;
    // 小 Yaw 相对大 Yaw 夹角 (deg, 俯视逆时针正, ±180, 小 Yaw 编码器); small_yaw_online 为 false 时无效
    float small_yaw_rel  = 0;
    bool  small_yaw_online = false;  // 小 Yaw 在线且闭环中; false 时大 Yaw 卸力、底盘不跟随
    float power_limit    = 80.0f;    // 裁判系统功率上限 (W)
    float buffer_energy  = 60.0f;    // 缓冲能量 (J)
};

struct GimbalCmdData {
    float yaw          = 0;          // 小 Yaw 目标 (deg, IMU yaw_total 坐标系)
    float pitch        = 0;          // 二级 Pitch 目标 (deg, IMU euler[1], 抬头正)
    GimbalMode mode    = GimbalMode::ZERO_FORCE;
    Pitch1Pos pitch1   = Pitch1Pos::RAISED;  // 上电即抬起
};

struct ShootCmdData {
    LoaderMode   load_mode     = LoaderMode::STOP;
    FrictionMode friction_mode = FrictionMode::OFF;
    uint8_t      rest_heat     = 0;  // 剩余枪口热量 (热量上限 - 当前热量, 截到 0~255); 0 时拨盘只允许退弹
};

// robot_task → vision_task: 发给视觉上位机的自瞄模式和弹道参数
struct VisionCmdData {
    vision::AimMode    aim_mode     = vision::AimMode::OFF;
    vision::EnemyColor enemy_color  = vision::EnemyColor::UNKNOWN;
    float              bullet_speed = 0;  // 弹道解算用弹速 (m/s)
};

// ======================== 子系统 → CMD 反馈 ========================

struct ChassisFeedData {
    float wz = 0;  // 当前下发的底盘旋转指令 (rad/s, 逆时针正), 供云台前馈补偿
};

struct GimbalFeedData {
    float yaw_total     = 0;      // 云台 yaw (deg, IMU 多圈), yaw 目标所在坐标系
    float pitch         = 0;      // 云台 pitch (deg, IMU euler[1], 抬头正)
    float small_yaw_rel = 0;      // 小 Yaw 相对大 Yaw 夹角 (deg, 俯视逆时针正, ±180, 编码器)
    bool  yaw_online    = false;  // 小 Yaw 在线且闭环中; false 时 robot_task 目标跟随反馈,
                                  // small_yaw_rel 无效, 大 Yaw 卸力, 底盘不跟随
    bool  pitch_online  = false;  // 二级 Pitch 在线且闭环中; false 时 robot_task 的 pitch 目标跟随反馈
};

static_assert(std::is_trivially_copyable_v<ChassisCmdData>);
static_assert(std::is_trivially_copyable_v<GimbalCmdData>);
static_assert(std::is_trivially_copyable_v<ShootCmdData>);
static_assert(std::is_trivially_copyable_v<VisionCmdData>);
static_assert(std::is_trivially_copyable_v<ChassisFeedData>);
static_assert(std::is_trivially_copyable_v<GimbalFeedData>);

// ======================== 双板通信数据 ========================

// 按物理方向定义, 两板共用同一份代码
#pragma pack(1)

// 云台板 → 底盘板: ChassisCmdData 中底盘板需要的字段 (含义同 ChassisCmdData)
struct Gimbal2ChassisData {
    ChassisMode chassis_mode     = ChassisMode::ZERO_FORCE;
    float       vx               = 0;  // m/s
    float       vy               = 0;  // m/s
    float       small_yaw_rel    = 0;  // deg, 俯视逆时针正
    uint8_t     small_yaw_online = 0;  // 1 = 小 Yaw 闭环中
};

// 底盘板 → 云台板: 裁判系统数据转发
struct Chassis2GimbalData {
    // 功率热量 (0x0202, 10Hz)
    uint16_t buffer_energy          = 0;  // 缓冲能量 (J)
    uint16_t shooter_17mm_heat      = 0;  // 17mm 枪口热量
    uint16_t shooter_42mm_heat      = 0;  // 42mm 枪口热量

    // 机器人状态 (0x0201, 10Hz)
    uint16_t shooter_heat_limit     = 0;  // 热量上限
    uint16_t shooter_cooling_value  = 0;  // 每秒冷却值
    uint16_t chassis_power_limit    = 0;  // 功率上限
    uint8_t  robot_level            = 0;  // 机器人等级
    uint8_t  robot_id               = 0;  // 机器人 ID (< 7 红方, > 7 蓝方)
    uint8_t  power_output           = 0;  // bit0:gimbal, bit1:chassis, bit2:shooter

    // 允许发弹量 (0x0208, 10Hz)
    uint16_t projectile_allowance_17mm = 0;
    uint16_t projectile_allowance_42mm = 0;
    uint16_t remaining_gold_coin       = 0;

    // 射击信息 (0x0207, 弹丸发射后)
    float    bullet_speed           = 0;  // 实测弹速 (m/s)

    // 比赛状态 (0x0001, 1Hz)
    uint8_t  game_progress          = 0;  // 比赛阶段

    // 增益 (0x0204, 3Hz)
    uint8_t  recovery_buff          = 0;
    uint16_t cooling_buff           = 0;  // 冷却增益 (具体值, uint16_t)
    uint16_t attack_buff            = 0;

    // 哨兵信息 (0x020D, 1Hz)
    uint32_t sentry_info            = 0;
    uint16_t sentry_info_2          = 0;
    // 1 = 底盘板裁判系统在线. 0 时上面各字段是最后一次在线时的值, 从未在线时为 0
    uint8_t  referee_online         = 0;
};
#pragma pack()

static_assert(std::is_trivially_copyable_v<Gimbal2ChassisData>);
static_assert(std::is_trivially_copyable_v<Chassis2GimbalData>);

// 板级自动切换 Tx/Rx 方向, 改 define 即全切
#if defined(GIMBAL_BOARD)
using BoardCommTxData = Gimbal2ChassisData;
using BoardCommRxData = Chassis2GimbalData;
#elif defined(CHASSIS_BOARD)
using BoardCommTxData = Chassis2GimbalData;
using BoardCommRxData = Gimbal2ChassisData;
#else // ONE_BOARD — 不使用双板通信, 保留类型定义供编译通过
using BoardCommTxData = Gimbal2ChassisData;
using BoardCommRxData = Chassis2GimbalData;
#endif

// ======================== Topic 实例 ========================

// IMU 姿态 (1 kHz, ins_task 发布)
inline Topic<InsData> ins_topic;

// 遥控器 (~70 Hz, ISR 回调发布)
inline Topic<remote::Dt7Data> remote_topic;

// CMD → 子系统 命令 (200 Hz, robot_task 发布)
// chassis_cmd_topic 发布者: ONE_BOARD / GIMBAL_BOARD 为 robot_task;
// CHASSIS_BOARD 为 comm_task (把云台板发来的 Gimbal2ChassisData 还原, 通信断开时发 ZERO_FORCE)
inline Topic<ChassisCmdData>  chassis_cmd_topic;
inline Topic<GimbalCmdData>   gimbal_cmd_topic;
inline Topic<ShootCmdData>    shoot_cmd_topic;
inline Topic<VisionCmdData>   vision_cmd_topic;

// 子系统 → CMD 反馈 (1 kHz, motor_task 里的子系统发布)
inline Topic<ChassisFeedData> chassis_feed_topic;
inline Topic<GimbalFeedData>  gimbal_feed_topic;

// 视觉通信接收数据 (ISR 回调发布)
inline Topic<vision::VisionRxData> vision_topic;

// 裁判系统数据 (10 Hz, referee_task 发布)
inline Topic<referee::RefereeData> referee_topic;

// 双板通信接收数据 (100 Hz, comm_task 发布). 收到第一组完整帧之前发布的是全零,
// 读的一方要用 CommIsOnline() 判断是否有效
inline Topic<BoardCommRxData> board_comm_topic;
