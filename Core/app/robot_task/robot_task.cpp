#include "robot_task.hpp"
#include "TaskManager.hpp"
#include "robot_def.hpp"
#include "robot_topics.hpp"
#include "math.hpp"
#include "vision_task.hpp"
#include "remote_task.hpp"
#include "referee_task.hpp"
#include "comm_task.hpp"
#include "ins_task.hpp"
#include "xTools.hpp"

// ======================== 协议与任务常量 ========================
// 手调参数 (灵敏度、阈值等) 在 robot_def.hpp

// 遥控器通道满杆值 (DT7 协议)
static constexpr float CH_FULL_SCALE = 660.0f;

// 任务周期
static constexpr uint32_t ROBOT_PERIOD_MS = 5;  // 200 Hz
static constexpr float    ROBOT_DT        = static_cast<float>(ROBOT_PERIOD_MS) / 1000.0f;

// ======================== 静态状态 ========================

static TopicReader<remote::Dt7Data>*       rc_reader          = nullptr;
static TopicReader<vision::VisionRxData>*  vision_reader      = nullptr;
static TopicReader<GimbalFeedData>*        gimbal_feed_reader = nullptr;
#if defined(GIMBAL_BOARD)
static TopicReader<Chassis2GimbalData>*    board_comm_reader  = nullptr;
#else
static TopicReader<referee::RefereeData>*  referee_reader     = nullptr;
#endif

static float yaw_target   = 0;
static float pitch_target = 0;
static GimbalMode last_mode = GimbalMode::ZERO_FORCE;
static bool pitch_home_pending = false;  // 卸力→上力后, 二级 Pitch 进入闭环时回水平

// ======================== 实现 ========================

// 摇杆通道 → [-1, 1], 死区内为 0
static float StickToUnit(int16_t ch) {
    if (ch > -CHASSIS_RC_DEADBAND && ch < CHASSIS_RC_DEADBAND) return 0.0f;
    return math::ClampAbs(static_cast<float>(ch) / CH_FULL_SCALE, 1.0f);
}

// robot_task 用到的裁判数据. online 为 false 时其余字段不可用
struct RefereeView {
    bool     online        = false;
    int32_t  heat_limit    = 0;  // 17mm 枪口热量上限
    int32_t  heat          = 0;  // 17mm 枪口当前热量
    uint8_t  robot_id      = 0;  // 红方 1-11, 蓝方 101-111
    float    bullet_speed  = 0;  // 最近一发的实测弹速 (m/s), 还没发过弹时为 0
    float    power_limit   = 0;  // 底盘功率上限 (W)
    float    buffer_energy = 0;  // 缓冲能量 (J)
};

// 单板读本板裁判系统. 云台板没有裁判系统, 读底盘板经双板通信转发的数据,
// 双板通信在线且底盘板裁判在线才算有效 (收到第一组帧之前 board_comm_topic 是全零)
static RefereeView ReadReferee() {
    RefereeView v;
#if defined(GIMBAL_BOARD)
    static Chassis2GimbalData d{};
    board_comm_reader->Read(d);
    v.online        = CommIsOnline() && d.referee_online != 0;
    v.heat_limit    = d.shooter_heat_limit;
    v.heat          = d.shooter_17mm_heat;
    v.robot_id      = d.robot_id;
    v.bullet_speed  = d.bullet_speed;
    v.power_limit   = static_cast<float>(d.chassis_power_limit);
    v.buffer_energy = static_cast<float>(d.buffer_energy);
#else
    static referee::RefereeData d{};
    referee_reader->Read(d);
    v.online        = RefereeIsOnline();
    v.heat_limit    = d.robot_status.shooter_barrel_heat_limit;
    v.heat          = d.power_heat.shooter_17mm_barrel_heat;
    v.robot_id      = d.robot_status.robot_id;
    v.bullet_speed  = d.shoot_data.initial_speed;
    v.power_limit   = static_cast<float>(d.robot_status.chassis_power_limit);
    v.buffer_energy = static_cast<float>(d.power_heat.buffer_energy);
#endif
    return v;
}

static vision::EnemyColor EnemyColorOf(uint8_t robot_id) {
    if (robot_id == 0) return vision::EnemyColor::UNKNOWN;  // 还没收到 0x0201
    return robot_id < 100 ? vision::EnemyColor::BLUE : vision::EnemyColor::RED;
}

static void RobotTick() {
    // 读取遥控器数据: 无新数据时保持上次有效帧 (任务 200Hz > 遥控 ~70Hz,
    // 若用局部零值会导致模式每周期抖回 ZERO_FORCE)
    static remote::Dt7Data rc{};
    rc_reader->Read(rc);

    // 读取视觉数据 (同理保持上次值)
    static vision::VisionRxData vision{};
    vision_reader->Read(vision);

    // 读取云台反馈 (IMU 姿态 + 小 Yaw 编码器相对角)
    static GimbalFeedData feed{};
    gimbal_feed_reader->Read(feed);

    const RefereeView ref = ReadReferee();

    // ---- 模式判断 ----
    // 遥控器离线时无条件 ZERO_FORCE; 非法拨杆值 (如 0) 落入 default 同样 ZERO_FORCE
    GimbalMode  mode         = GimbalMode::ZERO_FORCE;
    ChassisMode chassis_mode = ChassisMode::ZERO_FORCE;
    const bool  rc_online    = RemoteIsOnline();

    if (rc_online) {
        switch (rc.sw_r) {
        case remote::SwitchPos::DOWN:
            mode         = GimbalMode::ZERO_FORCE;
            chassis_mode = ChassisMode::ZERO_FORCE;
            break;
        case remote::SwitchPos::MID:
        case remote::SwitchPos::UP:
            // IMU 初始化失败时禁止云台上力: 冻结的姿态反馈会让 PID 误差
            // 无界增长, 云台全力矩撞限位
            mode         = InsIsReady() ? GimbalMode::GYRO_MODE
                                        : GimbalMode::ZERO_FORCE;
            if (rc.sw_l == remote::SwitchPos::UP)
                chassis_mode = ChassisMode::ROTATE;              // 小陀螺
            else if (rc.sw_r == remote::SwitchPos::UP)
                chassis_mode = ChassisMode::FOLLOW_GIMBAL_YAW;
            else
                chassis_mode = ChassisMode::NO_FOLLOW;
            break;
        default:
            break;
        }
    }

    // 模式切换: ZERO_FORCE → GYRO_MODE 时 yaw 从反馈同步, pitch 回水平
    if (mode == GimbalMode::GYRO_MODE && last_mode == GimbalMode::ZERO_FORCE) {
        yaw_target         = feed.yaw_total;
        pitch_home_pending = true;
    }
    if (mode != GimbalMode::GYRO_MODE) {
        pitch_home_pending = false;
    }

    if (mode == GimbalMode::GYRO_MODE) {
        // 二级 Pitch 进入闭环后才回水平 (上力前目标跟随反馈, 会被覆盖); 视觉/摇杆在此基础上叠加
        if (pitch_home_pending && feed.pitch_online) {
            pitch_target       = 0.0f;
            pitch_home_pending = false;
        }

        bool vision_active = (rc.sw_r == remote::SwitchPos::UP)
                             && VisionIsOnline()
                             && (vision.control == 1);

        if (vision_active) {
            // 视觉接管: 视觉给单圈绝对角 (rad), yaw 目标在 IMU 多圈系,
            // 取与当前 yaw 的劣弧差叠加, 避免多圈值与单圈值相差 360k 时转整圈
            const float vis_yaw_deg = vision.yaw * math::RAD_2_DEGREE;
            yaw_target   = feed.yaw_total + math::NormalizeDeg(vis_yaw_deg - feed.yaw_total);
            pitch_target = vision.pitch * math::RAD_2_DEGREE;
        } else {
            // 遥控器控制: 增量式. 左摇杆右推 → 俯视顺时针 (IMU yaw 逆时针正, 故减);
            // 上推 → 抬头 (IMU pitch 抬头正)
            float ch_yaw   = static_cast<float>(rc.ch_l_x) / CH_FULL_SCALE;
            float ch_pitch = static_cast<float>(rc.ch_l_y) / CH_FULL_SCALE;

            yaw_target   -= ch_yaw * YAW_SENSITIVITY * ROBOT_DT;
            pitch_target += ch_pitch * PITCH_SENSITIVITY * ROBOT_DT;
        }

        pitch_target = math::Clamp(pitch_target, PITCH_MIN_ANGLE, PITCH_MAX_ANGLE);

        // 趴下 (左拨杆下): 二级 Pitch 锁水平, 摇杆和视觉都不改 pitch; yaw 照常
        if (rc.sw_l == remote::SwitchPos::DOWN) pitch_target = 0.0f;
    }

    // 小 Yaw / 二级 Pitch 不出力 (未上电/掉线) 时目标跟随反馈, 恢复后从当前位置起步不突跳
    if (!feed.yaw_online) {
        yaw_target = feed.yaw_total;
    }
    if (!feed.pitch_online) {
        pitch_target = feed.pitch;
    }

    last_mode = mode;

    // ---- 发布视觉命令 ----
    // 敌方颜色和实测弹速在裁判数据有效时更新, 链路闪断时保持最后一次的值 (同剩余热量)
    static vision::EnemyColor enemy_color = vision::EnemyColor::UNKNOWN;
    static float bullet_speed = VISION_BULLET_SPEED;
    if (ref.online) {
        enemy_color = EnemyColorOf(ref.robot_id);
        if (ref.bullet_speed > 0) bullet_speed = ref.bullet_speed;
    }
    VisionCmdData vcmd{};
    vcmd.aim_mode     = (rc_online && rc.sw_r == remote::SwitchPos::UP)
                        ? vision::AimMode::AUTO_AIM
                        : vision::AimMode::OFF;
    vcmd.enemy_color  = enemy_color;
    vcmd.bullet_speed = bullet_speed;
    vision_cmd_topic.Publish(vcmd);

    // ---- 发布云台命令 ----
    GimbalCmdData cmd{};
    cmd.yaw   = yaw_target;
    cmd.pitch = pitch_target;
    cmd.mode  = mode;
    // 一级 Pitch: 左右拨杆都在下 → 失能 (此时全车电机无力); 只有左拨杆下 → 趴下 (过隧道);
    // 其余抬起; 遥控离线抬起. 底盘模式仍由右拨杆决定, 右上 + 左下 = 趴下 + 底盘跟随
    if (rc_online && rc.sw_l == remote::SwitchPos::DOWN)
        cmd.pitch1 = (rc.sw_r == remote::SwitchPos::DOWN) ? Pitch1Pos::OFF : Pitch1Pos::STOW;
    else
        cmd.pitch1 = Pitch1Pos::RAISED;
    gimbal_cmd_topic.Publish(cmd);

    // ---- 发布底盘命令 ----
    ChassisCmdData ccmd{};
    ccmd.mode = chassis_mode;
    if (chassis_mode != ChassisMode::ZERO_FORCE) {
        // DT7 通道: 上/右为正; 底盘 y 左正, 故横向取反
        // 右摇杆平移, 左摇杆控云台
        ccmd.vx =  StickToUnit(rc.ch_r_y) * CHASSIS_RC_MAX_V;
        ccmd.vy = -StickToUnit(rc.ch_r_x) * CHASSIS_RC_MAX_V;
    }
    ccmd.small_yaw_rel    = feed.small_yaw_rel;
    ccmd.small_yaw_online = feed.yaw_online;
    // 云台板上这两个字段不进双板通信, 底盘板的 comm_task 用本板裁判数据重新填
    if (ref.online) {
        ccmd.power_limit   = ref.power_limit;
        ccmd.buffer_energy = ref.buffer_energy;
    }
    chassis_cmd_topic.Publish(ccmd);

    // ---- 发布发射命令 ----
    // 右拨杆中位、上位整车上力时才允许发射; 下位卸力和非法拨杆值都不发射
    const bool powered = rc.sw_r == remote::SwitchPos::MID || rc.sw_r == remote::SwitchPos::UP;
    ShootCmdData scmd{};
    if (rc_online && powered && rc.sw_l == remote::SwitchPos::UP) {
        scmd.friction_mode = FrictionMode::ON;
        // 拨轮下压连发, 上抬退弹 (方向若与实车相反, 调换两处阈值符号)
        if (rc.dial < -DIAL_THRESHOLD)
            scmd.load_mode = LoaderMode::BURST;
        else if (rc.dial > DIAL_THRESHOLD)
            scmd.load_mode = LoaderMode::REVERSE;
        else
            scmd.load_mode = LoaderMode::STOP;
    }
    // 剩余热量: 裁判数据有效时用真实值; 从未有效视为台架调试不限制;
    // 比赛中链路闪断则锁存最后一次真实值, 避免掉线瞬间绕过热量保护
    static uint8_t rest_heat_latch = 255;
    if (ref.online) {
        const int32_t rest = ref.heat_limit - ref.heat;
        rest_heat_latch = static_cast<uint8_t>(math::Clamp(static_cast<float>(rest), 0.0f, 255.0f));
    }
    scmd.rest_heat = rest_heat_latch;
    shoot_cmd_topic.Publish(scmd);
}

void RobotTaskStart() {
    // 调度器启动前订阅 (Topic 时序约束)
    rc_reader          = remote_topic.Subscribe();
    vision_reader      = vision_topic.Subscribe();
    gimbal_feed_reader = gimbal_feed_topic.Subscribe();
#if defined(GIMBAL_BOARD)
    board_comm_reader  = board_comm_topic.Subscribe();
    const bool referee_subscribed = board_comm_reader != nullptr;
#else
    referee_reader     = referee_topic.Subscribe();
    const bool referee_subscribed = referee_reader != nullptr;
#endif
    if (!rc_reader || !vision_reader || !gimbal_feed_reader || !referee_subscribed)
        DEBUG_DEADLOCK("[robot_task] topic subscribers full");

    static TaskManager robot_task({
        .name       = "robot",
        .stack_size = 512,
        .priority   = osPriorityAboveNormal,
        .period_ms  = ROBOT_PERIOD_MS,
        .task_func  = RobotTick,
    });
}
