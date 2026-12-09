#pragma once

#include "math.hpp"

#include <array>
#include <cmath>
#include <cstddef>

/// 舵轮底盘运动学 (纯函数, 无硬件依赖)
///
/// 坐标系 (俯视): x 前, y 左, wz 逆时针为正; 航向角 0° 指向 x, 逆时针为正。
/// 逆解、等比限幅、舵向优化与 cos³ 补偿移植自 LYHrmer/Rudder-Swerve-Control (MIT),
/// 旋转分量改为按各轮实际坐标计算, wz 单位为 rad/s。
namespace swerve {

/// 轮组安装位置 (m, 底盘系)
struct WheelPos {
    float x;
    float y;
};

/// 单轮运动学目标
struct WheelTarget {
    float speed;        // 轮线速度 (m/s), 逆解输出恒 ≥ 0
    float heading_deg;  // 轮子朝向 (deg, [-180, 180])
};

/// 舵向优化结果
struct SteerCmd {
    float delta_deg;    // 舵向还需转动的角度 (deg, [-90, 90])
    float drive_scale;  // 驱动轮速系数: 方向 (±1) × cos³(delta)
};

/// 角度归一化到 [-180, 180]
inline float NormalizeDeg(float deg) {
    deg = std::fmod(deg, 360.0f);
    if (deg > 180.0f)  deg -= 360.0f;
    if (deg < -180.0f) deg += 360.0f;
    return deg;
}

/// 逆解: 机体速度 (vx, vy m/s; wz rad/s) → 各轮速度与朝向
template <std::size_t N>
std::array<WheelTarget, N> Inverse(float vx, float vy, float wz,
                                   const std::array<WheelPos, N>& pos) {
    std::array<WheelTarget, N> out{};
    for (std::size_t i = 0; i < N; ++i) {
        const float wx = vx - wz * pos[i].y;
        const float wy = vy + wz * pos[i].x;
        out[i].speed = std::sqrt(wx * wx + wy * wy);
        out[i].heading_deg = std::atan2(wy, wx) * math::RAD_2_DEGREE;
    }
    return out;
}

/// 等比限幅: 任一轮超过 max_speed 时所有轮按同一比例缩小, 保持合速度方向
/// @return 缩放比例 k (0, 1], 机体实际速度 = 指令 × k
template <std::size_t N>
float Desaturate(std::array<WheelTarget, N>& wheels, float max_speed) {
    float peak = 0.0f;
    for (const auto& w : wheels) peak = std::fmax(peak, w.speed);
    if (peak <= max_speed) return 1.0f;
    const float k = max_speed / peak;
    for (auto& w : wheels) w.speed *= k;
    return k;
}

/// 舵向优化: 走劣弧; 误差超过 90° 时舵向少转 180° 并反转驱动;
/// 驱动按 cos³(误差) 衰减, 舵向未对准时少出力防侧滑。
/// |误差| < align_deadband_deg 视为已对准 (cos³ 取 1), 避免四轮转速因微小误差不一致
inline SteerCmd Optimize(float target_heading_deg, float current_heading_deg,
                         float align_deadband_deg) {
    float err = NormalizeDeg(target_heading_deg - current_heading_deg);
    float dir = 1.0f;
    if (err > 90.0f) {
        err -= 180.0f;
        dir = -1.0f;
    } else if (err < -90.0f) {
        err += 180.0f;
        dir = -1.0f;
    }
    float c = 1.0f;
    if (std::fabs(err) >= align_deadband_deg) {
        // |err| ≤ 90° 时 cos ≥ 0; 钳位防止 90° 处浮点误差把方向翻负
        c = std::fmax(0.0f, std::cos(err * math::DEGREE_2_RAD));
    }
    return {err, dir * c * c * c};
}

} // namespace swerve
