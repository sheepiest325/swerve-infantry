#include <gtest/gtest.h>

#include "swerve_kinematics.hpp"

#include <array>
#include <cmath>

namespace {

// 正方形布置: 边长 362.13 mm → 半边长 0.181065 m, 轮心到中心 0.256065 m
constexpr float A = 0.181065f;
constexpr float R = 0.256065f;
constexpr float TOL = 1e-4f;

// 顺序 LF, RF, LB, RB
const std::array<swerve::WheelPos, 4> POS = {{
    { A,  A},
    { A, -A},
    {-A,  A},
    {-A, -A},
}};

float Cube(float x) { return x * x * x; }
float CosDeg(float deg) { return std::cos(deg * math::DEGREE_2_RAD); }
float SinDeg(float deg) { return std::sin(deg * math::DEGREE_2_RAD); }

TEST(SwerveNormalize, WrapsIntoHalfOpenRange) {
    EXPECT_NEAR(swerve::NormalizeDeg(0.0f), 0.0f, TOL);
    EXPECT_NEAR(swerve::NormalizeDeg(190.0f), -170.0f, TOL);
    EXPECT_NEAR(swerve::NormalizeDeg(-190.0f), 170.0f, TOL);
    EXPECT_NEAR(swerve::NormalizeDeg(725.0f), 5.0f, TOL);
    EXPECT_NEAR(swerve::NormalizeDeg(-725.0f), -5.0f, TOL);
    EXPECT_NEAR(std::fabs(swerve::NormalizeDeg(540.0f)), 180.0f, TOL);
}

TEST(SwerveInverse, PureForwardAllWheelsForward) {
    auto t = swerve::Inverse(1.2f, 0.0f, 0.0f, POS);
    for (const auto& w : t) {
        EXPECT_NEAR(w.speed, 1.2f, TOL);
        EXPECT_NEAR(w.heading_deg, 0.0f, TOL);
    }
}

TEST(SwerveInverse, PureLeftAllWheelsAt90) {
    auto t = swerve::Inverse(0.0f, 0.8f, 0.0f, POS);
    for (const auto& w : t) {
        EXPECT_NEAR(w.speed, 0.8f, TOL);
        EXPECT_NEAR(w.heading_deg, 90.0f, TOL);
    }
}

TEST(SwerveInverse, PureBackwardHeadingIs180) {
    auto t = swerve::Inverse(-1.0f, 0.0f, 0.0f, POS);
    for (const auto& w : t) {
        EXPECT_NEAR(w.speed, 1.0f, TOL);
        EXPECT_NEAR(std::fabs(w.heading_deg), 180.0f, TOL);
    }
}

TEST(SwerveInverse, PureCcwRotationIsTangential) {
    const float wz = 2.0f;
    auto t = swerve::Inverse(0.0f, 0.0f, wz, POS);
    // 逆时针: LF 朝左后 135°, RF 朝左前 45°, LB 朝右后 -135°, RB 朝右前 -45°
    const float expect_heading[4] = {135.0f, 45.0f, -135.0f, -45.0f};
    for (std::size_t i = 0; i < 4; ++i) {
        EXPECT_NEAR(t[i].speed, wz * R, TOL) << i;
        EXPECT_NEAR(t[i].heading_deg, expect_heading[i], TOL) << i;
        // 切向: 轮速向量与半径向量垂直
        const float vx = t[i].speed * CosDeg(t[i].heading_deg);
        const float vy = t[i].speed * SinDeg(t[i].heading_deg);
        EXPECT_NEAR(vx * POS[i].x + vy * POS[i].y, 0.0f, TOL) << i;
    }
}

TEST(SwerveInverse, CombinedMotionMatchesRigidBody) {
    const float vx = 0.7f, vy = -0.4f, wz = -1.5f;
    auto t = swerve::Inverse(vx, vy, wz, POS);
    for (std::size_t i = 0; i < 4; ++i) {
        // 刚体速度场: v_i = v + w × r_i
        const float ex = vx - wz * POS[i].y;
        const float ey = vy + wz * POS[i].x;
        EXPECT_NEAR(t[i].speed * CosDeg(t[i].heading_deg), ex, TOL) << i;
        EXPECT_NEAR(t[i].speed * SinDeg(t[i].heading_deg), ey, TOL) << i;
    }
}

TEST(SwerveInverse, ZeroCommandGivesZeroSpeed) {
    auto t = swerve::Inverse(0.0f, 0.0f, 0.0f, POS);
    for (const auto& w : t) {
        EXPECT_EQ(w.speed, 0.0f);
        EXPECT_FALSE(std::isnan(w.heading_deg));
    }
}

TEST(SwerveDesaturate, NoChangeUnderLimit) {
    auto t = swerve::Inverse(1.0f, 0.5f, 1.0f, POS);
    auto before = t;
    swerve::Desaturate(t, 10.0f);
    for (std::size_t i = 0; i < 4; ++i) {
        EXPECT_EQ(t[i].speed, before[i].speed);
        EXPECT_EQ(t[i].heading_deg, before[i].heading_deg);
    }
}

TEST(SwerveDesaturate, ScalesAllWheelsByPeakRatio) {
    auto t = swerve::Inverse(2.0f, 0.0f, 4.0f, POS);
    auto before = t;
    float peak = 0;
    for (const auto& w : before) peak = std::fmax(peak, w.speed);
    ASSERT_GT(peak, 2.5f);
    swerve::Desaturate(t, 2.5f);
    float new_peak = 0;
    for (std::size_t i = 0; i < 4; ++i) {
        EXPECT_NEAR(t[i].speed, before[i].speed * 2.5f / peak, TOL) << i;
        EXPECT_EQ(t[i].heading_deg, before[i].heading_deg) << i;
        new_peak = std::fmax(new_peak, t[i].speed);
    }
    EXPECT_NEAR(new_peak, 2.5f, TOL);
}

TEST(SwerveOptimize, SmallErrorTurnsDirectly) {
    auto c = swerve::Optimize(30.0f, 0.0f, 3.0f);
    EXPECT_NEAR(c.delta_deg, 30.0f, TOL);
    EXPECT_NEAR(c.drive_scale, Cube(CosDeg(30.0f)), TOL);
}

TEST(SwerveOptimize, LargeErrorFlipsDrive) {
    auto c = swerve::Optimize(120.0f, 0.0f, 3.0f);
    EXPECT_NEAR(c.delta_deg, -60.0f, TOL);
    EXPECT_NEAR(c.drive_scale, -Cube(CosDeg(60.0f)), TOL);

    c = swerve::Optimize(-120.0f, 0.0f, 3.0f);
    EXPECT_NEAR(c.delta_deg, 60.0f, TOL);
    EXPECT_NEAR(c.drive_scale, -Cube(CosDeg(60.0f)), TOL);
}

TEST(SwerveOptimize, ShortArcAcrossWrap) {
    // 当前 170°, 目标 -170°: 应正转 20°, 而不是反转 340°
    auto c = swerve::Optimize(-170.0f, 170.0f, 3.0f);
    EXPECT_NEAR(c.delta_deg, 20.0f, TOL);
    EXPECT_GT(c.drive_scale, 0.0f);
}

TEST(SwerveOptimize, ReverseTargetFlipsWithoutTurning) {
    auto c = swerve::Optimize(180.0f, 0.0f, 3.0f);
    EXPECT_NEAR(c.delta_deg, 0.0f, TOL);
    EXPECT_NEAR(c.drive_scale, -1.0f, TOL);
}

TEST(SwerveOptimize, DeadbandTreatsTinyErrorAsAligned) {
    auto c = swerve::Optimize(2.0f, 0.0f, 3.0f);
    EXPECT_NEAR(c.delta_deg, 2.0f, TOL);
    EXPECT_EQ(c.drive_scale, 1.0f);

    c = swerve::Optimize(182.0f, 0.0f, 3.0f);
    EXPECT_NEAR(c.delta_deg, 2.0f, TOL);
    EXPECT_EQ(c.drive_scale, -1.0f);
}

TEST(SwerveOptimize, NinetyDegreeErrorStopsDrive) {
    auto c = swerve::Optimize(90.0f, 0.0f, 3.0f);
    EXPECT_NEAR(std::fabs(c.delta_deg), 90.0f, TOL);
    EXPECT_NEAR(c.drive_scale, 0.0f, TOL);
}

// 优化后的 (舵向, 驱动方向) 必须与目标速度方向一致, 且舵向最多转 90°
TEST(SwerveOptimize, PreservesGroundVelocityDirection) {
    for (int ti = -180; ti <= 180; ti += 15) {
        for (int ci = -540; ci <= 540; ci += 35) {
            const float target = static_cast<float>(ti);
            const float current = static_cast<float>(ci);
            auto c = swerve::Optimize(target, current, 3.0f);
            ASSERT_LE(std::fabs(c.delta_deg), 90.0f + TOL) << ti << " " << ci;
            const float sign = c.drive_scale >= 0 ? 1.0f : -1.0f;
            const float h = current + c.delta_deg;
            EXPECT_NEAR(sign * CosDeg(h), CosDeg(target), 1e-3f) << ti << " " << ci;
            EXPECT_NEAR(sign * SinDeg(h), SinDeg(target), 1e-3f) << ti << " " << ci;
        }
    }
}

}  // namespace
