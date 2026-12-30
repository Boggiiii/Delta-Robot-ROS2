#include <cmath>
#include <vector>
#include <gtest/gtest.h>
#include <direct_kinematics.h>
#include <inverse_kinematics.h>
#include <spline_trajectory.h>

TEST(Smoothstep, StartsAndStopsSmoothly) {
    EXPECT_DOUBLE_EQ(smoothstep(0.0), 0.0);
    EXPECT_DOUBLE_EQ(smoothstep(0.5), 0.5);
    EXPECT_DOUBLE_EQ(smoothstep(1.0), 1.0);

    const double h = 1e-4;
    EXPECT_NEAR(smoothstep(h) / h, 0.0, 1e-6);                  // speed at the start
    EXPECT_NEAR((1.0 - smoothstep(1.0 - h)) / h, 0.0, 1e-6);    // speed at the end
    for (double tau = 0.0; tau < 1.0; tau += 0.01) {
        EXPECT_LE(smoothstep(tau), smoothstep(tau + 0.01));
    }
}

TEST(CubicSpline, PassesThroughItsPoints) {
    const std::vector<double> t{0.0, 10.0, 25.0, 60.0};
    const std::vector<double> x{0.0, 30.0, -10.0, 5.0};
    const std::vector<double> y{1.0, -20.0, 15.0, 0.0};
    const std::vector<double> z{-73.0, -110.0, -120.0, -108.0};
    const CubicSpline spline(t, x, y, z);
    for (size_t k = 0; k < t.size(); ++k) {
        const auto p = spline.evaluate(t[k]);
        EXPECT_NEAR(p[0], x[k], 1e-9);
        EXPECT_NEAR(p[1], y[k], 1e-9);
        EXPECT_NEAR(p[2], z[k], 1e-9);
    }
}

TEST(CubicSpline, HasNoKinksAtItsPoints) {
    const std::vector<double> t{0.0, 10.0, 25.0, 60.0};
    const std::vector<double> x{0.0, 30.0, -10.0, 5.0};
    const CubicSpline spline(t, x, x, x);
    const double h = 1e-5;
    for (const double knot : {10.0, 25.0}) {
        const double before = (spline.evaluate(knot)[0] - spline.evaluate(knot - h)[0]) / h;
        const double after = (spline.evaluate(knot + h)[0] - spline.evaluate(knot)[0]) / h;
        EXPECT_NEAR(before, after, 1e-3);
    }
}

TEST(CubicSpline, TwoPointsGiveAStraightLine) {
    const CubicSpline spline({0.0, 10.0}, {0.0, 20.0}, {0.0, -10.0}, {-100.0, -110.0});
    const auto p = spline.evaluate(2.5);
    EXPECT_NEAR(p[0], 5.0, 1e-9);
    EXPECT_NEAR(p[1], -2.5, 1e-9);
    EXPECT_NEAR(p[2], -102.5, 1e-9);
}

// The goals of example_trajectories.txt, each from home. The spline overshoots
// its points, so the whole path is checked, with the planner's 0.5 deg margin.
TEST(ExampleGoals, StayWithinTheMotorRange) {
    struct Goal { std::vector<double> x, y, z; };
    const std::vector<Goal> goals = {
        {{30, 30, -30, -30}, {0, 30, 30, 0}, {-110, -112, -112, -110}},
        {{0, 28, -28}, {30, -20, -20}, {-112, -112, -112}},
        {{-30, -10, 10, 30}, {0, 25, -25, 0}, {-110, -114, -114, -110}},
        {{30, 0, -30}, {0, 0, 0}, {-108, -122, -108}},
        {{0, 20, -25}, {0, 20, -25}, {-120, -110, -90}}};
    const double zero[3] = {0.0, 0.0, 0.0};
    const auto home = direct_kinematics(zero);

    for (size_t g = 0; g < goals.size(); ++g) {
        std::vector<double> x{home[0] * 1000.0}, y{home[1] * 1000.0}, z{home[2] * 1000.0}, t{0.0};
        for (size_t i = 0; i < goals[g].x.size(); ++i) {
            x.push_back(goals[g].x[i]);
            y.push_back(goals[g].y[i]);
            z.push_back(goals[g].z[i]);
            t.push_back(t.back() + std::hypot(x[i + 1] - x[i], y[i + 1] - y[i], z[i + 1] - z[i]));
        }
        const CubicSpline spline(t, x, y, z);
        for (int i = 0; i <= 2000; ++i) {
            const auto p = spline.evaluate(t.back() * i / 2000.0);
            for (const double alpha_deg : {alpha_1_deg, alpha_2_deg, alpha_3_deg}) {
                double phi[3];
                inverse_kinematics(p.data(), alpha_deg, phi);
                ASSERT_TRUE(phi[0] >= -0.5 && phi[0] <= 90.5)  // false for NaN too
                    << "goal " << g + 1 << ": " << phi[0] << " deg at "
                    << p[0] << ", " << p[1] << ", " << p[2];
            }
        }
    }
}
