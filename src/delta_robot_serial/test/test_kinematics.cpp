#include <cmath>
#include <gtest/gtest.h>
#include <direct_kinematics.h>
#include <inverse_kinematics.h>

// Motor angles [deg] for a position [mm].
static void solve_arms(const double position[3], double angles_deg[3]) {
    const double alphas_deg[3] = {alpha_1_deg, alpha_2_deg, alpha_3_deg};
    for (int arm = 0; arm < 3; ++arm) {
        double phi[3];
        inverse_kinematics(position, alphas_deg[arm], phi);
        angles_deg[arm] = phi[0];
    }
}

TEST(Kinematics, PositionSurvivesTheRoundTrip) {
    for (double x = -30.0; x <= 30.0; x += 5.0) {
        for (double y = -30.0; y <= 30.0; y += 5.0) {
            for (double z = -122.0; z <= -108.0; z += 2.0) {
                SCOPED_TRACE(testing::Message() << x << ", " << y << ", " << z);
                const double position[3] = {x, y, z};
                double angles_deg[3];
                solve_arms(position, angles_deg);
                const auto joints = direct_kinematics(angles_deg);
                ASSERT_EQ(joints.size(), 12u);
                EXPECT_NEAR(joints[0] * 1000.0, x, 1e-6);
                EXPECT_NEAR(joints[1] * 1000.0, y, 1e-6);
                EXPECT_NEAR(joints[2] * 1000.0, z, 1e-6);
            }
        }
    }
}

TEST(Kinematics, MotorAnglesSurviveTheRoundTrip) {
    for (int a = 0; a <= 90; a += 10) {
        for (int b = 0; b <= 90; b += 10) {
            for (int c = 0; c <= 90; c += 10) {
                SCOPED_TRACE(testing::Message() << a << ", " << b << ", " << c);
                const double expected[3] = {double(a), double(b), double(c)};
                const auto joints = direct_kinematics(expected);
                const double position[3] = {joints[0] * 1000.0, joints[1] * 1000.0, joints[2] * 1000.0};
                double angles_deg[3];
                solve_arms(position, angles_deg);
                for (int arm = 0; arm < 3; ++arm) {
                    EXPECT_NEAR(angles_deg[arm], expected[arm], 1e-6);
                }
            }
        }
    }
}

TEST(Kinematics, HomeIsBelowTheCentre) {
    const double zero[3] = {0.0, 0.0, 0.0};
    const auto joints = direct_kinematics(zero);
    EXPECT_NEAR(joints[0], 0.0, 1e-9);
    EXPECT_NEAR(joints[1], 0.0, 1e-9);
    EXPECT_NEAR(joints[2] * 1000.0, -72.7, 0.1);
}

// 0 would be a valid motor angle, so a failure must be NaN in all three fields.
TEST(Kinematics, UnreachablePositionGivesNaN) {
    const double too_low[3] = {0.0, 0.0, -300.0};
    const double too_far_sideways[3] = {0.0, 200.0, -110.0};
    for (const auto* position : {too_low, too_far_sideways}) {
        double phi[3] = {0.0, 0.0, 0.0};
        inverse_kinematics(position, alpha_1_deg, phi);
        EXPECT_TRUE(std::isnan(phi[0]));
        EXPECT_TRUE(std::isnan(phi[1]));
        EXPECT_TRUE(std::isnan(phi[2]));
    }
}
