#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include <gtest/gtest.h>
#include <direct_kinematics.h>
#include <inverse_kinematics.h>
#include <spline_trajectory.h>
#include <trajectory_planner.h>

TEST(Smoothstep, StartsAndStopsSmoothly) {
    EXPECT_DOUBLE_EQ(smoothstep(0.0), 0.0);
    EXPECT_DOUBLE_EQ(smoothstep(0.5), 0.5);
    EXPECT_DOUBLE_EQ(smoothstep(1.0), 1.0);

    const double h = 1e-4;
    EXPECT_NEAR(smoothstep(h) / h, 0.0, 1e-6);                  // speed at the start
    EXPECT_NEAR((1.0 - smoothstep(1.0 - h)) / h, 0.0, 1e-6);    // speed at the end
    for (int i = 0; i < 100; ++i) {
        EXPECT_LE(smoothstep(i / 100.0), smoothstep((i + 1) / 100.0));
    }
}

TEST(CubicSpline, PassesThroughItsPoints) {
    const std::vector<double> t{0.0, 10.0, 25.0, 60.0};
    const std::vector<std::array<double, 3>> points{
        {0.0, 1.0, -73.0}, {30.0, -20.0, -110.0}, {-10.0, 15.0, -120.0}, {5.0, 0.0, -108.0}};
    const CubicSpline spline(t, points);
    for (size_t k = 0; k < t.size(); ++k) {
        const auto p = spline.evaluate(t[k]);
        for (size_t axis = 0; axis < 3; ++axis) {
            EXPECT_NEAR(p[axis], points[k][axis], 1e-9);
        }
    }
}

TEST(CubicSpline, HasNoKinksAtItsPoints) {
    const std::vector<double> t{0.0, 10.0, 25.0, 60.0};
    const CubicSpline spline(t, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {-10.0, 0.0, 0.0}, {5.0, 0.0, 0.0}});
    const double h = 1e-5;
    for (const double knot : {10.0, 25.0}) {
        const double before = (spline.evaluate(knot)[0] - spline.evaluate(knot - h)[0]) / h;
        const double after = (spline.evaluate(knot + h)[0] - spline.evaluate(knot)[0]) / h;
        EXPECT_NEAR(before, after, 1e-3);
    }
}

TEST(CubicSpline, TwoPointsGiveAStraightLine) {
    const CubicSpline spline({0.0, 10.0}, {{0.0, 0.0, -100.0}, {20.0, -10.0, -110.0}});
    const auto p = spline.evaluate(2.5);
    EXPECT_NEAR(p[0], 5.0, 1e-9);
    EXPECT_NEAR(p[1], -2.5, 1e-9);
    EXPECT_NEAR(p[2], -102.5, 1e-9);
}

using Points = std::vector<std::array<double, 3>>;

// The goals of example_trajectories.md.
static const std::vector<Points> example_goals = {
    {{30, 0, -110}, {30, 30, -112}, {-30, 30, -112}, {-30, 0, -110}},
    {{0, 30, -112}, {28, -20, -112}, {-28, -20, -112}},
    {{-30, 0, -110}, {-10, 25, -114}, {10, -25, -114}, {30, 0, -110}},
    {{30, 0, -108}, {0, 0, -122}, {-30, 0, -108}},
    {{0, 0, -120}, {20, 20, -110}, {-25, -25, -90}}};

static const MoveLimits default_limits{3.0, 45.0};  // the planner's default parameters
static const std::array<double, 3> centre{0.0, 0.0, -110.0};

// Platform position [mm] for three motor angles [deg].
static std::array<double, 3> position_at(double motor_1_deg, double motor_2_deg, double motor_3_deg) {
    const double angles_deg[3] = {motor_1_deg, motor_2_deg, motor_3_deg};
    const auto joints = direct_kinematics(angles_deg);
    return {joints[0] * 1000.0, joints[1] * 1000.0, joints[2] * 1000.0};
}

static std::array<double, 3> motor_angles_at(const Waypoint& waypoint) {
    const double position[3] = {waypoint.x, waypoint.y, waypoint.z};
    const double alphas_deg[3] = {alpha_1_deg, alpha_2_deg, alpha_3_deg};
    std::array<double, 3> angles_deg{};
    for (size_t arm = 0; arm < 3; ++arm) {
        double phi[3];
        inverse_kinematics(position, alphas_deg[arm], phi);
        angles_deg[arm] = phi[0];
    }
    return angles_deg;
}

static void expect_refused(const TrajectoryPlan& plan, const std::string& reason) {
    EXPECT_TRUE(plan.waypoints.empty());
    EXPECT_NE(plan.error.find(reason), std::string::npos) << "error: " << plan.error;
}

// The spline overshoots its points, so the whole path is checked.
TEST(ExampleGoals, StayWithinTheMotorRangeAndSpeedLimit) {
    for (size_t g = 0; g < example_goals.size(); ++g) {
        SCOPED_TRACE(testing::Message() << "goal " << g + 1);
        const auto plan = plan_trajectory(position_at(0, 0, 0), example_goals[g], default_limits);
        ASSERT_FALSE(plan.waypoints.empty()) << plan.error;

        std::array<double, 3> previous{0.0, 0.0, 0.0};  // home
        double peak_deg_s = 0.0;
        for (const auto& waypoint : plan.waypoints) {
            const auto angles_deg = motor_angles_at(waypoint);
            for (size_t arm = 0; arm < 3; ++arm) {
                ASSERT_TRUE(angles_deg[arm] >= -0.5 && angles_deg[arm] <= 90.5)  // false for NaN too
                    << angles_deg[arm] << " deg at " << waypoint.x << ", " << waypoint.y << ", " << waypoint.z;
                peak_deg_s = std::max(peak_deg_s, std::fabs(angles_deg[arm] - previous[arm]) * SEND_RATE_HZ);
            }
            previous = angles_deg;
        }
        EXPECT_LE(peak_deg_s, 45.01);
        EXPECT_GE(peak_deg_s, 44.0);  // stretched, but not more than needed
        EXPECT_GT(plan.duration_s, 3.0);
    }
}

TEST(Planner, HeadsToEachViaPointAndEndsAtTheLast) {
    for (const auto& goal : example_goals) {
        const auto plan = plan_trajectory(position_at(0, 0, 0), goal, default_limits);
        ASSERT_FALSE(plan.waypoints.empty()) << plan.error;
        EXPECT_EQ(plan.waypoints.front().via_index, 0u);
        for (size_t i = 1; i < plan.waypoints.size(); ++i) {
            const auto step = plan.waypoints[i].via_index - plan.waypoints[i - 1].via_index;
            EXPECT_LE(step, 1u);  // never back, and none skipped
        }
        const auto& last = plan.waypoints.back();
        EXPECT_EQ(last.via_index, goal.size() - 1);
        EXPECT_NEAR(last.x, goal.back()[0], 1e-9);
        EXPECT_NEAR(last.y, goal.back()[1], 1e-9);
        EXPECT_NEAR(last.z, goal.back()[2], 1e-9);
    }
}

TEST(Planner, KeepsTheMoveDurationOfASlowMove) {
    const auto plan = plan_trajectory(centre, {{5.0, 0.0, -110.0}}, default_limits);
    EXPECT_DOUBLE_EQ(plan.duration_s, 3.0);
    EXPECT_EQ(plan.waypoints.size(), 90u);  // 3 s at 30 Hz
}

TEST(Planner, StretchesAMoveThatIsTooFast) {
    const Points goal = {{30.0, 0.0, -110.0}};
    const auto normal = plan_trajectory(centre, goal, {0.1, 45.0});
    const auto slow = plan_trajectory(centre, goal, {0.1, 22.5});
    EXPECT_GT(normal.duration_s, 0.1);
    EXPECT_NEAR(slow.duration_s, 2.0 * normal.duration_s, 1e-9);
}

TEST(Planner, RefusesAMoveOver600Seconds) {
    const Points goal = {{5.0, 0.0, -110.0}};
    EXPECT_EQ(plan_trajectory(centre, goal, {600.0, 45.0}).waypoints.size(), 18000u);
    expect_refused(plan_trajectory(centre, goal, {600.1, 45.0}), "Move would take 600.1 s");
    expect_refused(plan_trajectory(centre, goal, {3.0, 0.001}), "Move would take");
}

TEST(Planner, ToleratesHalfADegreeOutsideTheMotorRange) {
    std::array<double, 3> angles_deg{};
    std::string error;
    EXPECT_TRUE(motor_angles(position_at(-0.4, 10.0, 10.0), angles_deg, error));
    EXPECT_TRUE(motor_angles(position_at(80.0, 90.4, 80.0), angles_deg, error));
    EXPECT_EQ(error, "");
    EXPECT_FALSE(motor_angles(position_at(-0.6, 10.0, 10.0), angles_deg, error));
    EXPECT_NE(error.find("motor 1 at -0.60 deg"), std::string::npos) << error;
    EXPECT_FALSE(motor_angles(position_at(80.0, 90.6, 80.0), angles_deg, error));
    EXPECT_NE(error.find("motor 2 at 90.60 deg"), std::string::npos) << error;
}

// Goal 4 dips to about -0.18 deg and must still succeed.
TEST(Planner, ReportsASmallExcursionWithoutRefusing) {
    const auto plan = plan_trajectory(position_at(0, 0, 0), example_goals[3], default_limits);
    EXPECT_FALSE(plan.waypoints.empty());
    EXPECT_NEAR(plan.check.value_or(PathCheck{}).lowest_deg, -0.18, 0.02);
}

TEST(Planner, RefusesABadPointAnywhereOnThePath) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    expect_refused(plan_trajectory(centre, {{0.0, 0.0, -300.0}}, default_limits), "aborting before any motion");
    // Starts and ends at good points.
    expect_refused(plan_trajectory(centre, {{0.0, 200.0, -110.0}, {0.0, 0.0, -112.0}}, default_limits),
                   "aborting before any motion");
    expect_refused(plan_trajectory(centre, {{nan, 0.0, -110.0}}, default_limits), "unreachable");
}

TEST(Planner, SendsOnePointWhenAlreadyThere) {
    const auto plan = plan_trajectory(centre, {centre}, default_limits);
    ASSERT_EQ(plan.waypoints.size(), 1u);
    EXPECT_EQ(plan.waypoints[0].z, centre[2]);
    EXPECT_FALSE(plan.check);

    const std::array<double, 3> too_low{0.0, 0.0, -300.0};
    expect_refused(plan_trajectory(too_low, {too_low}, default_limits), "unreachable");
}
