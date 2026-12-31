#ifndef TRAJECTORY_PLANNER_H
#define TRAJECTORY_PLANNER_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
#include <inverse_kinematics.h>
#include <spline_trajectory.h>

// Plans and checks a whole move before anything is sent to the robot. No ROS in
// here, so that it can be tested without a running node.

const double SEND_RATE_HZ = 30.0;      // sets the step size, not the speed
const double RANGE_MARGIN_DEG = 0.5;   // tolerated outside the servos' 0-90 deg
const double MAX_DURATION_S = 600.0;   // bounds the number of samples
const double MIN_LENGTH_MM = 1e-6;     // shorter paths cannot be sampled

// One setpoint [mm] and the index of the via point it heads toward.
struct Waypoint { double x, y, z; uint32_t via_index; };

// Spline through the start position and the via points. knots holds the
// distance [mm] along the straight lines between them, starting at 0.
struct Path {
    std::vector<double> knots;
    CubicSpline spline;
    double length() const { return knots.back(); }
};

struct MoveLimits {
    double move_duration_s;        // shortest duration of a move
    double max_joint_speed_deg_s;  // the move takes longer if a joint would exceed this
};

// What the motors do along a path.
struct PathCheck {
    double min_duration_s;  // shortest duration that respects the joint speed limit
    double lowest_deg;      // lowest motor angle, or 0 if none is below 0
    double highest_deg;     // highest motor angle, or 90 if none is above 90
};

struct TrajectoryPlan {
    std::vector<Waypoint> waypoints;  // empty if the move is refused
    std::string error;                // why it is refused
    double length_mm = 0.0;
    double duration_s = 0.0;
    std::optional<PathCheck> check;   // empty for a zero-length path or a failed check
};

// Fills the three motor angles [deg] for a position [mm]. Returns false and sets
// the error if it is unreachable or too far outside 0-90 deg.
inline bool motor_angles(const std::array<double, 3>& p, std::array<double, 3>& angles_deg,
                         std::string& error) {
    const double alphas_deg[3] = {alpha_1_deg, alpha_2_deg, alpha_3_deg};
    for (size_t arm = 0; arm < 3; ++arm) {
        double phi[3];
        inverse_kinematics(p.data(), alphas_deg[arm], phi);
        std::ostringstream message;
        message << std::fixed;
        if (!std::isfinite(phi[0])) {
            message << std::setprecision(1) << "Path is unreachable at ("
                    << p[0] << ", " << p[1] << ", " << p[2] << ") mm; aborting before any motion";
            error = message.str();
            return false;
        }
        if (phi[0] < -RANGE_MARGIN_DEG || phi[0] > 90.0 + RANGE_MARGIN_DEG) {
            message << std::setprecision(2) << "Path needs motor " << arm + 1 << " at " << phi[0]
                    << " deg (allowed 0-90) at (" << std::setprecision(1)
                    << p[0] << ", " << p[1] << ", " << p[2] << ") mm; aborting before any motion";
            error = message.str();
            return false;
        }
        angles_deg[arm] = phi[0];
    }
    return true;
}

// Checks the whole path. Returns nothing and sets the error if it must be refused.
// Joint speed scales with 1/duration, so the peak over tau in [0, 1] is enough.
inline std::optional<PathCheck> check_path(const Path& path, double max_speed_deg_s, std::string& error) {
    const int steps = 2000;
    std::array<double, 3> previous{};
    double max_step_deg = 0.0;
    double lowest = 0.0;
    double highest = 90.0;
    for (int i = 0; i <= steps; ++i) {
        std::array<double, 3> angles{};
        if (!motor_angles(path.spline.evaluate(smoothstep(static_cast<double>(i) / steps) * path.length()),
                          angles, error)) {
            return std::nullopt;
        }
        for (size_t arm = 0; arm < 3; ++arm) {
            if (i > 0) max_step_deg = std::max(max_step_deg, std::fabs(angles[arm] - previous[arm]));
            lowest = std::min(lowest, angles[arm]);
            highest = std::max(highest, angles[arm]);
        }
        previous = angles;
    }
    return PathCheck{max_step_deg * steps / max_speed_deg_s, lowest, highest};
}

// Fits the path from the start position through the via points [mm].
inline Path fit_path(const std::array<double, 3>& start, const std::vector<std::array<double, 3>>& via_points) {
    std::vector<std::array<double, 3>> points{start};
    std::vector<double> knots{0.0};
    for (const auto& via : via_points) {
        const auto previous = points.back();
        points.push_back(via);
        knots.push_back(knots.back() + std::hypot(via[0] - previous[0],
                                                  via[1] - previous[1],
                                                  via[2] - previous[2]));
    }
    CubicSpline spline(knots, points);
    return {std::move(knots), std::move(spline)};
}

// Turns the via points (at least one) into setpoints: a spline through them, sampled
// with one time law so the robot only stops at the end.
inline TrajectoryPlan plan_trajectory(const std::array<double, 3>& start,
                                      const std::vector<std::array<double, 3>>& via_points,
                                      const MoveLimits& limits) {
    TrajectoryPlan plan;
    const Path path = fit_path(start, via_points);
    plan.length_mm = path.length();

    if (plan.length_mm < MIN_LENGTH_MM) {
        // Already there: one point, because a zero-length path cannot be sampled.
        const auto& target = via_points.back();
        std::array<double, 3> angles{};
        if (motor_angles(target, angles, plan.error)) {
            plan.waypoints.push_back({target[0], target[1], target[2],
                                      static_cast<uint32_t>(via_points.size() - 1)});
        }
        return plan;
    }

    plan.check = check_path(path, limits.max_joint_speed_deg_s, plan.error);
    if (!plan.check) return plan;
    plan.duration_s = std::max(limits.move_duration_s, plan.check->min_duration_s);
    if (plan.duration_s > MAX_DURATION_S) {
        std::ostringstream message;
        message << std::fixed << std::setprecision(1) << "Move would take " << plan.duration_s
                << " s (limit " << std::setprecision(0) << MAX_DURATION_S << " s); aborting before any motion";
        plan.error = message.str();
        return plan;
    }

    const int samples = std::max(static_cast<int>(std::ceil(plan.duration_s * SEND_RATE_HZ)), 2);
    plan.waypoints.reserve(samples);
    size_t segment = 0;  // ends at via point number `segment`, as knot 0 is the start
    for (int i = 1; i <= samples; ++i) {
        const double distance = smoothstep(static_cast<double>(i) / samples) * path.length();
        while (segment + 1 < via_points.size() && distance > path.knots[segment + 1]) ++segment;
        const auto p = path.spline.evaluate(distance);
        plan.waypoints.push_back({p[0], p[1], p[2], static_cast<uint32_t>(segment)});
    }
    return plan;
}

#endif // TRAJECTORY_PLANNER_H
