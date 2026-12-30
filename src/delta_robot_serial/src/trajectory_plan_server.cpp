// Trajectory planning action server: fits a spline through the goal's via points,
// checks the whole path, then streams it to the robot through /ikin_server.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <delta_robot_serial/action/pos_traj.hpp>
#include <delta_robot_serial/srv/ikin.hpp>
#include <inverse_kinematics.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <spline_trajectory.h>

using std::placeholders::_1;
using std::placeholders::_2;

class TrajectoryPlanServer : public rclcpp::Node {
public:
    using Ikin = delta_robot_serial::srv::Ikin;
    using PosTraj = delta_robot_serial::action::PosTraj;
    using GoalHandlePosTraj = rclcpp_action::ServerGoalHandle<PosTraj>;

    explicit TrajectoryPlanServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Node("trajectory_plan_server", options) {
        // Registered before declaring, so it also checks values given at startup.
        param_callback_ = this->add_on_set_parameters_callback(
            std::bind(&TrajectoryPlanServer::check_parameters, this, _1));
        declare_positive_parameter("move_duration_s", 3.0,
            "Shortest streaming time of a move [s]. Stretched if the joint speed limit needs longer.");
        declare_positive_parameter("max_joint_speed_deg_s", 45.0,
            "Highest planned motor speed [deg/s]. pseudo_arduino can follow 50.");

        action_server_ = rclcpp_action::create_server<PosTraj>(
            this,
            "trajectory_plan",
            std::bind(&TrajectoryPlanServer::handle_goal, this, _1, _2),
            std::bind(&TrajectoryPlanServer::handle_cancel, this, _1),
            std::bind(&TrajectoryPlanServer::handle_accepted, this, _1));
        RCLCPP_INFO(this->get_logger(), "trajectory plan server started!");

        ikin_client_ = this->create_client<Ikin>("ikin_server");

        // automatically_add_to_executor_with_node = false: only joint_executor_,
        // which wait_for_position() spins, may serve this group. Otherwise the
        // node's own executor also takes the messages, and waiting for a position
        // times out for no reason.
        joint_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        rclcpp::SubscriptionOptions joint_options;
        joint_options.callback_group = joint_group_;
        joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>("joint_states", 1,
            std::bind(&TrajectoryPlanServer::handle_joint_state, this, _1), joint_options);
        joint_executor_.add_callback_group(joint_group_, this->get_node_base_interface());
    }

private:
    enum class Outcome { Succeeded, Aborted, Canceled };

    // One setpoint [mm] and the index of the via point it heads toward.
    struct Waypoint { double x, y, z; uint32_t via_index; };

    // Spline through the start position and the via points. knots holds the
    // distance [mm] along the straight lines between them, starting at 0.
    struct Path {
        std::vector<double> knots;
        CubicSpline spline;
        double length() const { return knots.back(); }
    };

    static constexpr double SEND_RATE_HZ = 30.0;      // sets the step size, not the speed
    static constexpr double RANGE_MARGIN_DEG = 0.5;   // tolerated outside the servos' 0-90 deg
    static constexpr double MAX_DURATION_S = 600.0;   // bounds the number of samples
    static constexpr double GOAL_TOLERANCE_MM = 5.0;  // final distance to the last via point
    static constexpr int MAX_GOAL_CHECKS = 30;        // lets the robot catch up after the last setpoint

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_;
    rclcpp_action::Server<PosTraj>::SharedPtr action_server_;
    rclcpp::Client<Ikin>::SharedPtr ikin_client_;

    rclcpp::CallbackGroup::SharedPtr joint_group_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::executors::SingleThreadedExecutor joint_executor_;

    // Last measured position [mm], only valid after wait_for_position().
    std::array<double, 3> position_{};
    bool position_received_ = false;

    // True from acceptance until the goal's thread is done with the shared state.
    std::atomic<bool> goal_active_{false};

    void declare_positive_parameter(const std::string& name, double value, const std::string& description) {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.description = description;
        descriptor.additional_constraints = "Finite and greater than zero";
        this->declare_parameter(name, value, descriptor);
    }

    rcl_interfaces::msg::SetParametersResult check_parameters(const std::vector<rclcpp::Parameter>& parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto& parameter : parameters) {
            const auto& name = parameter.get_name();
            if (name != "move_duration_s" && name != "max_joint_speed_deg_s") continue;
            const double value = parameter.as_double();
            if (!std::isfinite(value) || value <= 0.0) {
                result.successful = false;
                result.reason = name + " must be finite and greater than zero";
            }
        }
        return result;
    }

    rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID&,
                                            const std::shared_ptr<const PosTraj::Goal>& goal) {
        if (goal->x.empty() ||
            goal->x.size() != goal->y.size() ||
            goal->x.size() != goal->z.size()) {
            RCLCPP_ERROR(this->get_logger(),
                "Rejecting goal: x/y/z must be non-empty and equal length (got %zu/%zu/%zu)",
                goal->x.size(), goal->y.size(), goal->z.size());
            return rclcpp_action::GoalResponse::REJECT;
        }
        // One goal at a time: to redirect the robot, a client must cancel and
        // wait for the cancelled goal's result before sending a new goal.
        if (goal_active_) {
            RCLCPP_WARN(this->get_logger(), "Rejecting goal: another goal is still running");
            return rclcpp_action::GoalResponse::REJECT;
        }
        RCLCPP_INFO(this->get_logger(),
            "Received goal request with %zu via point(s), ending at (%.1f, %.1f, %.1f)",
            goal->x.size(), goal->x.back(), goal->y.back(), goal->z.back());
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandlePosTraj>&) {
        RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(const std::shared_ptr<GoalHandlePosTraj>& goal_handle) {
        // Set here, not in handle_goal: if sending the acceptance times out, this
        // is never called and the flag would stay set forever.
        goal_active_ = true;
        // This callback must return quickly, so the goal runs in its own thread.
        std::thread{std::bind(&TrajectoryPlanServer::execute, this, _1), goal_handle}.detach();
    }

    void execute(const std::shared_ptr<GoalHandlePosTraj>& goal_handle) {
        auto result = std::make_shared<PosTraj::Result>();
        const auto trajectory = generate_trajectory(goal_handle);
        if (trajectory.empty()) {
            finish(goal_handle, goal_handle->is_canceling() ? Outcome::Canceled : Outcome::Aborted, result);
            return;
        }

        rclcpp::Rate rate(SEND_RATE_HZ);  // created after planning, so the first interval is full
        Outcome outcome = stream(goal_handle, trajectory, rate);
        if (outcome == Outcome::Succeeded) {
            outcome = wait_until_reached(goal_handle, rate, *result);
        }
        finish(goal_handle, outcome, result);
    }

    // Ends the goal. Must be the thread's last use of the node's shared state.
    void finish(const std::shared_ptr<GoalHandlePosTraj>& goal_handle, Outcome outcome,
                const PosTraj::Result::SharedPtr& result) {
        // Cleared first so a client that reacts to the result at once is not rejected.
        goal_active_ = false;
        switch (outcome) {
            case Outcome::Succeeded: goal_handle->succeed(result); break;
            case Outcome::Aborted: goal_handle->abort(result); break;
            case Outcome::Canceled: goal_handle->canceled(result); break;
        }
    }

    // Sends the setpoints one by one, at SEND_RATE_HZ.
    Outcome stream(const std::shared_ptr<GoalHandlePosTraj>& goal_handle,
                   const std::vector<Waypoint>& trajectory, rclcpp::Rate& rate) {
        auto request = std::make_shared<Ikin::Request>();
        auto feedback = std::make_shared<PosTraj::Feedback>();
        for (const auto& waypoint : trajectory) {
            if (goal_handle->is_canceling()) return Outcome::Canceled;

            request->x = waypoint.x;
            request->y = waypoint.y;
            request->z = waypoint.z;
            auto future = ikin_client_->async_send_request(request);
            if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
                RCLCPP_ERROR(this->get_logger(), "IK request timed out");
                return Outcome::Aborted;
            }

            const auto angles = future.get();
            if (!angles || std::isnan(angles->phi_11) || std::isnan(angles->phi_21) ||
                std::isnan(angles->phi_31)) {
                RCLCPP_ERROR(this->get_logger(), "Invalid IK response");
                return Outcome::Aborted;
            }

            // Feedback is the commanded setpoint, not a measurement.
            feedback->x = waypoint.x;
            feedback->y = waypoint.y;
            feedback->z = waypoint.z;
            feedback->via_index = waypoint.via_index;
            goal_handle->publish_feedback(feedback);
            rate.sleep();
        }
        return Outcome::Succeeded;
    }

    // Compares the measured position with the last via point until it is within
    // tolerance. Fills the result with the position, unless none arrives.
    Outcome wait_until_reached(const std::shared_ptr<GoalHandlePosTraj>& goal_handle,
                               rclcpp::Rate& rate, PosTraj::Result& result) {
        const auto goal = goal_handle->get_goal();
        double error = 0.0;
        bool reached = false;
        for (int check = 0; check < MAX_GOAL_CHECKS && !reached; ++check) {
            if (check > 0) rate.sleep();
            if (!wait_for_position(goal_handle, check == 0)) {
                if (goal_handle->is_canceling()) return Outcome::Canceled;
                RCLCPP_ERROR(this->get_logger(), "Timeout waiting for position");
                return Outcome::Aborted;
            }
            error = std::hypot(goal->x.back() - position_[0],
                               goal->y.back() - position_[1],
                               goal->z.back() - position_[2]);
            RCLCPP_INFO(this->get_logger(), "Convergence error: %.2f mm", error);
            reached = error <= GOAL_TOLERANCE_MM;
        }

        result.x = position_[0];
        result.y = position_[1];
        result.z = position_[2];
        if (!reached) {
            RCLCPP_WARN(this->get_logger(),
                "Failed to converge. Final error: %.2f mm. Position: (%.1f, %.1f, %.1f)",
                error, position_[0], position_[1], position_[2]);
            return Outcome::Aborted;
        }
        RCLCPP_INFO(this->get_logger(), "Goal reached within tolerance");
        return Outcome::Succeeded;
    }

    // Waits up to 3 s for a new /joint_states message. False if none arrives or
    // the goal is cancelled. discard_queued drops the message already waiting,
    // which may be old: the subscription keeps it for as long as nothing spins.
    bool wait_for_position(const std::shared_ptr<GoalHandlePosTraj>& goal_handle, bool discard_queued) {
        if (discard_queued) {
            joint_executor_.spin_some();
        }
        position_received_ = false;
        const auto timeout = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (!position_received_) {
            if (goal_handle->is_canceling() || std::chrono::steady_clock::now() > timeout) {
                return false;
            }
            joint_executor_.spin_once(std::chrono::milliseconds(10));
        }
        return true;
    }

    // Fills the three motor angles [deg] for a position [mm]. Logs the reason
    // and returns false if it is unreachable or too far outside 0-90 deg.
    bool motor_angles(const std::array<double, 3>& p, std::array<double, 3>& angles_deg) {
        const double alphas_deg[3] = {alpha_1_deg, alpha_2_deg, alpha_3_deg};
        for (size_t arm = 0; arm < 3; ++arm) {
            double phi[3];
            inverse_kinematics(p.data(), alphas_deg[arm], phi);
            if (!std::isfinite(phi[0])) {
                RCLCPP_ERROR(this->get_logger(),
                    "Path is unreachable at (%.1f, %.1f, %.1f) mm; aborting before any motion",
                    p[0], p[1], p[2]);
                return false;
            }
            if (phi[0] < -RANGE_MARGIN_DEG || phi[0] > 90.0 + RANGE_MARGIN_DEG) {
                RCLCPP_ERROR(this->get_logger(),
                    "Path needs motor %zu at %.2f deg (allowed 0-90) at (%.1f, %.1f, %.1f) mm; "
                    "aborting before any motion", arm + 1, phi[0], p[0], p[1], p[2]);
                return false;
            }
            angles_deg[arm] = phi[0];
        }
        return true;
    }

    // Checks the whole path and returns the shortest duration [s] that respects
    // the joint speed limit, or nothing if the path must be refused. Joint speed
    // scales with 1/duration, so the peak over tau in [0, 1] is enough.
    std::optional<double> min_duration(const CubicSpline& spline, double length, double max_speed_deg_s) {
        const int steps = 2000;
        std::array<double, 3> previous{};
        double max_step_deg = 0.0;
        double lowest = 0.0;
        double highest = 90.0;
        for (int i = 0; i <= steps; ++i) {
            std::array<double, 3> angles{};
            if (!motor_angles(spline.evaluate(smoothstep(static_cast<double>(i) / steps) * length), angles)) {
                return std::nullopt;
            }
            for (size_t arm = 0; arm < 3; ++arm) {
                if (i > 0) max_step_deg = std::max(max_step_deg, std::fabs(angles[arm] - previous[arm]));
                lowest = std::min(lowest, angles[arm]);
                highest = std::max(highest, angles[arm]);
            }
            previous = angles;
        }
        if (lowest < 0.0 || highest > 90.0) {
            RCLCPP_WARN(this->get_logger(),
                "Path slightly exceeds the 0-90 deg motor range (%.2f to %.2f deg); "
                "the Arduino ignores those setpoints", lowest, highest);
        }
        return max_step_deg * steps / max_speed_deg_s;
    }

    // Fits the path from the measured position through the goal's via points.
    Path fit_path(const PosTraj::Goal& goal) const {
        std::vector<double> xs{position_[0]}, ys{position_[1]}, zs{position_[2]};
        xs.insert(xs.end(), goal.x.begin(), goal.x.end());
        ys.insert(ys.end(), goal.y.begin(), goal.y.end());
        zs.insert(zs.end(), goal.z.begin(), goal.z.end());

        std::vector<double> knots{0.0};
        for (size_t k = 1; k < xs.size(); ++k) {
            knots.push_back(knots.back() +
                std::hypot(xs[k] - xs[k - 1], ys[k] - ys[k - 1], zs[k] - zs[k - 1]));
        }
        CubicSpline spline(knots, xs, ys, zs);
        return {std::move(knots), std::move(spline)};
    }

    // Turns the goal into setpoints: a spline through its via points, sampled with
    // one time law so the robot only stops at the end. Returns nothing if the goal
    // is cancelled, there is no position feedback, or the path is refused. Nothing
    // has been sent to the robot yet.
    std::vector<Waypoint> generate_trajectory(const std::shared_ptr<GoalHandlePosTraj>& goal_handle) {
        if (!wait_for_position(goal_handle, true)) {
            if (!goal_handle->is_canceling()) {
                RCLCPP_ERROR(this->get_logger(),
                    "No new /joint_states within 3 s; aborting before any motion");
            }
            return {};
        }

        const auto goal = goal_handle->get_goal();
        const size_t via_count = goal->x.size();
        const Path path = fit_path(*goal);

        if (path.length() < 1e-6) {
            // Already there: one point, because a zero-length path cannot be sampled.
            const std::array<double, 3> target{goal->x.back(), goal->y.back(), goal->z.back()};
            std::array<double, 3> angles{};
            if (!motor_angles(target, angles)) return {};
            RCLCPP_INFO(this->get_logger(), "Zero-length trajectory; single point");
            return {{target[0], target[1], target[2], static_cast<uint32_t>(via_count - 1)}};
        }

        const double move_duration_s = this->get_parameter("move_duration_s").as_double();
        const double max_speed_deg_s = this->get_parameter("max_joint_speed_deg_s").as_double();
        const auto t_min = min_duration(path.spline, path.length(), max_speed_deg_s);
        if (!t_min) return {};
        const double duration = std::max(move_duration_s, *t_min);
        if (duration > MAX_DURATION_S) {
            RCLCPP_ERROR(this->get_logger(),
                "Move would take %.1f s (limit %.0f s); aborting before any motion",
                duration, MAX_DURATION_S);
            return {};
        }
        if (duration > move_duration_s) {
            RCLCPP_WARN(this->get_logger(),
                "Move stretched from %.2f to %.2f s to keep joints at or below %.1f deg/s",
                move_duration_s, duration, max_speed_deg_s);
        }

        const int samples = std::max(static_cast<int>(std::ceil(duration * SEND_RATE_HZ)), 2);
        RCLCPP_INFO(this->get_logger(),
            "Trajectory: %zu via point(s), length %.1f mm, duration %.2f s, N: %d samples",
            via_count, path.length(), duration, samples);

        std::vector<Waypoint> trajectory;
        trajectory.reserve(samples);
        size_t segment = 0;  // ends at via point number `segment`, as knot 0 is the start
        for (int i = 1; i <= samples; ++i) {
            const double distance = smoothstep(static_cast<double>(i) / samples) * path.length();
            while (segment + 1 < via_count && distance > path.knots[segment + 1]) ++segment;
            const auto p = path.spline.evaluate(distance);
            trajectory.push_back({p[0], p[1], p[2], static_cast<uint32_t>(segment)});
        }
        return trajectory;
    }

    void handle_joint_state(const sensor_msgs::msg::JointState& msg) {
        if (msg.position.size() < 3) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Ignoring joint_states with %zu positions (need >= 3)", msg.position.size());
            return;
        }
        for (size_t axis = 0; axis < 3; ++axis) {
            position_[axis] = 1000.0 * msg.position[axis];  // m to mm
        }
        position_received_ = true;
    }
};

RCLCPP_COMPONENTS_REGISTER_NODE(TrajectoryPlanServer)
