// Trajectory planning action server: fits a spline through the goal's via points,
// checks the whole path, then streams it to the robot through /ikin_server.

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <delta_robot_serial/action/pos_traj.hpp>
#include <delta_robot_serial/srv/ikin.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_planner.h>

class TrajectoryPlanServer : public rclcpp::Node {
public:
    using Ikin = delta_robot_serial::srv::Ikin;
    using PosTraj = delta_robot_serial::action::PosTraj;
    using GoalHandlePosTraj = rclcpp_action::ServerGoalHandle<PosTraj>;

    explicit TrajectoryPlanServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Node("trajectory_plan_server", options) {
        // Registered before declaring, so it also checks values given at startup.
        param_callback_ = this->add_on_set_parameters_callback(
            [](const std::vector<rclcpp::Parameter>& parameters) { return check_parameters(parameters); });
        declare_positive_parameter("move_duration_s", 3.0,
            "Shortest streaming time of a move [s]. Stretched if the joint speed limit needs longer.");
        declare_positive_parameter("max_joint_speed_deg_s", 45.0,
            "Highest planned motor speed [deg/s]. pseudo_arduino can follow 50.");

        action_server_ = rclcpp_action::create_server<PosTraj>(
            this,
            "trajectory_plan",
            [this](const rclcpp_action::GoalUUID&, const std::shared_ptr<const PosTraj::Goal>& goal) {
                return handle_goal(*goal);
            },
            [this](const std::shared_ptr<GoalHandlePosTraj>&) { return handle_cancel(); },
            [this](const std::shared_ptr<GoalHandlePosTraj>& goal_handle) { handle_accepted(goal_handle); });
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
            [this](const sensor_msgs::msg::JointState& msg) { handle_joint_state(msg); }, joint_options);
        joint_executor_.add_callback_group(joint_group_, this->get_node_base_interface());
    }

private:
    enum class Outcome : uint8_t { Succeeded, Aborted, Canceled };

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

    static rcl_interfaces::msg::SetParametersResult check_parameters(const std::vector<rclcpp::Parameter>& parameters) {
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

    rclcpp_action::GoalResponse handle_goal(const PosTraj::Goal& goal) {
        if (goal.x.empty() ||
            goal.x.size() != goal.y.size() ||
            goal.x.size() != goal.z.size()) {
            RCLCPP_ERROR(this->get_logger(),
                "Rejecting goal: x/y/z must be non-empty and equal length (got %zu/%zu/%zu)",
                goal.x.size(), goal.y.size(), goal.z.size());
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
            goal.x.size(), goal.x.back(), goal.y.back(), goal.z.back());
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handle_cancel() {
        RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(const std::shared_ptr<GoalHandlePosTraj>& goal_handle) {
        // Set here, not in handle_goal: if sending the acceptance times out, this
        // is never called and the flag would stay set forever.
        goal_active_ = true;
        // This callback must return quickly, so the goal runs in its own thread.
        std::thread([this, goal_handle] { execute(goal_handle); }).detach();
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

    // Plans the goal from the measured position. Returns nothing if the goal is
    // cancelled, there is no position feedback, or the move is refused. Nothing has
    // been sent to the robot yet.
    std::vector<Waypoint> generate_trajectory(const std::shared_ptr<GoalHandlePosTraj>& goal_handle) {
        if (!wait_for_position(goal_handle, true)) {
            if (!goal_handle->is_canceling()) {
                RCLCPP_ERROR(this->get_logger(),
                    "No new /joint_states within 3 s; aborting before any motion");
            }
            return {};
        }

        const auto goal = goal_handle->get_goal();
        std::vector<std::array<double, 3>> via_points;
        for (size_t i = 0; i < goal->x.size(); ++i) {
            via_points.push_back({goal->x[i], goal->y[i], goal->z[i]});
        }
        const MoveLimits limits{this->get_parameter("move_duration_s").as_double(),
                                this->get_parameter("max_joint_speed_deg_s").as_double()};
        const TrajectoryPlan plan = plan_trajectory(position_, via_points, limits);

        if (plan.check && (plan.check->lowest_deg < 0.0 || plan.check->highest_deg > 90.0)) {
            RCLCPP_WARN(this->get_logger(),
                "Path slightly exceeds the 0-90 deg motor range (%.2f to %.2f deg); "
                "the Arduino ignores those setpoints", plan.check->lowest_deg, plan.check->highest_deg);
        }
        if (plan.waypoints.empty()) {
            RCLCPP_ERROR(this->get_logger(), "%s", plan.error.c_str());
            return {};
        }
        if (!plan.check) {
            RCLCPP_INFO(this->get_logger(), "Zero-length trajectory; single point");
            return plan.waypoints;
        }
        if (plan.duration_s > limits.move_duration_s) {
            RCLCPP_WARN(this->get_logger(),
                "Move stretched from %.2f to %.2f s to keep joints at or below %.1f deg/s",
                limits.move_duration_s, plan.duration_s, limits.max_joint_speed_deg_s);
        }
        RCLCPP_INFO(this->get_logger(),
            "Trajectory: %zu via point(s), length %.1f mm, duration %.2f s, N: %zu samples",
            via_points.size(), plan.length_mm, plan.duration_s, plan.waypoints.size());
        return plan.waypoints;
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
