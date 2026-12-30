#include <atomic>
#include <functional>
#include <memory>
#include <thread>
#include <cstdlib>
#include <chrono>
#include <cmath>
#include <vector>
#include <array>
#include <cstdint>
#include <future>
#include <optional>
#include <string>
#include <inverse_kinematics.h>
#include <spline_trajectory.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp/callback_group.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <delta_robot_serial/action/pos_traj.hpp>
#include <delta_robot_serial/srv/ikin.hpp>
#include <rclcpp_components/register_node_macro.hpp>
// Import the communication message headers and enable DLL nodes

using namespace std::placeholders;
class TrajectoryPlanServer : public rclcpp::Node {
    public:
        using PosTraj = delta_robot_serial::action::PosTraj;
        using GoalHandlePosTraj = rclcpp_action::ServerGoalHandle<PosTraj>;
        explicit TrajectoryPlanServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions()):Node("trajectory_plan_server",options) {
            // Registered before declaring, so it also checks values given at startup.
            param_callback_ = this->add_on_set_parameters_callback(
                std::bind(&TrajectoryPlanServer::check_parameters, this, _1));
            declare_positive_parameter("move_duration_s", 3.0,
                "Shortest streaming time of a move [s]. Stretched if the joint speed limit needs longer.");
            declare_positive_parameter("max_joint_speed_deg_s", 45.0,
                "Highest planned motor speed [deg/s]. pseudo_arduino can follow 50.");

            //initialize action server
            this->action_server_ = rclcpp_action::create_server<PosTraj>(
                this,
                "trajectory_plan",
                std::bind(&TrajectoryPlanServer::handle_goal, this, _1, _2),
                std::bind(&TrajectoryPlanServer::handle_cancel, this, _1),
                std::bind(&TrajectoryPlanServer::handle_accepted, this, _1));

            action_feedback_ = std::make_shared<PosTraj::Feedback>();

            RCLCPP_INFO(this->get_logger(),"trajectory plan server started!");

            // initialize ikin client
            ikin_client_ = this->create_client<delta_robot_serial::srv::Ikin>("ikin_server");
            ikin_request=std::make_shared<delta_robot_serial::srv::Ikin::Request>();

            // initialize joint_state's subscriber
            // NOTE: pass automatically_add_to_executor_with_node = false so this
            // group is serviced ONLY by the internal `executor` we spin manually
            // in executeCB/generate_trajectory. Otherwise the component container's
            // executor also consumes jointCB and our manual spin_once() may never
            // observe state_received_ flip, causing spurious "waiting for position"
            // timeouts.
            cbgroup_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
            so.callback_group=cbgroup_;
            joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>("joint_states", 1,
                                          std::bind(&TrajectoryPlanServer::jointCB,this,_1), so);
            executor.add_callback_group(cbgroup_,this->get_node_base_interface());
        }
    private:
        // A single sampled setpoint plus the supplied via point it heads toward.
        struct Waypoint { double x, y, z; uint32_t via_index; };

        // action server
        rclcpp_action::Server<PosTraj>::SharedPtr action_server_;
        PosTraj::Feedback::SharedPtr action_feedback_;

        // Ikin service client
        rclcpp::Client<delta_robot_serial::srv::Ikin>::SharedPtr ikin_client_;
        delta_robot_serial::srv::Ikin::Request::SharedPtr ikin_request;

        // joint_state's subscriber
        rclcpp::CallbackGroup::SharedPtr cbgroup_;
        rclcpp::SubscriptionOptions so;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
        rclcpp::executors::SingleThreadedExecutor executor;
        // Last measured position [mm], only valid after wait_for_position().
        double state_x = 0.0;
        double state_y = 0.0;
        double state_z = 0.0;

        // Class members
        double f_ = 30.0;  // Hz, setpoint send rate. Sets the step size only; speed is limited by max_joint_speed_deg_s
        static constexpr double RANGE_MARGIN_DEG = 0.5;  // tolerated outside the servos' 0-90 deg
        static constexpr double MAX_DURATION_S = 600.0;  // bounds the number of samples
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_;

        // Add a flag to the class
        bool state_received_ = false;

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

        rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & uuid,
                                                std::shared_ptr<const PosTraj::Goal> goal) {
            (void)uuid;
            // The Goal now carries n via points as parallel x/y/z arrays. Reject
            // empty or mismatched-length goals up front.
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

        rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandlePosTraj> goal_handle) {
            RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
            (void)goal_handle;
            return rclcpp_action::CancelResponse::ACCEPT;
        }

        void handle_accepted(const std::shared_ptr<GoalHandlePosTraj> goal_handle) {
            using namespace std::placeholders;
            // Set here, not in handle_goal: if sending the acceptance times out, this
            // is never called and the flag would stay set forever.
            goal_active_ = true;
            // this needs to return quickly to avoid blocking the executor, so spin up a new thread
            std::thread{std::bind(&TrajectoryPlanServer::executeCB, this, _1), goal_handle}.detach();
        }

        // Ends the goal with succeed, abort or canceled. Must be the thread's last
        // use of the node's shared state.
        void finish(const std::shared_ptr<GoalHandlePosTraj> & goal_handle,
                    void (GoalHandlePosTraj::*end_goal)(PosTraj::Result::SharedPtr),
                    const PosTraj::Result::SharedPtr & result) {
            // Cleared first so a client that reacts to the result at once is not rejected.
            goal_active_ = false;
            ((*goal_handle).*end_goal)(result);
        }

        void executeCB(const std::shared_ptr<GoalHandlePosTraj> goal_handle) {
            const auto goal = goal_handle->get_goal();
            rclcpp::Rate rate(f_);
            auto action_result = std::make_shared<PosTraj::Result>();

            auto trajectory = generate_trajectory(goal_handle, goal->x, goal->y, goal->z);

            // Checked before empty(), which is also true for a cancelled wait.
            if (goal_handle->is_canceling()) {
                finish(goal_handle, &GoalHandlePosTraj::canceled, action_result);
                return;
            }

            if (trajectory.empty()) {
                finish(goal_handle, &GoalHandlePosTraj::abort, action_result);
                return;
            }

            rate.reset();  // planning took time; without this the first interval is skipped
            for (auto &waypoint : trajectory) {
                if (goal_handle->is_canceling()) {
                    finish(goal_handle, &GoalHandlePosTraj::canceled, action_result);
                    return;
                }

                ikin_request->x = waypoint.x;
                ikin_request->y = waypoint.y;
                ikin_request->z = waypoint.z;

                auto future = ikin_client_->async_send_request(ikin_request);

                if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
                    RCLCPP_ERROR(this->get_logger(), "IK request timed out");
                    finish(goal_handle, &GoalHandlePosTraj::abort, action_result);
                    return;
                }

                auto result = future.get();

                if (result &&
                    !std::isnan(result->phi_11) &&
                    !std::isnan(result->phi_21) &&
                    !std::isnan(result->phi_31)) {
                    // Report progress as the commanded Cartesian setpoint (mm),
                    // matching the x,y,z semantics of Goal/Result. via_index is
                    // the supplied via point we are currently heading toward.
                    // The IK result above is still checked purely to detect an
                    // invalid pose.
                    action_feedback_->x = waypoint.x;
                    action_feedback_->y = waypoint.y;
                    action_feedback_->z = waypoint.z;
                    action_feedback_->via_index = waypoint.via_index;
                    goal_handle->publish_feedback(action_feedback_);
                    rate.sleep();
                } else {
                    RCLCPP_ERROR(this->get_logger(), "Invalid IK response");
                    finish(goal_handle, &GoalHandlePosTraj::abort, action_result);
                    return;
                }
            }

            // After the trajectory loop ends, wait for convergence on the LAST
            // supplied via point (the end of the tracked trajectory).
            const double goal_x = goal->x.back();
            const double goal_y = goal->y.back();
            const double goal_z = goal->z.back();
            double tolerance = 5.0;   // mm — loosened to match the pseudo's 1° slew granularity
            int max_attempts = 30;   // give the pseudo several seconds to finish slewing
            int attempts = 0;

            while (attempts < max_attempts) {
                if (!wait_for_position(goal_handle, attempts == 0)) {
                    if (goal_handle->is_canceling()) {
                        finish(goal_handle, &GoalHandlePosTraj::canceled, action_result);
                    } else {
                        RCLCPP_ERROR(this->get_logger(), "Timeout waiting for position");
                        finish(goal_handle, &GoalHandlePosTraj::abort, action_result);
                    }
                    return;
                }

                double err_x = goal_x - state_x;
                double err_y = goal_y - state_y;
                double err_z = goal_z - state_z;
                double error = sqrt(err_x*err_x + err_y*err_y + err_z*err_z);

                RCLCPP_INFO(this->get_logger(), "Convergence error: %.2f mm", error);

                if (error <= tolerance) {
                    action_result->x = state_x;
                    action_result->y = state_y;
                    action_result->z = state_z;
                    finish(goal_handle, &GoalHandlePosTraj::succeed, action_result);
                    RCLCPP_INFO(this->get_logger(), "Goal reached within tolerance");
                    return;
                }

                attempts++;
                rate.sleep();
            }

            // If we get here, we never converged
            RCLCPP_WARN(this->get_logger(),
                "Failed to converge. Final error: %.2f mm. Position: (%.1f, %.1f, %.1f)",
                sqrt(pow(goal_x - state_x, 2) + pow(goal_y - state_y, 2) + pow(goal_z - state_z, 2)),
                state_x, state_y, state_z);
            action_result->x = state_x;
            action_result->y = state_y;
            action_result->z = state_z;
            finish(goal_handle, &GoalHandlePosTraj::abort, action_result);

        }
        // Waits up to 3 s for a new /joint_states message. False if none arrives or
        // the goal is cancelled. discard_queued drops the message already waiting,
        // which may be old: the subscription keeps it for as long as nothing spins.
        bool wait_for_position(const std::shared_ptr<GoalHandlePosTraj>& goal_handle, bool discard_queued) {
            if (discard_queued) {
                executor.spin_some();
            }
            state_received_ = false;
            const auto timeout = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (!state_received_) {
                if (goal_handle->is_canceling() || std::chrono::steady_clock::now() > timeout) {
                    return false;
                }
                executor.spin_once(std::chrono::milliseconds(10));
            }
            return true;
        }

        // Quintic time law: 0 to 1 with zero velocity and acceleration at both ends.
        static double smoothstep(double tau) {
            const double tau3 = tau * tau * tau;
            const double tau4 = tau3 * tau;
            const double tau5 = tau4 * tau;
            return 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5;
        }

        // Fills the three motor angles [deg] for a position [mm]. Logs the reason
        // and returns false if it is unreachable or too far outside 0-90 deg.
        bool motor_angles(const std::array<double, 3>& p, std::array<double, 3>& angles_deg) {
            const double alphas_deg[3] = {alpha_1_deg, alpha_2_deg, alpha_3_deg};
            double position[3] = {p[0], p[1], p[2]};
            for (size_t arm = 0; arm < 3; ++arm) {
                double phi[3];
                inverse_kinematics(position, alphas_deg[arm], phi);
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
                if (!motor_angles(spline.evaluate(smoothstep((double)i / steps) * length), angles)) {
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

        // Build a dense, smooth trajectory that passes through the supplied via
        // points (xs/ys/zs, length n) in order. The robot's current position is
        // prepended as knot 0 so the arm blends in from wherever it is; a natural
        // cubic spline is fitted through all knots and sampled with a single
        // quintic time-scaling (zero velocity at the very start and end).
        // Returns an empty trajectory if the goal is cancelled, there is no position
        // feedback, or the path is refused. Nothing has been sent to the robot yet.
        std::vector<Waypoint> generate_trajectory(const std::shared_ptr<GoalHandlePosTraj>& goal_handle,
                                                   const std::vector<double>& xs,
                                                   const std::vector<double>& ys,
                                                   const std::vector<double>& zs) {
            if (!wait_for_position(goal_handle, true)) {
                if (!goal_handle->is_canceling()) {
                    RCLCPP_ERROR(this->get_logger(),
                        "No new /joint_states within 3 s; aborting before any motion");
                }
                return {};
            }

            const size_t n = xs.size();  // number of supplied via points

            // Knots: current position (index 0) followed by the n via points.
            std::vector<double> kx, ky, kz;
            kx.reserve(n + 1); ky.reserve(n + 1); kz.reserve(n + 1);
            kx.push_back(state_x); ky.push_back(state_y); kz.push_back(state_z);
            for (size_t i = 0; i < n; ++i) {
                kx.push_back(xs[i]); ky.push_back(ys[i]); kz.push_back(zs[i]);
            }
            const size_t P = kx.size();  // total knots = n + 1

            // Parameterise by cumulative chord length; t.back() == total length L.
            std::vector<double> t(P, 0.0);
            for (size_t k = 1; k < P; ++k) {
                double dx = kx[k] - kx[k - 1];
                double dy = ky[k] - ky[k - 1];
                double dz = kz[k] - kz[k - 1];
                t[k] = t[k - 1] + sqrt(dx * dx + dy * dy + dz * dz);
            }
            const double L = t.back();

            std::vector<Waypoint> trajectory;

            if (L < 1e-6) {
                // Already at the (single) target, or all via points coincide with
                // the current position: emit one point to avoid 0/0 sampling.
                std::array<double, 3> angles{};
                if (!motor_angles({kx.back(), ky.back(), kz.back()}, angles)) return {};
                trajectory.push_back({kx.back(), ky.back(), kz.back(),
                                      (uint32_t)(n - 1)});
                RCLCPP_INFO(this->get_logger(), "Zero-length trajectory; single point");
                return trajectory;
            }

            CubicSpline spline(t, kx, ky, kz);

            const double move_duration_s = this->get_parameter("move_duration_s").as_double();
            const double max_speed_deg_s = this->get_parameter("max_joint_speed_deg_s").as_double();
            const auto t_min = min_duration(spline, L, max_speed_deg_s);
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
            const int N = std::max((int)std::ceil(duration * f_), 2);

            RCLCPP_INFO(this->get_logger(),
                "Trajectory: %zu via point(s), length %.1f mm, duration %.2f s, N: %d samples",
                n, L, duration, N);

            for (int i = 1; i <= N; i++) {
                double u = smoothstep((double)i / N) * L;

                auto p = spline.evaluate(u);

                // Which supplied via point are we heading toward? Find segment k
                // with t[k] <= u <= t[k+1]; knot k+1 is supplied via point k.
                size_t seg = 0;
                while (seg + 1 < P - 1 && u > t[seg + 1]) ++seg;
                uint32_t via_index = (uint32_t)std::min(seg, n - 1);

                trajectory.push_back({p[0], p[1], p[2], via_index});
            }
            return trajectory;
        }

        // Update jointCB to set it
        void jointCB(const sensor_msgs::msg::JointState &msg) {
            // Guard against a message with fewer than 3 positions; .at() would
            // otherwise throw and take the node down.
            if (msg.position.size() < 3) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "Ignoring joint_states with %zu positions (need >= 3)",
                    msg.position.size());
                return;
            }
            state_x = 1000 * msg.position[0];
            state_y = 1000 * msg.position[1];
            state_z = 1000 * msg.position[2];
            state_received_ = true;
        }
};

RCLCPP_COMPONENTS_REGISTER_NODE(TrajectoryPlanServer)
