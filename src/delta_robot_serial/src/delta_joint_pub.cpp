// Reads the motor angles echoed by the Arduino and publishes the full joint
// state of the robot.

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <direct_kinematics.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <serial_connection.h>
#include <serial_protocol.h>

// Joint names of delta_robot.urdf, in the output order of direct_kinematics().
const std::vector<std::string> deltaLinkNames = {
    "platform_base_x",
    "platform_base_y",
    "platform_base_z",
    "proximal_base1",
    "distal_proximal_1_y",
    "distal_proximal_1_x",
    "proximal_base2",
    "distal_proximal_3_y",
    "distal_proximal_3_x",
    "proximal_base3",
    "distal_proximal_5_y",
    "distal_proximal_5_x"};

class DeltaJointPub : public rclcpp::Node {
public:
    DeltaJointPub() : Node("delta_joint_pub") {
        baudrate_ = this->declare_parameter("baudrate", 115200);
        port_name_ = this->declare_parameter("serial_port", "$(env HOME)/socatpty1");
        publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
        timer_ = this->create_wall_timer(std::chrono::milliseconds(20),
            std::bind(&DeltaJointPub::timer_callback, this));
    }

    bool connect() {
        return open_serial_port(port_, port_name_, baudrate_, this->get_logger());
    }

private:
    int64_t baudrate_;
    std::string port_name_;
    serial::Serial port_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    void timer_callback() {
        double angles_deg[3];
        if (!read_angles(angles_deg)) return;

        sensor_msgs::msg::JointState msg;
        msg.header.stamp = this->get_clock()->now();
        msg.name = deltaLinkNames;
        msg.position = direct_kinematics(angles_deg);
        publisher_->publish(msg);
    }

    // Returns false unless exactly one valid frame is waiting.
    bool read_angles(double angles_deg[3]) {
        const size_t available = port_.available();
        if (available == 0) return false;
        if (available != ECHO_FRAME_SIZE) {
            port_.flushInput();  // partial or several frames: start again at the next one
            return false;
        }

        std::string frame;
        port_.read(frame, ECHO_FRAME_SIZE);
        return parse_echo(frame, angles_deg);
    }
};

int main(int argc, char** argv) {
    return run_serial_node(argc, argv, "delta_joint_pub", [] {
        auto node = std::make_shared<DeltaJointPub>();
        return node->connect() ? node : nullptr;
    });
}
