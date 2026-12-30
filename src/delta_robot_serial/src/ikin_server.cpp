// Inverse kinematics service. Every reachable request also moves the robot: the
// motor angles are written to the serial port.

#include <cmath>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <delta_robot_serial/srv/ikin.hpp>
#include <inverse_kinematics.h>
#include <rclcpp/rclcpp.hpp>
#include <serial_connection.h>

using Ikin = delta_robot_serial::srv::Ikin;

static serial::Serial port;

void send_angles(double motor_1_deg, double motor_2_deg, double motor_3_deg) {
    // The trailing '\n' is the only delimiter the readers have: dropping it breaks
    // both pseudo_arduino and Control_Delta.ino.
    std::ostringstream command;
    command << std::fixed << std::setprecision(1)
            << motor_1_deg << ", " << motor_2_deg << ", " << motor_3_deg << "\n";
    port.write(command.str());
}

void handle_request(const std::shared_ptr<Ikin::Request>& request,
                    const std::shared_ptr<Ikin::Response>& response) {
    const double position[3] = {request->x, request->y, request->z};
    double phi_1[3];
    double phi_2[3];
    double phi_3[3];
    inverse_kinematics(position, alpha_1_deg, phi_1);
    inverse_kinematics(position, alpha_2_deg, phi_2);
    inverse_kinematics(position, alpha_3_deg, phi_3);

    if (std::isnan(phi_1[0]) || std::isnan(phi_2[0]) || std::isnan(phi_3[0])) {
        RCLCPP_WARN(rclcpp::get_logger("ikin_server"),
            "Inverse kinematics returned NaN. Request ignored.");
        // NaN tells the client it failed; the default 0.0 is a valid angle.
        response->phi_11 = NAN;
        response->phi_21 = NAN;
        response->phi_31 = NAN;
        return;
    }

    send_angles(phi_1[0], phi_2[0], phi_3[0]);
    response->phi_11 = phi_1[0];
    response->phi_21 = phi_2[0];
    response->phi_31 = phi_3[0];
}

int main(int argc, char** argv) {
    // Kept here so it lives as long as the node: a node does not own its services.
    rclcpp::Service<Ikin>::SharedPtr service;
    return run_serial_node(argc, argv, "ikin_server", [&service] {
        auto node = rclcpp::Node::make_shared("ikin_server");
        service = node->create_service<Ikin>("/ikin_server", &handle_request);

        const int64_t baudrate = node->declare_parameter("baudrate", 115200);
        const std::string port_name = node->declare_parameter("serial_port", "$(env HOME)/socatpty1");
        return open_serial_port(port, port_name, baudrate, node->get_logger()) ? node : nullptr;
    });
}
