#ifndef SERIAL_CONNECTION_H
#define SERIAL_CONNECTION_H

#include <chrono>
#include <cstdlib>
#include <string>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <serial/serial.h>

// Expands a leading "$(env HOME)", so the nodes' default port also works
// without a launch file.
inline std::string expand_home(const std::string& port_name) {
    const std::string variable = "$(env HOME)";
    const char* home = std::getenv("HOME");
    if (home == nullptr || port_name.rfind(variable, 0) != 0) {
        return port_name;
    }
    return home + port_name.substr(variable.size());
}

// Opens the port, retrying for about 5 s: pseudo_arduino creates the socat PTY
// links asynchronously, so on a cold start they may not exist yet.
inline bool open_serial_port(serial::Serial& port, const std::string& port_name,
                             int baudrate, const rclcpp::Logger& logger) {
    auto timeout = serial::Timeout::simpleTimeout(100);  // ms
    port.setTimeout(timeout);
    port.setPort(expand_home(port_name));
    port.setBaudrate(baudrate);

    const int max_attempts = 50;
    RCLCPP_INFO_STREAM(logger, "Trying to open serial port: " << port.getPort());
    for (int attempt = 0; attempt < max_attempts && rclcpp::ok(); attempt++) {
        try {
            port.open();
            RCLCPP_INFO(logger, "serial port is opened.");
            return true;
        } catch (const serial::IOException&) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    RCLCPP_ERROR_STREAM(logger, "Unable to open port " << port.getPort()
        << " after " << max_attempts << " attempts.");
    return false;
}

#endif // SERIAL_CONNECTION_H
