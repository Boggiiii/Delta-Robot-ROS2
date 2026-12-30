#ifndef SERIAL_CONNECTION_H
#define SERIAL_CONNECTION_H

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <limits>
#include <string>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <serial/serial.h>

// Expands a leading "$(env HOME)", so the nodes' default port also works
// without a launch file.
inline std::string expand_home(const std::string& port_name) {
    const std::string variable = "$(env HOME)";
    // Only unsafe if another thread changes the environment, which no node does.
    const char* home = std::getenv("HOME");  // NOLINT(concurrency-mt-unsafe)
    if (home == nullptr || port_name.rfind(variable, 0) != 0) {
        return port_name;
    }
    return home + port_name.substr(variable.size());
}

// Opens the port, retrying for about 5 s: pseudo_arduino creates the socat PTY
// links asynchronously, so on a cold start they may not exist yet.
inline bool open_serial_port(serial::Serial& port, const std::string& port_name,
                             int64_t baudrate, const rclcpp::Logger& logger) {
    if (baudrate <= 0 || baudrate > std::numeric_limits<uint32_t>::max()) {
        RCLCPP_ERROR_STREAM(logger, "Invalid baudrate: " << baudrate);
        return false;
    }

    auto timeout = serial::Timeout::simpleTimeout(100);  // ms
    port.setTimeout(timeout);
    port.setPort(expand_home(port_name));
    port.setBaudrate(static_cast<uint32_t>(baudrate));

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

// The main() of a serial node. create_node returns the node with its port open, or
// nullptr. The serial library throws when the device disappears, for example when
// the cable is unplugged: log that and return an error code instead of crashing.
template <typename CreateNode>
int run_serial_node(int argc, char** argv, const char* name, CreateNode create_node) {
    const auto logger = rclcpp::get_logger(name);
    try {
        rclcpp::init(argc, argv);
        const rclcpp::Node::SharedPtr node = create_node();
        if (!node) return -1;
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
    } catch (const serial::SerialException& e) {
        RCLCPP_FATAL(logger, "Lost the serial connection: %s", e.what());
    } catch (const serial::IOException& e) {
        RCLCPP_FATAL(logger, "Lost the serial connection: %s", e.what());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(logger, "Stopped by an error: %s", e.what());
    }
    return 1;
}

#endif // SERIAL_CONNECTION_H
