#ifndef SERIAL_CONNECTION_H
#define SERIAL_CONNECTION_H

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <limits>
#include <string>
#include <thread>
#include <vector>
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

// Returns the ports that are probably an Arduino, judged by USB vendor and product ID.
// Other devices can use the same USB chips as the clones.
inline std::vector<serial::PortInfo> find_arduinos(const std::vector<serial::PortInfo>& ports) {
    const std::vector<std::string> known_ids = {
        "2341:", "2a03:",  // original Arduino boards
        "1a86:7523",       // CH340, on most clones
        "0403:6001",       // FTDI FT232R
        "10c4:ea60"};      // CP210x
    std::vector<serial::PortInfo> arduinos;
    for (const auto& port : ports) {
        for (const auto& id : known_ids) {
            if (port.hardware_id.find("VID:PID=" + id) != std::string::npos) arduinos.push_back(port);
        }
    }
    return arduinos;
}

// Opens the port, retrying for about 5 s: pseudo_arduino creates the socat PTY
// links asynchronously, so on a cold start they may not exist yet. The name "auto"
// looks for the Arduino without opening anything else: opening a port restarts an UNO.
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
    std::vector<serial::PortInfo> arduinos;
    for (int attempt = 0; attempt < max_attempts && rclcpp::ok(); attempt++) {
        if (port_name == "auto") {
            arduinos = find_arduinos(serial::list_ports());
            if (arduinos.empty()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }
            if (arduinos.size() > 1) {
                RCLCPP_ERROR(logger, "Found more than one possible Arduino. Choose one with serial_port:=");
                for (const auto& arduino : arduinos) {
                    RCLCPP_ERROR_STREAM(logger, "  " << arduino.port << " (" << arduino.description << ")");
                }
                return false;
            }
            port.setPort(arduinos[0].port);
        }
        try {
            port.open();
            if (!arduinos.empty()) {
                RCLCPP_INFO_STREAM(logger, "Found the Arduino at " << arduinos[0].port
                    << " (" << arduinos[0].description << ")");
            }
            RCLCPP_INFO(logger, "serial port is opened.");
            return true;
        } catch (const serial::IOException&) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    if (port_name == "auto" && arduinos.empty()) {
        RCLCPP_ERROR(logger, "No Arduino found. Is it plugged in? If so, pass its port with serial_port:=");
        return false;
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
