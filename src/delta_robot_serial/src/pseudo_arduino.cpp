//
// Created by jsy on 08.06.24.
//
// Simulates the Arduino: creates a pair of linked virtual serial ports, follows
// the commanded angles at a limited speed and echoes them back.

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <system_error>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <rclcpp/rclcpp.hpp>
#include <serial_connection.h>

class PseudoArduino : public rclcpp::Node {
public:
    PseudoArduino() : Node("pseudo_arduino") {
        baudrate_ = this->declare_parameter("baudrate", 115200);
        timer_ = this->create_wall_timer(std::chrono::milliseconds(20),
            std::bind(&PseudoArduino::timer_callback, this));
    }

    ~PseudoArduino() override {
        if (socat_pid_ > 0) {
            kill(socat_pid_, SIGTERM);
            waitpid(socat_pid_, nullptr, 0);
        }
    }

    // Starts socat and opens the Arduino's end of the pair.
    // The computer's end, socatpty1, is opened by delta_joint_pub and ikin_server.
    bool connect() {
        if (!start_socat()) return false;
        return open_serial_port(port_, "$(env HOME)/socatpty2", baudrate_, this->get_logger());
    }

private:
    static constexpr double STEP_DEG = 1.0;  // per 20 ms cycle, so 50 deg/s

    int64_t baudrate_;
    rclcpp::TimerBase::SharedPtr timer_;
    pid_t socat_pid_ = 0;
    serial::Serial port_;
    // A command can arrive split, so what follows the last '\n' is an incomplete
    // frame. Never clear this at the end of a cycle.
    std::string rx_buffer_;
    double target_deg_[3] = {0.0, 0.0, 0.0};
    double current_deg_[3] = {0.0, 0.0, 0.0};

    // Runs socat, which links the two virtual ports, until this node is destroyed.
    bool start_socat() {
        const std::string pty = "pty,b" + std::to_string(baudrate_) + ",link=";
        std::string arguments[] = {"socat", "-d", "-d",
            pty + expand_home("$(env HOME)/socatpty1"),
            pty + expand_home("$(env HOME)/socatpty2")};
        char* argv[] = {arguments[0].data(), arguments[1].data(), arguments[2].data(),
                        arguments[3].data(), arguments[4].data(), nullptr};

        // In its own process group, so that Ctrl-C does not cut the connection
        // while the other nodes are still stopping.
        posix_spawnattr_t attributes;
        posix_spawnattr_init(&attributes);
        posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP);
        const int error = posix_spawnp(&socat_pid_, "socat", nullptr, &attributes, argv, environ);
        posix_spawnattr_destroy(&attributes);
        if (error != 0) {
            socat_pid_ = 0;
            RCLCPP_ERROR(this->get_logger(), "Could not start socat (%s). Is it installed?",
                std::generic_category().message(error).c_str());
            return false;
        }
        return true;
    }

    void timer_callback() {
        read_command();
        for (int i = 0; i < 3; i++) {
            const double diff = target_deg_[i] - current_deg_[i];
            if (std::fabs(diff) > STEP_DEG) {
                current_deg_[i] += std::copysign(STEP_DEG, diff);
            } else {
                current_deg_[i] = target_deg_[i];
            }
        }
        send_angles();
    }

    void read_command() {
        const size_t available = port_.available();
        if (available != 0) {
            port_.read(rx_buffer_, available);  // appends, and never blocks
        }

        // Keep only the newest complete command: they are setpoints, so earlier
        // ones in the same cycle are out of date.
        std::string line;
        size_t end;
        while ((end = rx_buffer_.find('\n')) != std::string::npos) {
            line = rx_buffer_.substr(0, end);
            rx_buffer_.erase(0, end + 1);
        }

        if (!line.empty()) {
            try {
                parse_angles(line);
            } catch (const std::exception& e) {
                // std::stod throws on a garbled frame, which would end the node.
                RCLCPP_WARN_STREAM(this->get_logger(),
                    "Ignoring malformed serial data '" << line << "': " << e.what());
            }
        }

        // Guard against a writer that never terminates its frames.
        if (rx_buffer_.size() > 256) {
            RCLCPP_WARN_STREAM(this->get_logger(),
                "Discarding " << rx_buffer_.size() << " buffered bytes with no line terminator");
            rx_buffer_.clear();
        }
    }

    // Parses "m1, m2, m3" into target_deg_.
    void parse_angles(const std::string& line) {
        std::istringstream fields(line);
        std::string field;
        for (int i = 0; i < 3 && std::getline(fields, field, ','); i++) {
            target_deg_[i] = std::stod(field);
        }
    }

    // Echoes the fixed 18-byte frame "J:AA.A,BB.B,CC.C\r\n". Outside 0-90 deg the
    // angles do not fit it, so nothing is sent.
    void send_angles() {
        for (const double angle : current_deg_) {
            if (angle < 0.0 || angle > 90.0) return;
        }
        std::ostringstream frame;
        frame << std::fixed << std::setprecision(1) << "J:"
              << std::setw(4) << current_deg_[0] << ","
              << std::setw(4) << current_deg_[1] << ","
              << std::setw(4) << current_deg_[2] << "\r\n";
        port_.write(frame.str());
    }
};

int main(int argc, char** argv) {
    return run_serial_node(argc, argv, "pseudo_arduino", [] {
        auto node = std::make_shared<PseudoArduino>();
        return node->connect() ? node : nullptr;
    });
}
