#ifndef SERIAL_PROTOCOL_H
#define SERIAL_PROTOCOL_H

#include <cstddef>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>

// The messages between the computer and the Arduino, all angles in degrees.
// firmware/Control_Delta.ino has its own copy of this format: change both.
//
//   computer to Arduino: "m1, m2, m3\n", one decimal
//   Arduino to computer: "J:AA.A,BB.B,CC.C\r\n", always 18 bytes
const size_t ECHO_FRAME_SIZE = 18;

inline std::string format_command(const double angles_deg[3]) {
    // The trailing '\n' is the only delimiter the readers have: dropping it breaks
    // both pseudo_arduino and Control_Delta.ino.
    std::ostringstream command;
    command << std::fixed << std::setprecision(1)
            << angles_deg[0] << ", " << angles_deg[1] << ", " << angles_deg[2] << "\n";
    return command.str();
}

// Removes all complete lines from the buffer and returns the newest one, without
// its '\n', or an empty string. Commands are setpoints, so earlier ones are out of
// date. An incomplete last line stays in the buffer.
inline std::string take_newest_line(std::string& buffer) {
    std::string line;
    size_t end;
    while ((end = buffer.find('\n')) != std::string::npos) {
        line = buffer.substr(0, end);
        buffer.erase(0, end + 1);
    }
    return line;
}

// Parses "m1, m2, m3". Throws, like std::stod, on a garbled number.
inline void parse_command(const std::string& line, double angles_deg[3]) {
    std::istringstream fields(line);
    std::string field;
    for (int i = 0; i < 3 && std::getline(fields, field, ','); i++) {
        angles_deg[i] = std::stod(field);
    }
}

// Nothing outside 0-90 deg, because those angles do not fit the frame.
inline std::optional<std::string> format_echo(const double angles_deg[3]) {
    for (int i = 0; i < 3; i++) {
        if (angles_deg[i] < 0.0 || angles_deg[i] > 90.0) return std::nullopt;
    }
    std::ostringstream frame;
    frame << std::fixed << std::setprecision(1) << "J:"
          << std::setw(4) << angles_deg[0] << ","
          << std::setw(4) << angles_deg[1] << ","
          << std::setw(4) << angles_deg[2] << "\r\n";
    return frame.str();
}

// Returns false if the frame does not have the expected layout.
// Throws, like std::stof, on a garbled number.
inline bool parse_echo(const std::string& frame, double angles_deg[3]) {
    // The comma positions also reject the older whole-degree frames.
    if (frame.size() != ECHO_FRAME_SIZE || frame.compare(0, 2, "J:") != 0 ||
        frame[6] != ',' || frame[11] != ',') {
        return false;
    }
    angles_deg[0] = std::stof(frame.substr(2, 4));
    angles_deg[1] = std::stof(frame.substr(7, 4));
    angles_deg[2] = std::stof(frame.substr(12, 4));
    return true;
}

#endif // SERIAL_PROTOCOL_H
