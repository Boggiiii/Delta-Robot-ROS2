#ifndef MOCK_SERVO_H
#define MOCK_SERVO_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>

// Stand-in for the parts of the Arduino and Servo libraries that
// firmware/Control_Delta.ino uses, so that test_firmware.cpp can run it.

const int MIN_PULSE_WIDTH = 544;
const int MAX_PULSE_WIDTH = 2400;

class String : public std::string {
public:
    using std::string::string;
};

class Servo {
public:
    void attach(int) {}
    void write(int angle_deg) { pulse_us_ = MIN_PULSE_WIDTH + angle_deg * (MAX_PULSE_WIDTH - MIN_PULSE_WIDTH) / 180; }
    void writeMicroseconds(int pulse_us) { pulse_us_ = pulse_us; }
    int readMicroseconds() const { return pulse_us_; }

private:
    int pulse_us_ = 0;
};

struct MockSerial {
    std::string received;  // by the Arduino
    std::string sent;      // by the Arduino

    void begin(long) {}
    int available() const { return static_cast<int>(received.size()); }
    int read() {
        const char c = received.front();
        received.erase(0, 1);
        return c;
    }
    void print(const char* text) { sent += text; }
    void println() { sent += "\r\n"; }
};
inline MockSerial Serial;

inline void delay(int) {}

inline char* dtostrf(double value, int width, int precision, char* text) {
    snprintf(text, width + 1, "%*.*f", width, precision, value);
    return text;
}

#endif // MOCK_SERVO_H
