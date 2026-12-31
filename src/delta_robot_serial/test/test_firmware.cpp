// Runs firmware/Control_Delta.ino against serial_protocol.h, because each has its own
// copy of the message format. The Arduino libraries are replaced by mock_arduino/.

#include <string>
#include <gtest/gtest.h>
#include <Servo.h>
#include <serial_protocol.h>

bool string2double(String str, double* numbers, int size);  // the Arduino IDE adds this line
#include "../../../firmware/Control_Delta.ino"

// Sends text to the firmware, runs one cycle and returns its reply.
static std::string cycle(const std::string& text) {
    Serial.received += text;
    Serial.sent.clear();
    loop();
    return Serial.sent;
}

class Firmware : public testing::Test {
protected:
    void SetUp() override {
        Serial = MockSerial();
        rxBuffer = "";
        inputText = "";
        setup();
    }
};

TEST_F(Firmware, StartsAtZero) {
    EXPECT_EQ(cycle(""), "J: 0.0, 0.0, 0.0\r\n");
}

TEST_F(Firmware, UnderstandsTheCommandsAndSendsReadableReplies) {
    for (int i = 0; i <= 900; ++i) {
        const double sent[3] = {i / 10.0, 90.0 - i / 10.0, 45.0};
        const std::string reply = cycle(format_command(sent));
        double received[3];
        ASSERT_TRUE(parse_echo(reply, received)) << reply;
        for (int motor = 0; motor < 3; ++motor) {
            // One servo step is about 0.1 deg, and the reply has one decimal.
            EXPECT_NEAR(received[motor], sent[motor], 0.101);
        }
    }
}

TEST_F(Firmware, AcceptsAndIgnoresTheSameCommandsAsTheSimulator) {
    const std::string start = cycle("10.0, 20.0, 30.0\n");
    for (const std::string line : {
            "45.0, 30.0, 40.0", "45.0,30.0,40.0", "45, 30, 40", "45.0, 30.0, 40.0\r",
            "", "45.0", "45.0, 30.0", "45.0, 30.0, ", ", 30.0, 40.0", "45.0, 30.0, 40.0, 50.0",
            "x, 30.0, 40.0", "45.0, abc, 40.0", "45.0, 30.0, 40.0x", "4x.0, 30.0, 40.0",
            "nan, 30.0, 40.0", "45.0, inf, 40.0"}) {
        double angles_deg[3];
        const bool valid = parse_command(line, angles_deg);
        EXPECT_EQ(cycle(line + "\n"), valid ? "J:45.0,30.0,40.0\r\n" : start) << line;
        cycle("10.0, 20.0, 30.0\n");
    }
}

TEST_F(Firmware, IgnoresAnglesOutsideTheMotorRange) {
    const std::string start = cycle("10.0, 20.0, 30.0\n");
    EXPECT_EQ(cycle("-0.1, 30.0, 40.0\n"), start);
    EXPECT_EQ(cycle("45.0, 30.0, 90.1\n"), start);
}

// Without the '\n', a cut-off "40.0" would look like 4 degrees.
TEST_F(Firmware, WaitsForTheEndOfACommand) {
    const std::string start = cycle("10.0, 20.0, 30.0\n");
    EXPECT_EQ(cycle("45.0, 30.0, 4"), start);
    EXPECT_EQ(cycle(""), start);
    EXPECT_EQ(cycle("0.0\n"), "J:45.0,30.0,40.0\r\n");
}

TEST_F(Firmware, UsesTheNewestOfSeveralCommands) {
    EXPECT_EQ(cycle("1.0, 1.0, 1.0\n45.0, 30.0, 40.0\n50.0, 5"), "J:45.0,30.0,40.0\r\n");
}

TEST_F(Firmware, RecoversFromALineThatIsTooLong) {
    const std::string start = cycle("10.0, 20.0, 30.0\n");
    EXPECT_EQ(cycle("45.0, 30.0, 40." + std::string(100, '0')), start);
    EXPECT_EQ(cycle("\n"), start);
    EXPECT_EQ(cycle("45.0, 30.0, 40.0\n"), "J:45.0,30.0,40.0\r\n");
}
