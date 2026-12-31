#include <string>
#include <gtest/gtest.h>
#include <serial_protocol.h>

TEST(Command, HasOneDecimalAndANewline) {
    const double angles_deg[3] = {45.0, 30.26, 0.0};
    EXPECT_EQ(format_command(angles_deg), "45.0, 30.3, 0.0\n");
}

TEST(Command, SurvivesTheRoundTrip) {
    for (int i = 0; i <= 900; ++i) {
        const double sent[3] = {i / 10.0, 90.0 - i / 10.0, 45.0};
        std::string buffer = format_command(sent);
        double received[3];
        ASSERT_TRUE(parse_command(take_newest_line(buffer), received));
        for (int motor = 0; motor < 3; ++motor) {
            EXPECT_NEAR(received[motor], sent[motor], 1e-9);
        }
        EXPECT_TRUE(buffer.empty());
    }
}

// The Arduino needs exactly two commas; a bad command must not move any motor.
TEST(Command, IgnoresABadCommandAsAWhole) {
    for (const std::string line : {
            "", "10.0, 20.0", "10.0, 20.0, ", "10.0, 20.0, 30.0, 40.0",
            "10.0, 20.0, x", "abc, 20.0, 30.0", "10.0, 2x.0, 30.0", "10.0, nan, 30.0"}) {
        double angles_deg[3] = {1.0, 2.0, 3.0};
        EXPECT_FALSE(parse_command(line, angles_deg)) << line;
        EXPECT_EQ(angles_deg[0], 1.0) << line;
        EXPECT_EQ(angles_deg[1], 2.0) << line;
        EXPECT_EQ(angles_deg[2], 3.0) << line;
    }
}

TEST(CommandBuffer, JoinsASplitCommand) {
    std::string buffer = "45.0, 3";
    EXPECT_EQ(take_newest_line(buffer), "");
    EXPECT_EQ(buffer, "45.0, 3");
    buffer += "0.0, 20.0\n";
    EXPECT_EQ(take_newest_line(buffer), "45.0, 30.0, 20.0");
    EXPECT_EQ(buffer, "");
}

TEST(CommandBuffer, KeepsTheNewestCommandAndTheIncompleteRest) {
    std::string buffer = "1.0, 1.0, 1.0\n2.0, 2.0, 2.0\n3.0, 3";
    EXPECT_EQ(take_newest_line(buffer), "2.0, 2.0, 2.0");
    EXPECT_EQ(buffer, "3.0, 3");
}

TEST(Echo, IsPaddedTo18Bytes) {
    const double angles_deg[3] = {0.0, 9.9, 90.0};
    EXPECT_EQ(format_echo(angles_deg), "J: 0.0, 9.9,90.0\r\n");
}

TEST(Echo, SurvivesTheRoundTrip) {
    for (int i = 0; i <= 900; ++i) {
        const double sent[3] = {i / 10.0, 90.0 - i / 10.0, 45.0};
        const std::string frame = format_echo(sent).value_or("");
        ASSERT_EQ(frame.size(), ECHO_FRAME_SIZE);
        double received[3];
        ASSERT_TRUE(parse_echo(frame, received));
        for (int motor = 0; motor < 3; ++motor) {
            EXPECT_NEAR(received[motor], sent[motor], 1e-9);
        }
    }
}

TEST(Echo, IsNotSentOutsideTheMotorRange) {
    const double too_low[3] = {45.0, -0.1, 45.0};
    const double too_high[3] = {45.0, 45.0, 90.1};
    EXPECT_FALSE(format_echo(too_low));
    EXPECT_FALSE(format_echo(too_high));
}

TEST(Echo, RejectsAnotherLayout) {
    double angles_deg[3];
    for (const std::string frame : {
            "",
            "J:45,30,20\r\n",            // older firmware, whole degrees
            "J:45.0,30.0",               // cut off
            "K:45.0,30.0,20.0\r\n",      // wrong start
            "J:450,030.0,20.0\r\n",      // first comma in the wrong place
            "J:45.0,300,020.0\r\n"}) {   // second comma in the wrong place
        EXPECT_FALSE(parse_echo(frame, angles_deg)) << frame;
    }
}

TEST(Echo, RejectsGarbledNumbers) {
    double angles_deg[3];
    for (const std::string frame : {
            "J:x5.0,30.0,20.0\r\n", "J:45.0,3x.0,20.0\r\n", "J:45.0,30.0,    \r\n", "J:45.0,30.0, nan\r\n"}) {
        EXPECT_FALSE(parse_echo(frame, angles_deg)) << frame;
    }
}
