#include <string>
#include <gtest/gtest.h>
#include <serial_connection.h>

// A device as serial::list_ports() describes it. The port is named after the ID.
static serial::PortInfo usb_device(const std::string& id) {
    serial::PortInfo device;
    device.port = "/dev/" + id;
    device.hardware_id = "USB VID:PID=" + id + " SNR=1234";
    return device;
}

TEST(FindArduinos, RecognisesOriginalBoardsAndClones) {
    for (const std::string id : {"2341:0043", "2341:0001", "2a03:0043", "1a86:7523", "0403:6001", "10c4:ea60"}) {
        const auto found = find_arduinos({usb_device(id)});
        ASSERT_EQ(found.size(), 1u) << id;
        EXPECT_EQ(found[0].port, "/dev/" + id);
    }
}

TEST(FindArduinos, IgnoresOtherDevices) {
    serial::PortInfo built_in;
    built_in.port = "/dev/ttyS4";
    built_in.hardware_id = "n/a";
    // The last one has an Arduino ID in its serial number only.
    EXPECT_TRUE(find_arduinos({built_in, usb_device("1d6b:0002"), usb_device("067b:2303 SNR=2341:")}).empty());
    EXPECT_TRUE(find_arduinos({}).empty());
}

TEST(FindArduinos, ReturnsAllOfThem) {
    const auto found = find_arduinos({usb_device("2341:0043"), usb_device("1d6b:0002"), usb_device("1a86:7523")});
    ASSERT_EQ(found.size(), 2u);
    EXPECT_EQ(found[0].port, "/dev/2341:0043");
    EXPECT_EQ(found[1].port, "/dev/1a86:7523");
}
