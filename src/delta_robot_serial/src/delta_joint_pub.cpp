#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <direct_kinematics.h>
#include <serial_connection.h>
#include <vector>
#include <string>
#include <chrono>
// Import the rclcpp, joint_state and the direct_kinematics header

using namespace std;
serial::Serial sp;
std::vector<string> deltaLinkNames = {"platform_base_x",
    "platform_base_y",
    "platform_base_z",
    "proximal_base1",
    "distal_proximal_1_y",
    "distal_proximal_1_x",
    "proximal_base2",
    "distal_proximal_3_y",
    "distal_proximal_3_x",
    "proximal_base3",
    "distal_proximal_5_y",
    "distal_proximal_5_x"};
bool readDeltaAngles(double fAngles[3]) {
    size_t n = sp.available();//Get the number of bytes in the buffer
    if(n != 0) {
        uint8_t buffer[18];
        if (n == 18) {//check if the length of the buffer data is correct
            sp.read(buffer, n);//read the data
            // The comma positions also reject the older whole-degree frames.
            if (buffer[0] == 'J' && buffer[1] == ':' && buffer[6] == ',' && buffer[11] == ',') {
                // Slice the four-character angle fields directly from the buffer
                // (no intermediate vector allocation): "J:AA.A,BB.B,CC.C\r\n"
                char* cbuf = reinterpret_cast<char*>(buffer);
                string sAngle1(cbuf + 2, 4);
                string sAngle2(cbuf + 7, 4);
                string sAngle3(cbuf + 12, 4);
                fAngles[0] = stof(sAngle1);
                fAngles[1] = stof(sAngle2);
                fAngles[2] = stof(sAngle3);
                return true;
            }
        } else {
            sp.flushInput(); //If the data in the buffer is incorrect then the buffer is emptied to avoid segment errors
        }
    }
    return false;
}

// Write the DeltaJointPub class
// In the constructor, set the baudrate and serial_port parameters and instantiate the necessary objects for publishing JointStates
// In the publishing loop, read the delta angles, calculate the direct_kinematics and populate the JointState message to publish

class DeltaJointPub : public rclcpp::Node
{
    public:
        DeltaJointPub() : Node("DeltaJointPub")
        {
            this->declare_parameter("baudrate", 115200);
            this->declare_parameter("serial_port", "$(env HOME)/socatpty1");

            publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
            timer_ = this->create_wall_timer(20ms, std::bind(&DeltaJointPub::timer_callback, this));
        }

    private:
        void timer_callback()
        {
            double Joint_angles[3];

            if(readDeltaAngles(Joint_angles))
            {
                auto msg = sensor_msgs::msg::JointState();
                msg.header.stamp = this->get_clock()->now();
                msg.name = deltaLinkNames;
                msg.position = direct_kinematics(Joint_angles);

                publisher_->publish(msg);
            }
        }
        rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
        rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    // Initialize rclcpp, create the node, connect to the Arduino and spin the node until shutdown (don't forget to close the serial port before returning)
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DeltaJointPub>();

    if(!open_serial_port(sp, node->get_parameter("serial_port").as_string(),
        node->get_parameter("baudrate").as_int(), node->get_logger())) return -1;

    rclcpp::spin(node);
    rclcpp::shutdown();
    sp.close();

    return 0;
}
