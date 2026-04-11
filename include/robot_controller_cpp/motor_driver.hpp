#ifndef MOTOR_DRIVER_HPP_
#define MOTOR_DRIVER_HPP_

#include <boost/asio.hpp>
#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

class MotorDriver : public rclcpp::Node {
public:
    MotorDriver();
    ~MotorDriver();

private:
    void cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg);
    void control_loop();
    void odom_loop();

    std::string to_hex(const std::vector<uint8_t>& data);
    void write_register_32(std::shared_ptr<boost::asio::serial_port> port, uint8_t addr, uint8_t cmd, int32_t value, std::string label);
    int32_t read_register_32(std::shared_ptr<boost::asio::serial_port> port, uint8_t addr, uint8_t cmd, std::string label);
    void send_drive_command(std::shared_ptr<boost::asio::serial_port> port, uint8_t addr, int32_t val, std::string label);
    void log_repetitive(const char* format, ...);

    struct Config {
        double wheel_base, wheel_radius, ticks_per_rev;
        int max_rpm, min_rpm, l_id, r_id, baud_rate, uart_delay_ms;
        std::string l_port, r_port, odom_frame, base_frame, odom_topic, cmd_topic, drive_mode;
        double odom_freq, ctrl_freq, cmd_timeout, trim_forward, trim_reverse, torque_kp, max_torque;
        bool l_inv, r_inv, pub_tf, verbose;
    } cfg;

    static constexpr double PI_VAL = 3.14159265358979323846;
    static constexpr double MS_TO_SEC = 1000.0;
    static constexpr double MIN_TO_SEC = 60.0;
    static constexpr double DIV_HALF = 2.0;
    static constexpr int HW_BOOT_WAIT_MS = 2500;    
    static constexpr int LOG_THROTTLE_MS = 2000;

    static constexpr size_t SOLO_PACKET_LEN = 10;
    static constexpr uint8_t SOLO_INITIATOR = 0xFF;
    static constexpr uint8_t SOLO_ENDING = 0xFE;
    static constexpr uint8_t SOLO_ERROR_BYTE = 0xEE;
    static constexpr uint8_t PAD_BYTE = 0x00;
    static constexpr uint8_t CRC_BYTE = 0x00;

    static constexpr uint8_t CMD_CMD_MODE = 0x02;
    static constexpr uint8_t CMD_TORQUE_REF = 0x04;
    static constexpr uint8_t CMD_SPEED_REF = 0x05;
    static constexpr uint8_t CMD_POS_REF = 0x1B;
    static constexpr uint8_t CMD_MOTOR_DIRECTION = 0x0C; 
    static constexpr uint8_t CMD_CONTROL_MODE = 0x16; 

    // Corrected to the true SOLO Telemetry Registers
    static constexpr uint8_t READ_SPD_FEEDBACK = 0x96;
    static constexpr uint8_t READ_POS_FEEDBACK = 0xA0;

    static constexpr int32_t VAL_DIGITAL_MODE = 1;     
    static constexpr int32_t VAL_SPEED_MODE = 0;     
    static constexpr int32_t VAL_TORQUE_MODE = 1;     
    static constexpr int32_t VAL_POSITION_MODE = 2;     
    static constexpr int32_t VAL_DIR_CCW = 0; 
    static constexpr int32_t VAL_DIR_CW = 1;  

    static constexpr size_t IDX_HDR1 = 0;
    static constexpr size_t IDX_HDR2 = 1;
    static constexpr size_t IDX_DATA1 = 4;
    static constexpr size_t IDX_DATA2 = 5;
    static constexpr size_t IDX_DATA3 = 6;
    static constexpr size_t IDX_DATA4 = 7;
    static constexpr size_t IDX_END = 9;
    static constexpr int SHIFT_24 = 24;
    static constexpr int SHIFT_16 = 16;
    static constexpr int SHIFT_8 = 8;

    double x_ = 0.0, y_ = 0.0, th_ = 0.0;
    int32_t last_l_pos_ = 0, last_r_pos_ = 0;
    double target_v_ = 0.0, target_w_ = 0.0;
    rclcpp::Time last_cmd_time_;
    bool first_run_ = true;
    bool hardware_ready_ = false;

    boost::asio::io_service io_;
    std::shared_ptr<boost::asio::serial_port> l_serial_, r_serial_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr ctrl_timer_, odom_timer_;
};

#endif
