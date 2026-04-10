#include "robot_controller_cpp/motor_driver.hpp"
#include <sys/ioctl.h>
#include <termios.h> 
#include <unistd.h>
#include <thread>

std::string MotorDriver::to_hex(const std::vector<uint8_t>& data) {
    std::stringstream ss;
    for (auto b : data) {
        ss << std::uppercase << std::hex << std::setw(2) << std::setfill('0') << (int)b << " ";
    }
    return ss.str();
}

MotorDriver::MotorDriver() : Node("motor_driver") {
    const std::vector<std::string> required_params = {
        "baud_rate", "wheel_base", "wheel_radius", "max_rpm", "min_rpm",
        "trim_forward", "trim_reverse", "left_motor_port", "left_motor_id",
        "right_motor_port", "right_motor_id", "left_motor_inverted",
        "right_motor_inverted", "ticks_per_rev", "odom_frame", "odom_topic",
        "base_frame", "odom_frequency", "control_frequency", "cmd_vel_timeout",
        "cmd_vel_topic", "publish_tf", "drive_mode", "torque_kp", "max_torque", "uart_delay_ms"
    };

    try {
        for (const auto & name : required_params) {
            if (name.find("id") != std::string::npos || name.find("rpm") != std::string::npos || name == "baud_rate" || name == "uart_delay_ms")
                this->declare_parameter<int>(name);
            else if (name.find("port") != std::string::npos || name.find("frame") != std::string::npos || name.find("topic") != std::string::npos || name == "drive_mode")
                this->declare_parameter<std::string>(name);
            else if (name.find("inverted") != std::string::npos || name == "publish_tf")
                this->declare_parameter<bool>(name);
            else
                this->declare_parameter<double>(name);
        }
    } catch (const std::exception & e) {
        RCLCPP_FATAL(this->get_logger(), "Param Check Failed: %s", e.what());
        rclcpp::shutdown(); return;
    }

    cfg.baud_rate = this->get_parameter("baud_rate").as_int();
    cfg.wheel_base = this->get_parameter("wheel_base").as_double();
    cfg.wheel_radius = this->get_parameter("wheel_radius").as_double();
    cfg.max_rpm = this->get_parameter("max_rpm").as_int();
    cfg.min_rpm = this->get_parameter("min_rpm").as_int();
    cfg.trim_f = this->get_parameter("trim_forward").as_double();
    cfg.trim_r = this->get_parameter("trim_reverse").as_double();
    cfg.l_port = this->get_parameter("left_motor_port").as_string();
    cfg.l_id = this->get_parameter("left_motor_id").as_int();
    cfg.r_port = this->get_parameter("right_motor_port").as_string();
    cfg.r_id = this->get_parameter("right_motor_id").as_int();
    cfg.l_inv = this->get_parameter("left_motor_inverted").as_bool();
    cfg.r_inv = this->get_parameter("right_motor_inverted").as_bool();
    cfg.ticks_per_rev = this->get_parameter("ticks_per_rev").as_double();
    cfg.odom_frame = this->get_parameter("odom_frame").as_string();
    cfg.odom_topic = this->get_parameter("odom_topic").as_string();
    cfg.base_frame = this->get_parameter("base_frame").as_string();
    cfg.odom_freq = this->get_parameter("odom_frequency").as_double();
    cfg.ctrl_freq = this->get_parameter("control_frequency").as_double();
    cfg.cmd_timeout = this->get_parameter("cmd_vel_timeout").as_double();
    cfg.cmd_topic = this->get_parameter("cmd_vel_topic").as_string();
    cfg.pub_tf = this->get_parameter("publish_tf").as_bool();
    cfg.max_torque = this->get_parameter("max_torque").as_double();
    cfg.drive_mode = this->get_parameter("drive_mode").as_string();
    cfg.uart_delay_ms = this->get_parameter("uart_delay_ms").as_int(); 

    RCLCPP_INFO(this->get_logger(), "--- STARTING UART BOOT SEQUENCE ---");
    
    try {
        l_serial_ = std::make_shared<boost::asio::serial_port>(io_);
        r_serial_ = std::make_shared<boost::asio::serial_port>(io_);

        boost::system::error_code ec;
        l_serial_->close(ec);
        r_serial_->close(ec);

        l_serial_->open(cfg.l_port);
        r_serial_->open(cfg.r_port);

        l_serial_->set_option(boost::asio::serial_port_base::baud_rate(cfg.baud_rate));
        r_serial_->set_option(boost::asio::serial_port_base::baud_rate(cfg.baud_rate));

        int l_fd = l_serial_->native_handle();
        int r_fd = r_serial_->native_handle();

        struct termios tty;
        if(tcgetattr(l_fd, &tty) == POSIX_SUCCESS) {
            tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
            tty.c_oflag &= ~OPOST;
            tty.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
            tty.c_cflag &= ~(CSIZE | PARENB);
            tty.c_cflag |= CS8;
            tty.c_cc[VMIN] = TERMIOS_VMIN;
            tty.c_cc[VTIME] = SERIAL_TIMEOUT_VTIME;
            tcsetattr(l_fd, TCSANOW, &tty);
            tcflush(l_fd, TCIOFLUSH);
        }
        if(tcgetattr(r_fd, &tty) == POSIX_SUCCESS) {
            tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
            tty.c_oflag &= ~OPOST;
            tty.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
            tty.c_cflag &= ~(CSIZE | PARENB);
            tty.c_cflag |= CS8;
            tty.c_cc[VMIN] = TERMIOS_VMIN;
            tty.c_cc[VTIME] = SERIAL_TIMEOUT_VTIME;
            tcsetattr(r_fd, TCSANOW, &tty);
            tcflush(r_fd, TCIOFLUSH);
        }

        int flags = TIOCM_DTR | TIOCM_RTS;
        ioctl(l_fd, TIOCMBIC, &flags);
        ioctl(r_fd, TIOCMBIC, &flags);
        
        std::this_thread::sleep_for(std::chrono::milliseconds(HW_RESET_TOGGLE_MS));                
        
        ioctl(l_fd, TIOCMBIS, &flags); 
        ioctl(r_fd, TIOCMBIS, &flags);
        
        std::this_thread::sleep_for(std::chrono::milliseconds(HW_BOOT_WAIT_MS)); 

    } catch (const std::exception &e) {
        RCLCPP_FATAL(this->get_logger(), "CRITICAL: Could not open ports: %s", e.what());
        rclcpp::shutdown(); return;
    }

    while (rclcpp::ok() && !hardware_ready_) {
        bool r_ok = test_connection(r_serial_, cfg.r_id, "RIGHT");
        bool l_ok = test_connection(l_serial_, cfg.l_id, "LEFT");

        if (l_ok && r_ok) {
            RCLCPP_INFO(this->get_logger(), "Controllers responded. Pushing SPEED MODE Setup...");
            
            // 1. Force into Speed Mode
            write_register_32(l_serial_, cfg.l_id, CMD_CONTROL_MODE, VAL_SPEED_MODE, "L_CTRL_MODE");
            write_register_32(r_serial_, cfg.r_id, CMD_CONTROL_MODE, VAL_SPEED_MODE, "R_CTRL_MODE");

            // 2. Force into Digital Mode
            write_register_32(l_serial_, cfg.l_id, CMD_CMD_MODE, VAL_DIGITAL_MODE, "L_DIGITAL_MODE");
            write_register_32(r_serial_, cfg.r_id, CMD_CMD_MODE, VAL_DIGITAL_MODE, "R_DIGITAL_MODE");
            
            // 3. Enable Motors
            write_register_32(l_serial_, cfg.l_id, CMD_ENABLE, VAL_MOTOR_ENABLE, "L_ENABLE");
            write_register_32(r_serial_, cfg.r_id, CMD_ENABLE, VAL_MOTOR_ENABLE, "R_ENABLE");
            
            hardware_ready_ = true;
            RCLCPP_INFO(this->get_logger(), "BLB002 HARDWARE READY.");
        } else {
            RCLCPP_WARN(this->get_logger(), "Handshake failed. Retrying...");
            rclcpp::sleep_for(std::chrono::seconds(HANDSHAKE_RETRY_S));
        }
    }

    sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        cfg.cmd_topic, QOS_DEPTH, std::bind(&MotorDriver::cmd_vel_cb, this, std::placeholders::_1));
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(cfg.odom_topic, QOS_DEPTH);
    if(cfg.pub_tf) tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    ctrl_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(MS_TO_SEC/cfg.ctrl_freq)), std::bind(&MotorDriver::control_loop, this));
    odom_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(MS_TO_SEC/cfg.odom_freq)), std::bind(&MotorDriver::odom_loop, this));
    
    last_cmd_time_ = this->now();
}

bool MotorDriver::test_connection(std::shared_ptr<boost::asio::serial_port> port, uint8_t addr, std::string side) {
    try {
        read_register_32(port, addr, CMD_READ_TEMP, side + "_PING");
        return true;
    } catch (const std::exception &e) {
        RCLCPP_DEBUG(this->get_logger(), "[%s] Ping failed: %s", side.c_str(), e.what());
        return false;
    }
}

int32_t MotorDriver::read_register_32(std::shared_ptr<boost::asio::serial_port> port, uint8_t addr, uint8_t cmd, std::string label) {
    std::vector<uint8_t> pkt = { SOLO_INITIATOR, SOLO_INITIATOR, addr, cmd, PAD_BYTE, PAD_BYTE, PAD_BYTE, PAD_BYTE, SOLO_CRC, SOLO_ENDING };
    
    RCLCPP_INFO(this->get_logger(), "[%s] TX-READ:  %s", label.c_str(), to_hex(pkt).c_str());
    boost::asio::write(*port, boost::asio::buffer(pkt));
    
    if (cfg.uart_delay_ms > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(cfg.uart_delay_ms));
    }
    
    std::vector<uint8_t> reply(SOLO_PACKET_LEN);
    size_t n = boost::asio::read(*port, boost::asio::buffer(reply));
    
    RCLCPP_INFO(this->get_logger(), "[%s] RX-REPLY: %s", label.c_str(), to_hex(reply).c_str());

    if (n < SOLO_PACKET_LEN) throw std::runtime_error("Timeout");
    if (reply[IDX_HDR1] != SOLO_INITIATOR || reply[IDX_HDR2] != SOLO_INITIATOR || reply[IDX_END] != SOLO_ENDING) {
        throw std::runtime_error("Bad Packet Format");
    }

    return static_cast<int32_t>((reply[IDX_DATA1] << SHIFT_24) | (reply[IDX_DATA2] << SHIFT_16) | (reply[IDX_DATA3] << SHIFT_8) | reply[IDX_DATA4]);
}

void MotorDriver::write_register_32(std::shared_ptr<boost::asio::serial_port> port, uint8_t addr, uint8_t cmd, int32_t value, std::string label) {
    uint8_t d1 = (value >> SHIFT_24) & BYTE_MASK;
    uint8_t d2 = (value >> SHIFT_16) & BYTE_MASK;
    uint8_t d3 = (value >> SHIFT_8) & BYTE_MASK;
    uint8_t d4 = value & BYTE_MASK;

    std::vector<uint8_t> pkt = { SOLO_INITIATOR, SOLO_INITIATOR, addr, cmd, d1, d2, d3, d4, SOLO_CRC, SOLO_ENDING };
    
    RCLCPP_INFO(this->get_logger(), "[%s] TX-WRITE: %s", label.c_str(), to_hex(pkt).c_str());
    boost::asio::write(*port, boost::asio::buffer(pkt));

    try {
        std::vector<uint8_t> ack(SOLO_PACKET_LEN);
        boost::asio::read(*port, boost::asio::buffer(ack));
        RCLCPP_INFO(this->get_logger(), "[%s] RX-ACK:   %s", label.c_str(), to_hex(ack).c_str());

        if (ack[IDX_DATA1] == SOLO_ERROR_BYTE && ack[IDX_DATA2] == SOLO_ERROR_BYTE) {
            RCLCPP_ERROR(this->get_logger(), "[%s] MOTOR HARDWARE REJECTED COMMAND! (EE EE EE EE)", label.c_str());
        }
    } catch (const std::exception& e) {
        RCLCPP_WARN(this->get_logger(), "[%s] Failed to read ACK: %s", label.c_str(), e.what());
    }

    if (cfg.uart_delay_ms > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(cfg.uart_delay_ms));
    }
}

void MotorDriver::send_speed_command(std::shared_ptr<boost::asio::serial_port> port, uint8_t addr, int32_t rpm, std::string label) {
    int32_t direction = (rpm >= 0) ? VAL_DIR_CW : VAL_DIR_CCW;
    int32_t absolute_rpm = std::abs(rpm);

    write_register_32(port, addr, CMD_MOTOR_DIRECTION, direction, label + "_DIR");
    write_register_32(port, addr, CMD_SPEED_REF, absolute_rpm, label);
}

void MotorDriver::control_loop() {
    if (!hardware_ready_) return;

    if ((this->now() - last_cmd_time_).seconds() > cfg.cmd_timeout) {
        target_v_ = 0.0; target_w_ = 0.0;
    }

    double v_l = target_v_ - (target_w_ * cfg.wheel_base / DIV_HALF);
    double v_r = target_v_ + (target_w_ * cfg.wheel_base / DIV_HALF);

    int32_t rpm_l = static_cast<int32_t>((v_l * MIN_TO_SEC) / (DIV_HALF * PI_VAL * cfg.wheel_radius));
    int32_t rpm_r = static_cast<int32_t>((v_r * MIN_TO_SEC) / (DIV_HALF * PI_VAL * cfg.wheel_radius));

    if (cfg.l_inv) { rpm_l *= -1; }
    if (cfg.r_inv) { rpm_r *= -1; }

    rpm_l = std::clamp(rpm_l, -cfg.max_rpm, cfg.max_rpm);
    rpm_r = std::clamp(rpm_r, -cfg.max_rpm, cfg.max_rpm);

    try {
        send_speed_command(l_serial_, cfg.l_id, rpm_l, "L_RPM_CMD");
        send_speed_command(r_serial_, cfg.r_id, rpm_r, "R_RPM_CMD");
    } catch (const std::exception &e) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_THROTTLE_MS_SLOW, "Motor Write Fail: %s", e.what());
    }
}

void MotorDriver::odom_loop() {
    if (!hardware_ready_) return;

    try {
        int32_t cur_l = read_register_32(l_serial_, cfg.l_id, CMD_POS_FEEDBACK, "L_POS");
        int32_t cur_r = read_register_32(r_serial_, cfg.r_id, CMD_POS_FEEDBACK, "R_POS");
        int32_t s_l   = read_register_32(l_serial_, cfg.l_id, CMD_SPEED_FEEDBACK, "L_SPD");
        int32_t s_r   = read_register_32(r_serial_, cfg.r_id, CMD_SPEED_FEEDBACK, "R_SPD");

        if (first_run_) {
            last_l_pos_ = cur_l; last_r_pos_ = cur_r;
            first_run_ = false; return;
        }

        int32_t dt_l = cfg.l_inv ? -(cur_l - last_l_pos_) : (cur_l - last_l_pos_);
        int32_t dt_r = cfg.r_inv ? -(cur_r - last_r_pos_) : (cur_r - last_r_pos_);

        double dist_l = (static_cast<double>(dt_l) / cfg.ticks_per_rev) * (DIV_HALF * PI_VAL * cfg.wheel_radius);
        double dist_r = (static_cast<double>(dt_r) / cfg.ticks_per_rev) * (DIV_HALF * PI_VAL * cfg.wheel_radius);
        
        double d_dist = (dist_r + dist_l) / DIV_HALF;
        double d_th = (dist_r - dist_l) / cfg.wheel_base;

        x_ += d_dist * std::cos(th_ + d_th / DIV_HALF);
        y_ += d_dist * std::sin(th_ + d_th / DIV_HALF);
        th_ += d_th;

        last_l_pos_ = cur_l; last_r_pos_ = cur_r;

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = this->now();
        odom.header.frame_id = cfg.odom_frame;
        odom.child_frame_id = cfg.base_frame;
        odom.pose.pose.position.x = x_; odom.pose.pose.position.y = y_;
        odom.pose.pose.orientation.z = std::sin(th_ / DIV_HALF); odom.pose.pose.orientation.w = std::cos(th_ / DIV_HALF);
        
        double v_l_fb = (static_cast<double>(s_l) / MIN_TO_SEC) * (DIV_HALF * PI_VAL * cfg.wheel_radius);
        double v_r_fb = (static_cast<double>(s_r) / MIN_TO_SEC) * (DIV_HALF * PI_VAL * cfg.wheel_radius);
        
        if (cfg.l_inv) { v_l_fb *= -1.0; }
        if (cfg.r_inv) { v_r_fb *= -1.0; }

        odom.twist.twist.linear.x = (v_r_fb + v_l_fb) / DIV_HALF;
        odom.twist.twist.angular.z = (v_r_fb - v_l_fb) / cfg.wheel_base;
        odom_pub_->publish(odom);

    } catch (const std::exception& e) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), LOG_THROTTLE_MS_SLOW, "Odom Loop Error: %s", e.what());
    }
}

void MotorDriver::cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg) {
    target_v_ = msg->linear.x; target_w_ = msg->angular.z; last_cmd_time_ = this->now();
}

MotorDriver::~MotorDriver() {
    if (hardware_ready_) {
        try {
            write_register_32(l_serial_, cfg.l_id, CMD_SPEED_REF, VAL_STOP_RPM, "L_STOP");
            write_register_32(r_serial_, cfg.r_id, CMD_SPEED_REF, VAL_STOP_RPM, "R_STOP");
            write_register_32(l_serial_, cfg.l_id, CMD_ENABLE, VAL_MOTOR_DISABLE, "L_DISABLE");
            write_register_32(r_serial_, cfg.r_id, CMD_ENABLE, VAL_MOTOR_DISABLE, "R_DISABLE");
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "Hardware disable on shutdown failed: %s", e.what());
        }
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorDriver>());
    rclcpp::shutdown();
    return 0;
}
