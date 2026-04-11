#include "robot_controller_cpp/motor_driver.hpp"
#include <termios.h>
#include <cstdarg>
#include <thread>

std::string MotorDriver::to_hex(const std::vector<uint8_t>& data) {
    std::stringstream ss;
    for (auto b : data) ss << std::uppercase << std::hex << std::setw(2) << std::setfill('0') << (int)b << " ";
    return ss.str();
}

void MotorDriver::log_repetitive(const char* format, ...) {
    if (!cfg.verbose) return;
    char buffer[256];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    RCLCPP_INFO(this->get_logger(), "%s", buffer);
}

MotorDriver::MotorDriver() : Node("motor_driver") {
    try {
        this->declare_parameter<int>("baud_rate");
        this->declare_parameter<int>("uart_delay_ms");
        this->declare_parameter<int>("left_motor_id");
        this->declare_parameter<int>("right_motor_id");
        this->declare_parameter<int>("max_rpm");
        this->declare_parameter<int>("min_rpm");
        
        this->declare_parameter<std::string>("left_motor_port");
        this->declare_parameter<std::string>("right_motor_port");
        this->declare_parameter<std::string>("odom_frame");
        this->declare_parameter<std::string>("odom_topic");
        this->declare_parameter<std::string>("base_frame");
        this->declare_parameter<std::string>("cmd_vel_topic");
        this->declare_parameter<std::string>("drive_mode");
        
        this->declare_parameter<double>("wheel_base");
        this->declare_parameter<double>("wheel_radius");
        this->declare_parameter<double>("trim_forward");
        this->declare_parameter<double>("trim_reverse");
        this->declare_parameter<double>("ticks_per_rev");
        this->declare_parameter<double>("odom_frequency");
        this->declare_parameter<double>("control_frequency");
        this->declare_parameter<double>("cmd_vel_timeout");
        this->declare_parameter<double>("torque_kp");
        this->declare_parameter<double>("max_torque");
        
        this->declare_parameter<bool>("left_motor_inverted");
        this->declare_parameter<bool>("right_motor_inverted");
        this->declare_parameter<bool>("publish_tf");
        this->declare_parameter<bool>("verbose_logging");

        cfg.baud_rate = this->get_parameter("baud_rate").as_int();
        cfg.uart_delay_ms = this->get_parameter("uart_delay_ms").as_int();
        cfg.l_port = this->get_parameter("left_motor_port").as_string();
        cfg.r_port = this->get_parameter("right_motor_port").as_string();
        cfg.l_id = this->get_parameter("left_motor_id").as_int();
        cfg.r_id = this->get_parameter("right_motor_id").as_int();
        cfg.wheel_base = this->get_parameter("wheel_base").as_double();
        cfg.wheel_radius = this->get_parameter("wheel_radius").as_double();
        cfg.max_rpm = this->get_parameter("max_rpm").as_int();
        cfg.min_rpm = this->get_parameter("min_rpm").as_int();
        cfg.l_inv = this->get_parameter("left_motor_inverted").as_bool();
        cfg.r_inv = this->get_parameter("right_motor_inverted").as_bool();
        cfg.ticks_per_rev = this->get_parameter("ticks_per_rev").as_double();
        cfg.ctrl_freq = this->get_parameter("control_frequency").as_double();
        cfg.odom_freq = this->get_parameter("odom_frequency").as_double();
        cfg.cmd_timeout = this->get_parameter("cmd_vel_timeout").as_double();
        cfg.cmd_topic = this->get_parameter("cmd_vel_topic").as_string();
        cfg.odom_topic = this->get_parameter("odom_topic").as_string();
        cfg.odom_frame = this->get_parameter("odom_frame").as_string();
        cfg.base_frame = this->get_parameter("base_frame").as_string();
        cfg.drive_mode = this->get_parameter("drive_mode").as_string();
        cfg.trim_forward = this->get_parameter("trim_forward").as_double();
        cfg.trim_reverse = this->get_parameter("trim_reverse").as_double();
        cfg.torque_kp = this->get_parameter("torque_kp").as_double();
        cfg.max_torque = this->get_parameter("max_torque").as_double();
        cfg.pub_tf = this->get_parameter("publish_tf").as_bool();
        cfg.verbose = this->get_parameter("verbose_logging").as_bool();
    } catch (const std::exception & e) {
        RCLCPP_FATAL(this->get_logger(), "STRICT PARAMETER CHECK FAILED: %s", e.what());
        rclcpp::shutdown(); return;
    }

    try {
        l_serial_ = std::make_shared<boost::asio::serial_port>(io_, cfg.l_port);
        r_serial_ = std::make_shared<boost::asio::serial_port>(io_, cfg.r_port);
        l_serial_->set_option(boost::asio::serial_port_base::baud_rate(cfg.baud_rate));
        r_serial_->set_option(boost::asio::serial_port_base::baud_rate(cfg.baud_rate));

        struct termios tty;
        for (auto& s : {l_serial_, r_serial_}) {
            int fd = s->native_handle();
            if (tcgetattr(fd, &tty) == 0) {
                cfmakeraw(&tty);
                tcsetattr(fd, TCSANOW, &tty);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(HW_BOOT_WAIT_MS));
    } catch (const std::exception &e) {
        RCLCPP_FATAL(this->get_logger(), "CRITICAL: Could not open ports: %s", e.what());
        rclcpp::shutdown(); return;
    }

    int32_t target_mode = VAL_SPEED_MODE;
    if (cfg.drive_mode == "torque") target_mode = VAL_TORQUE_MODE;
    else if (cfg.drive_mode == "position") target_mode = VAL_POSITION_MODE;

    while (rclcpp::ok() && !hardware_ready_) {
        try {
            RCLCPP_INFO(this->get_logger(), "Handshaking SOLO Controllers (Enforcing DIGITAL + %s MODE)...", cfg.drive_mode.c_str());
            for (auto& pair : std::vector<std::pair<std::shared_ptr<boost::asio::serial_port>, int>>{{l_serial_, cfg.l_id}, {r_serial_, cfg.r_id}}) {
                write_register_32(pair.first, pair.second, CMD_CMD_MODE, VAL_DIGITAL_MODE, "CMD_MODE_SET");
                write_register_32(pair.first, pair.second, CMD_CONTROL_MODE, target_mode, "CTRL_MODE_SET");
            }
            hardware_ready_ = true;
            RCLCPP_INFO(this->get_logger(), "BLB002 HARDWARE READY. Configuration Accepted.");
        } catch (const std::exception &e) {
            RCLCPP_WARN(this->get_logger(), "Handshake Failed: %s. Retrying...", e.what());
            rclcpp::sleep_for(std::chrono::seconds(1));
        }
    }

    sub_ = this->create_subscription<geometry_msgs::msg::Twist>(cfg.cmd_topic, 10, std::bind(&MotorDriver::cmd_vel_cb, this, std::placeholders::_1));
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(cfg.odom_topic, 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    ctrl_timer_ = this->create_wall_timer(std::chrono::milliseconds((int)(MS_TO_SEC / cfg.ctrl_freq)), std::bind(&MotorDriver::control_loop, this));
    odom_timer_ = this->create_wall_timer(std::chrono::milliseconds((int)(MS_TO_SEC / cfg.odom_freq)), std::bind(&MotorDriver::odom_loop, this));
    
    last_cmd_time_ = this->now();
}

int32_t MotorDriver::read_register_32(std::shared_ptr<boost::asio::serial_port> port, uint8_t addr, uint8_t cmd, std::string label) {
    std::vector<uint8_t> pkt = { SOLO_INITIATOR, SOLO_INITIATOR, addr, cmd, PAD_BYTE, PAD_BYTE, PAD_BYTE, PAD_BYTE, CRC_BYTE, SOLO_ENDING };
    boost::asio::write(*port, boost::asio::buffer(pkt));
    
    std::vector<uint8_t> reply(SOLO_PACKET_LEN);
    boost::asio::read(*port, boost::asio::buffer(reply));

    if (reply[IDX_HDR1] != SOLO_INITIATOR || reply[IDX_END] != SOLO_ENDING) {
        throw std::runtime_error("Protocol Sync Lost");
    }

    uint32_t b1 = static_cast<uint32_t>(reply[IDX_DATA1]);
    uint32_t b2 = static_cast<uint32_t>(reply[IDX_DATA2]);
    uint32_t b3 = static_cast<uint32_t>(reply[IDX_DATA3]);
    uint32_t b4 = static_cast<uint32_t>(reply[IDX_DATA4]);

    uint32_t raw_val = (b1 << 24) | (b2 << 16) | (b3 << 8) | b4;
    int32_t parsed_val = static_cast<int32_t>(raw_val);

    if (cfg.verbose && (cmd == READ_SPD_FEEDBACK || cmd == READ_POS_FEEDBACK)) {
        static int dbg_counter = 0;
        if (dbg_counter++ % 10 == 0) { 
            RCLCPP_INFO(this->get_logger(), 
                "\n--- [%s] ODOM DEBUG ---\n"
                "RAW HEX : %s\n"
                "DECODED : %d\n"
                "-----------------------", 
                label.c_str(), to_hex(reply).c_str(), parsed_val);
        }
    } else if (!hardware_ready_) {
        RCLCPP_INFO(this->get_logger(), "[%s] RX: %s", label.c_str(), to_hex(reply).c_str());
    }

    return parsed_val;
}

void MotorDriver::write_register_32(std::shared_ptr<boost::asio::serial_port> port, uint8_t addr, uint8_t cmd, int32_t value, std::string label) {
    std::vector<uint8_t> pkt = { SOLO_INITIATOR, SOLO_INITIATOR, addr, cmd, 
                                (uint8_t)((value >> SHIFT_24) & 0xFF), (uint8_t)((value >> SHIFT_16) & 0xFF), 
                                (uint8_t)((value >> SHIFT_8) & 0xFF), (uint8_t)(value & 0xFF), 
                                CRC_BYTE, SOLO_ENDING };
    boost::asio::write(*port, boost::asio::buffer(pkt));
    
    std::vector<uint8_t> ack(SOLO_PACKET_LEN);
    boost::asio::read(*port, boost::asio::buffer(ack));
    
    if (!hardware_ready_) {
        RCLCPP_INFO(this->get_logger(), "[%s] TX-ACK: %s", label.c_str(), to_hex(ack).c_str());
    } else {
        log_repetitive("[%s] TX-ACK: %s", label.c_str(), to_hex(ack).c_str());
    }

    if (ack[IDX_DATA1] == SOLO_ERROR_BYTE) {
        throw std::runtime_error("Hardware Rejected CMD");
    }
}

void MotorDriver::send_drive_command(std::shared_ptr<boost::asio::serial_port> port, uint8_t addr, int32_t val, std::string label) {
    int32_t absolute_val = std::abs(val);
    int32_t direction = (val >= 0) ? VAL_DIR_CW : VAL_DIR_CCW;

    write_register_32(port, addr, CMD_MOTOR_DIRECTION, direction, label + "_DIR");
    
    if (cfg.drive_mode == "torque") {
        write_register_32(port, addr, CMD_TORQUE_REF, absolute_val, label + "_TRQ");
    } else if (cfg.drive_mode == "position") {
        write_register_32(port, addr, CMD_POS_REF, absolute_val, label + "_POS");
    } else {
        write_register_32(port, addr, CMD_SPEED_REF, absolute_val, label + "_SPD");
    }
}

void MotorDriver::control_loop() {
    if (!hardware_ready_) return;

    if ((this->now() - last_cmd_time_).seconds() > cfg.cmd_timeout) {
        target_v_ = 0.0; target_w_ = 0.0;
    }

    double v_l = target_v_ - (target_w_ * cfg.wheel_base / DIV_HALF);
    double v_r = target_v_ + (target_w_ * cfg.wheel_base / DIV_HALF);

    int32_t cmd_l = std::clamp((int32_t)((v_l * MIN_TO_SEC) / (DIV_HALF * PI_VAL * cfg.wheel_radius)), -cfg.max_rpm, cfg.max_rpm);
    int32_t cmd_r = std::clamp((int32_t)((v_r * MIN_TO_SEC) / (DIV_HALF * PI_VAL * cfg.wheel_radius)), -cfg.max_rpm, cfg.max_rpm);

    if (cfg.l_inv) cmd_l *= -1; 
    if (cfg.r_inv) cmd_r *= -1;

    log_repetitive("[CMD] Target V: %.2f, W: %.2f | CMD L: %d, CMD R: %d", target_v_, target_w_, cmd_l, cmd_r);

    try {
        send_drive_command(l_serial_, cfg.l_id, cmd_l, "L");
        send_drive_command(r_serial_, cfg.r_id, cmd_r, "R");
    } catch (const std::exception &e) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), MotorDriver::LOG_THROTTLE_MS, "Write Fail: %s", e.what());
    }
}

void MotorDriver::odom_loop() {
    if (!hardware_ready_) return;
    try {
        int32_t s_l = read_register_32(l_serial_, cfg.l_id, READ_SPD_FEEDBACK, "L_SPD_FB");
        int32_t s_r = read_register_32(r_serial_, cfg.r_id, READ_SPD_FEEDBACK, "R_SPD_FB");
        int32_t p_l = read_register_32(l_serial_, cfg.l_id, READ_POS_FEEDBACK, "L_POS_FB");
        int32_t p_r = read_register_32(r_serial_, cfg.r_id, READ_POS_FEEDBACK, "R_POS_FB");

        if (first_run_) {
            last_l_pos_ = p_l; 
            last_r_pos_ = p_r;
            first_run_ = false; 
            return;
        }

        int32_t delta_p_l_raw = static_cast<int32_t>(static_cast<uint32_t>(p_l) - static_cast<uint32_t>(last_l_pos_));
        int32_t delta_p_r_raw = static_cast<int32_t>(static_cast<uint32_t>(p_r) - static_cast<uint32_t>(last_r_pos_));

        int32_t delta_p_l = cfg.l_inv ? -delta_p_l_raw : delta_p_l_raw;
        int32_t delta_p_r = cfg.r_inv ? -delta_p_r_raw : delta_p_r_raw;

        double d_l = ((double)delta_p_l / cfg.ticks_per_rev) * (DIV_HALF * PI_VAL * cfg.wheel_radius);
        double d_r = ((double)delta_p_r / cfg.ticks_per_rev) * (DIV_HALF * PI_VAL * cfg.wheel_radius);
        
        double d_dist = (d_r + d_l) / DIV_HALF;
        double d_th = (d_r - d_l) / cfg.wheel_base;

        x_ += d_dist * std::cos(th_ + d_th / DIV_HALF);
        y_ += d_dist * std::sin(th_ + d_th / DIV_HALF);
        th_ += d_th;

        last_l_pos_ = p_l; 
        last_r_pos_ = p_r;

        double v_l_fb = ((double)s_l / MIN_TO_SEC) * (DIV_HALF * PI_VAL * cfg.wheel_radius) * (cfg.l_inv ? -1.0 : 1.0);
        double v_r_fb = ((double)s_r / MIN_TO_SEC) * (DIV_HALF * PI_VAL * cfg.wheel_radius) * (cfg.r_inv ? -1.0 : 1.0);
        
        double vx = (v_r_fb + v_l_fb) / DIV_HALF;
        double wz = (v_r_fb - v_l_fb) / cfg.wheel_base;

        rclcpp::Time current_time = this->now();

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = current_time;
        odom.header.frame_id = cfg.odom_frame;
        odom.child_frame_id = cfg.base_frame;
        odom.pose.pose.position.x = x_; 
        odom.pose.pose.position.y = y_;
        odom.pose.pose.orientation.z = std::sin(th_ / DIV_HALF); 
        odom.pose.pose.orientation.w = std::cos(th_ / DIV_HALF);
        odom.twist.twist.linear.x = vx; 
        odom.twist.twist.angular.z = wz;
        odom_pub_->publish(odom);

        if (cfg.pub_tf) {
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = current_time;
            t.header.frame_id = cfg.odom_frame;
            t.child_frame_id = cfg.base_frame;
            t.transform.translation.x = x_; 
            t.transform.translation.y = y_;
            t.transform.rotation.z = odom.pose.pose.orientation.z;
            t.transform.rotation.w = odom.pose.pose.orientation.w;
            tf_broadcaster_->sendTransform(t);
        }

        if (cfg.verbose) {
            static int odom_print_cnt = 0;
            if (odom_print_cnt++ % 10 == 0) {
                RCLCPP_INFO(this->get_logger(), 
                    "[ODOM PUB] vx: %.4f m/s | wz: %.4f rad/s | X: %.4f m | Y: %.4f m | Th: %.4f rad", 
                    vx, wz, x_, y_, th_);
            }
        }

    } catch (const std::exception &e) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), MotorDriver::LOG_THROTTLE_MS, "Odom Loop Error: %s", e.what());
    }
}

void MotorDriver::cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg) {
    target_v_ = msg->linear.x; target_w_ = msg->angular.z; last_cmd_time_ = this->now();
}

MotorDriver::~MotorDriver() {
    if (hardware_ready_) {
        RCLCPP_INFO(this->get_logger(), "Shutting down... Sending soft stop to motors.");
        try {
            send_drive_command(l_serial_, cfg.l_id, 0, "L_STOP");
            send_drive_command(r_serial_, cfg.r_id, 0, "R_STOP");
        } catch (...) {}
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorDriver>());
    rclcpp::shutdown();
    return 0;
}
