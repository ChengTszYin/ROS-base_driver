#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/int8_multi_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <serial/serial.h>
#include <string>
#include <vector>
#include <cstring>
#include <cmath>
#include <memory>

using namespace std::chrono_literals;

// ====================== Protocol Structures ======================
struct Hostmessage {
    uint8_t HleftID  = 0x01;
    int16_t Hleftspeed = 0;
    uint8_t HrightID = 0x02;
    int16_t Hrightspeed = 0;
    uint8_t LleftID  = 0x03;
    int16_t Lleftspeed = 0;
    uint8_t LrightID = 0x04;
    int16_t Lrightspeed = 0;
};

struct RecvMessage {
    uint8_t  HleftID;
    int16_t  Hleftspeed;
    uint8_t  HrightID;
    int16_t  Hrightspeed;
    uint8_t  LleftID;
    int16_t  Lleftspeed;
    uint8_t  LrightID;
    int16_t  Lrightspeed;
    int16_t  acc_x, acc_y, acc_z;
    int16_t  gyro_x, gyro_y, gyro_z;
    int16_t  Q0, Q1, Q2, Q3;
    int16_t  sensor1, sensor2;
    uint8_t  d80nk1, d80nk2, d80nk3, d80nk4;
};

// ====================== Main Node ======================
class RobotInterfaceNode : public rclcpp::Node
{
public:
    RobotInterfaceNode() : Node("robot_interface_node")
    {
        // ---------- Parameters (matched to working ROS1 defaults) ----------
        this->declare_parameter<std::string>("ser_port", "/dev/ttyUSB0");
        this->declare_parameter<int>("baud_rate", 115200);
        this->declare_parameter<double>("fakewheelDia", 0.1007 / 2.0);
        this->declare_parameter<double>("fakeTrack", 0.280);
        this->declare_parameter<double>("wheelDia", 0.01007 / 2.0);
        this->declare_parameter<double>("Track", 0.280);
        this->declare_parameter<double>("loop_hz", 100.0);
        this->declare_parameter<double>("odom_linear_scale", 1.0);

        port_         = this->get_parameter("ser_port").as_string();
        baud_         = this->get_parameter("baud_rate").as_int();
        fakewheelDia_ = this->get_parameter("fakewheelDia").as_double();
        fakeTrack_    = this->get_parameter("fakeTrack").as_double();
        wheelDia_     = this->get_parameter("wheelDia").as_double();
        Track_        = this->get_parameter("Track").as_double();
        double loop_hz = this->get_parameter("loop_hz").as_double();
        odom_linear_scale = this->get_parameter("odom_linear_scale").as_double();

        wheel_cir_ = (wheelDia_ * M_PI) / 60.0;   // rpm → m/s

        // ---------- Serial ----------
        try {
            ser_.setPort(port_);
            ser_.setBaudrate(baud_);
            serial::Timeout to = serial::Timeout::simpleTimeout(1000);  // match ROS1
            ser_.setTimeout(to);
            ser_.open();
            RCLCPP_INFO(this->get_logger(), "Serial opened on %s @ %d", port_.c_str(), baud_);
        } catch (const std::exception &e) {
            RCLCPP_FATAL(this->get_logger(), "Unable to open serial port: %s", e.what());
            throw;
        }

        // ---------- Publishers ----------
        front_pub_ = this->create_publisher<sensor_msgs::msg::Range>("front_dist", 1000);
        back_pub_  = this->create_publisher<sensor_msgs::msg::Range>("back_dist", 1000);
        imu_pub_   = this->create_publisher<sensor_msgs::msg::Imu>("imu", 1000);
        wsad_pub_  = this->create_publisher<std_msgs::msg::Int8MultiArray>("WSAD", 10);
        odom_pub_  = this->create_publisher<nav_msgs::msg::Odometry>("odom", 50);

        // ---------- Subscriber ----------
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10,
            std::bind(&RobotInterfaceNode::cmdCallback, this, std::placeholders::_1));

        // ---------- TF ----------
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // ---------- Timer ----------
        auto period = std::chrono::duration<double>(1.0 / loop_hz);
        timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&RobotInterfaceNode::timerCallback, this));

        RCLCPP_INFO(this->get_logger(), "robot_interface_node started");
    }

    ~RobotInterfaceNode()
    {
        if (ser_.isOpen()) ser_.close();
    }

private:
    void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        double speed_req = msg->linear.x;
        double angular_speed_req = msg->angular.z;

        double speed_req_left  = speed_req - (angular_speed_req * (fakeTrack_ / 2.0));
        double speed_req_right = speed_req + (angular_speed_req * (fakeTrack_ / 2.0));

        l_rpm_ = static_cast<int16_t>(std::trunc((speed_req_left  / (M_PI * fakewheelDia_)) * 60.0));
        r_rpm_ = static_cast<int16_t>(std::trunc((speed_req_right / (M_PI * fakewheelDia_)) * 60.0));
    }

    void timerCallback()
    {
        // 1. Send speed command every cycle
        Hostmessage host;
        host.Hleftspeed  = l_rpm_;
        host.Lleftspeed  = l_rpm_;
        host.Hrightspeed = -r_rpm_;
        host.Lrightspeed = -r_rpm_;
        putSpeed(host);

        // 2. Drain whatever is available into the RX stream buffer
        size_t available = ser_.available();
        if (available > 0) {
            rx_buf_ += ser_.read(available);
        }

        // Recover 42-byte telemetry frames. The firmware puts 0xAA in byte 0 and
        // stores sum(bytes 0..40) in byte 41, so sync on the header and slide one
        // byte on any mismatch instead of assuming the stream is aligned.
        while (rx_buf_.size() >= kFrameLen) {
            if (static_cast<uint8_t>(rx_buf_[0]) != kFrameHdr) {
                size_t idx = rx_buf_.find(static_cast<char>(kFrameHdr), 1);
                if (idx == std::string::npos) { rx_buf_.clear(); break; }
                rx_buf_.erase(0, idx);
                continue;
            }

            uint8_t buffer[kFrameLen];
            std::memcpy(buffer, rx_buf_.data(), kFrameLen);

            uint8_t crc = 0;
            for (int i = 0; i < kFrameLen - 1; ++i) crc += buffer[i];

            if (crc == buffer[kFrameLen - 1]) {
                rx_buf_.erase(0, kFrameLen);
                RecvMessage recv;
                parsePacket(buffer, recv);
                publishAll(recv);
                updateOdometry(recv);
                ++rx_frames_;
            } else {
                rx_buf_.erase(0, 1);   // false header, slide one byte
            }
        }
        if (rx_buf_.size() > 1024) rx_buf_.clear();   // overflow guard

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "RX frames: %u, buffered bytes: %zu", rx_frames_, rx_buf_.size());
    }

    // -------------------- Serial helpers --------------------
    uint8_t getcrc(const uint8_t *data, int len)
    {
        uint8_t sum = 0;
        for (int i = 0; i < len; ++i) sum += data[i];
        return sum;
    }

    void putSpeed(const Hostmessage &host)
    {
        if (!ser_.isOpen()) return;

        uint8_t sendByte[14];
        sendByte[0]  = 0x00;
        sendByte[1]  = host.HleftID;
        sendByte[2]  = (host.Hleftspeed >> 8) & 0xFF;
        sendByte[3]  = host.Hleftspeed & 0xFF;
        sendByte[4]  = host.HrightID;
        sendByte[5]  = (host.Hrightspeed >> 8) & 0xFF;
        sendByte[6]  = host.Hrightspeed & 0xFF;
        sendByte[7]  = host.LleftID;
        sendByte[8]  = (host.Lleftspeed >> 8) & 0xFF;
        sendByte[9]  = host.Lleftspeed & 0xFF;
        sendByte[10] = host.LrightID;
        sendByte[11] = (host.Lrightspeed >> 8) & 0xFF;
        sendByte[12] = host.Lrightspeed & 0xFF;
        sendByte[13] = getcrc(sendByte, 13);

        ser_.write(sendByte, 14);
    }

    void parsePacket(const uint8_t *buf, RecvMessage &msg)
    {
        msg.HleftID     = buf[1];
        msg.Hleftspeed  = static_cast<int16_t>((buf[2] << 8) | (buf[3] & 0xFF));
        msg.HrightID    = buf[4] & 0xFF;
        msg.Hrightspeed = static_cast<int16_t>((buf[5] << 8) | (buf[6] & 0xFF));
        msg.LleftID     = buf[7];
        msg.Lleftspeed  = static_cast<int16_t>((buf[8] << 8) | (buf[9] & 0xFF));
        msg.LrightID    = buf[10] & 0xFF;
        msg.Lrightspeed = static_cast<int16_t>((buf[11] << 8) | (buf[12] & 0xFF));

        msg.acc_x  = static_cast<int16_t>((buf[13] << 8) | buf[14]);
        msg.acc_y  = static_cast<int16_t>((buf[15] << 8) | buf[16]);
        msg.acc_z  = static_cast<int16_t>((buf[17] << 8) | buf[18]);
        msg.gyro_x = static_cast<int16_t>((buf[19] << 8) | buf[20]);
        msg.gyro_y = static_cast<int16_t>((buf[21] << 8) | buf[22]);
        msg.gyro_z = static_cast<int16_t>((buf[23] << 8) | buf[24]);
        msg.Q0     = static_cast<int16_t>((buf[25] << 8) | buf[26]);
        msg.Q1     = static_cast<int16_t>((buf[27] << 8) | buf[28]);
        msg.Q2     = static_cast<int16_t>((buf[29] << 8) | buf[30]);
        msg.Q3     = static_cast<int16_t>((buf[31] << 8) | buf[32]);
        msg.sensor1 = static_cast<int16_t>((buf[33] << 8) | buf[34]);
        msg.sensor2 = static_cast<int16_t>((buf[35] << 8) | buf[36]);

        msg.d80nk1 = buf[37];
        msg.d80nk2 = buf[38];
        msg.d80nk3 = buf[39];
        msg.d80nk4 = buf[40];
    }

    void publishAll(const RecvMessage &recv)
    {
        auto stamp = this->now();

        // Distance
        sensor_msgs::msg::Range front, back;
        front.header.stamp = stamp;
        front.header.frame_id = "front_sonar";
        front.min_range = 0.02;
        front.max_range = 0.72;
        front.range = recv.sensor1 / 1000.0;
        front_pub_->publish(front);

        back.header.stamp = stamp;
        back.header.frame_id = "back_sonar";
        back.min_range = 0.02;
        back.max_range = 0.72;
        back.range = recv.sensor2 / 1000.0;
        back_pub_->publish(back);

        // IMU
        sensor_msgs::msg::Imu imu;
        imu.header.stamp = stamp;
        imu.header.frame_id = "imu_link";
        imu.linear_acceleration.x = recv.acc_x;
        imu.linear_acceleration.y = recv.acc_y;
        imu.linear_acceleration.z = recv.acc_z;
        imu.angular_velocity.x = recv.gyro_x;
        imu.angular_velocity.y = recv.gyro_y;
        imu.angular_velocity.z = recv.gyro_z;
        imu.orientation.w = recv.Q0 / 32768.0;
        imu.orientation.x = recv.Q1 / 32768.0;
        imu.orientation.y = recv.Q2 / 32768.0;
        imu.orientation.z = recv.Q3 / 32768.0;
        imu_pub_->publish(imu);

        // Bumpers
        std_msgs::msg::Int8MultiArray wsad;
        wsad.data = {
            static_cast<int8_t>(recv.d80nk1 - 48),
            static_cast<int8_t>(recv.d80nk2 - 48),
            static_cast<int8_t>(recv.d80nk3 - 48),
            static_cast<int8_t>(recv.d80nk4 - 48)
        };
        wsad_pub_->publish(wsad);
    }

    void updateOdometry(const RecvMessage &recv)
    {
        // Raw values from STM32 (same mapping as ROS1)
        double speed_act_upper_left  = recv.Lrightspeed;
        double speed_act_upper_right = recv.Lleftspeed;
        double speed_act_lower_left  = recv.Hrightspeed;
        double speed_act_lower_right = recv.Hleftspeed;

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
            "Raw speeds: UL=%.1f UR=%.1f LL=%.1f LR=%.1f",
            speed_act_upper_left, speed_act_upper_right,
            speed_act_lower_left, speed_act_lower_right);

        // Correct signs: forward motion → positive x
        double speed_act_left  = (speed_act_upper_left  + speed_act_lower_left)  * wheel_cir_ / 2.0;
        double speed_act_right = -1.0 * (speed_act_upper_right + speed_act_lower_right) * wheel_cir_ / 2.0;

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
            "Converted: left=%.4f  right=%.4f  wheel_cir=%.6f",
            speed_act_left, speed_act_right, wheel_cir_);

        static rclcpp::Time last_time = this->get_clock()->now();
        rclcpp::Time current_time = this->get_clock()->now();

        double dt = (current_time - last_time).seconds();
        last_time = current_time;

        double dxy = (speed_act_left + speed_act_right) * dt / 2.0;
        // Match ROS1: no extra * 0.5
        double dth = ((speed_act_right - speed_act_left) * dt) / Track_;

        double dx = std::cos(dth) * dxy;
        double dy = std::sin(dth) * dxy;

        x_pos_ += (std::cos(theta_) * dx - std::sin(theta_) * dy) * odom_linear_scale;
        y_pos_ += (std::sin(theta_) * dx + std::cos(theta_) * dy) * odom_linear_scale;
        theta_ += dth;
        theta_ = std::atan2(std::sin(theta_), std::cos(theta_));

        // TF
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = this->now();
        t.header.frame_id = "odom";
        t.child_frame_id  = "base_link";
        t.transform.translation.x = x_pos_;
        t.transform.translation.y = y_pos_;
        t.transform.translation.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0, 0, theta_ + M_PI);
        t.transform.rotation = tf2::toMsg(q);
        tf_broadcaster_->sendTransform(t);

        // Odometry
        nav_msgs::msg::Odometry odom;
        odom.header = t.header;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";
        odom.pose.pose.position.x = x_pos_;
        odom.pose.pose.position.y = y_pos_;
        odom.pose.pose.orientation = t.transform.rotation;
        odom.twist.twist.linear.x  = (speed_act_left + speed_act_right) / 2.0;
        odom.twist.twist.angular.z = (speed_act_right - speed_act_left) / Track_;
        odom_pub_->publish(odom);
    }

    // -------------------- Members --------------------
    serial::Serial ser_;
    std::string port_;
    int baud_;

    // Telemetry framing: 0xAA + 4 x (ID, speed) + IMU + sonar + bumpers + sum
    static constexpr int     kFrameLen = 42;
    static constexpr uint8_t kFrameHdr = 0xAA;
    std::string rx_buf_;        // serial RX stream buffer (resyncable)
    uint32_t rx_frames_ = 0;    // valid telemetry frames seen

    double fakewheelDia_, fakeTrack_, wheelDia_, Track_, wheel_cir_, odom_linear_scale;
    int16_t l_rpm_ = 0, r_rpm_ = 0;

    double x_pos_ = 0.0, y_pos_ = 0.0, theta_ = 0.0;

    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr front_pub_, back_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<std_msgs::msg::Int8MultiArray>::SharedPtr wsad_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RobotInterfaceNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}