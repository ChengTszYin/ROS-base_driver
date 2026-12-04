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
#include <cmath>
#include <cstring>
#include <memory>
#include <sstream>
#include <iomanip>

using namespace std::chrono_literals;

struct m_wheel {
    uint8_t ID = 0x01;
    int16_t speed = 0;
};

struct Hostmessage {
    m_wheel hm[6];
};

struct recvMessage {
    m_wheel rm[6] = {};
    int16_t acc_x = 0, acc_y = 0, acc_z = 0;
    int16_t gyro_x = 0, gyro_y = 0, gyro_z = 0;
    int16_t Q0 = 0, Q1 = 0, Q2 = 0, Q3 = 0;
    int16_t sensor1 = 0, sensor2 = 0;
    uint8_t d80nk1 = 0, d80nk2 = 0, d80nk3 = 0, d80nk4 = 0;
};

class RobotInterfaceNode : public rclcpp::Node
{
public:
    RobotInterfaceNode() : Node("robot_interface_node")
    {
        this->declare_parameter<std::string>("ser_port", "/dev/ttyUSB0");
        this->declare_parameter<int>("baud_rate", 115200);
        this->declare_parameter<double>("fakewheelDia", 0.1007 / 2.0);
        this->declare_parameter<double>("fakeTrack", 0.450);
        // wheelDia must be the SAME value as fakewheelDia, otherwise cmd_vel and
        // odom use different wheel sizes and the odometry is scaled wrongly.
        this->declare_parameter<double>("wheelDia", 0.1007 / 2.0);
        this->declare_parameter<double>("Track", 0.450);
        this->declare_parameter<double>("loop_hz", 140.0);
        this->declare_parameter<double>("tx_hz", 40.0);

        port_         = this->get_parameter("ser_port").as_string();
        baud_         = this->get_parameter("baud_rate").as_int();
        fakewheelDia_ = this->get_parameter("fakewheelDia").as_double();
        fakeTrack_    = this->get_parameter("fakeTrack").as_double();
        wheelDia_     = this->get_parameter("wheelDia").as_double();
        Track_        = this->get_parameter("Track").as_double();
        loop_hz_      = this->get_parameter("loop_hz").as_double();
        tx_hz_        = this->get_parameter("tx_hz").as_double();

        double tx_rate = (tx_hz_ > 0.0 && tx_hz_ < loop_hz_) ? tx_hz_ : loop_hz_;
        tx_divider_ = std::max(1, static_cast<int>(std::lround(loop_hz_ / tx_rate)));

        // metres travelled per (rpm * second); same geometry as cmdCallback
        wheel_cir_ = (M_PI * wheelDia_) / 60.0;

        try {
            ser_.setPort(port_);
            ser_.setBaudrate(baud_);
            ser_.setBytesize(serial::eightbits);
            ser_.setParity(serial::parity_none);
            ser_.setStopbits(serial::stopbits_one);
            ser_.setFlowcontrol(serial::flowcontrol_none);
            serial::Timeout to = serial::Timeout::simpleTimeout(1000);
            ser_.setTimeout(to);
            ser_.open();
            RCLCPP_INFO(this->get_logger(), "Serial opened on %s @ %d (8N1, no flow control)",
                        port_.c_str(), baud_);
        } catch (const std::exception &e) {
            RCLCPP_FATAL(this->get_logger(), "Unable to open serial port: %s", e.what());
            throw;
        }

        front_pub_ = this->create_publisher<sensor_msgs::msg::Range>("front_dist", 1000);
        back_pub_  = this->create_publisher<sensor_msgs::msg::Range>("back_dist", 1000);
        imu_pub_   = this->create_publisher<sensor_msgs::msg::Imu>("imu", 1000);
        wsad_pub_  = this->create_publisher<std_msgs::msg::Int8MultiArray>("WSAD", 10);
        odom_pub_  = this->create_publisher<nav_msgs::msg::Odometry>("odom", 50);

        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 1000,
            std::bind(&RobotInterfaceNode::cmdCallback, this, std::placeholders::_1));

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        auto period = std::chrono::duration<double>(1.0 / loop_hz_);
        timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&RobotInterfaceNode::loop, this));

        last_publish_time_ = this->now();
        RCLCPP_INFO(this->get_logger(), "robot_interface_node (6-motor) started");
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
        l_rpm_ = static_cast<int>(std::trunc((speed_req_left  / (M_PI * fakewheelDia_)) * 60.0));
        r_rpm_ = static_cast<int>(std::trunc((speed_req_right / (M_PI * fakewheelDia_)) * 60.0));

        RCLCPP_INFO(this->get_logger(), "cmd: lin=%.3f ang=%.3f -> l_rpm=%d r_rpm=%d",
                    speed_req, angular_speed_req, l_rpm_, r_rpm_);
    }

    uint8_t getcrc(uint8_t *Bytecode, int len)
    {
        uint8_t sum = 0;
        for (int i = 0; i < len; i++) sum += Bytecode[i];
        return sum;
    }

    uint8_t checksum(uint8_t data[], int len)
    {
        uint8_t crc = 0;
        for (int i = 0; i < len; i++) crc = (crc + data[i]) & 0xFF;
        return crc;
    }

    void putSpeed(Hostmessage *hostmsg)
    {
        if (!ser_.isOpen()) return;

        hostmsg->hm[0].ID = 0x01;
        hostmsg->hm[1].ID = 0x02;
        hostmsg->hm[2].ID = 0x03;
        hostmsg->hm[3].ID = 0x04;
        hostmsg->hm[4].ID = 0x05;
        hostmsg->hm[5].ID = 0x06;

        uint8_t sendByte[20];
        sendByte[0]  = 0x00;
        sendByte[1]  = hostmsg->hm[0].ID;
        sendByte[2]  = (hostmsg->hm[0].speed >> 8) & 0xFF;
        sendByte[3]  = hostmsg->hm[0].speed & 0xFF;
        sendByte[4]  = hostmsg->hm[1].ID;
        sendByte[5]  = (hostmsg->hm[1].speed >> 8) & 0xFF;
        sendByte[6]  = hostmsg->hm[1].speed & 0xFF;
        sendByte[7]  = hostmsg->hm[2].ID;
        sendByte[8]  = (hostmsg->hm[2].speed >> 8) & 0xFF;
        sendByte[9]  = hostmsg->hm[2].speed & 0xFF;
        sendByte[10] = hostmsg->hm[3].ID;
        sendByte[11] = (hostmsg->hm[3].speed >> 8) & 0xFF;
        sendByte[12] = hostmsg->hm[3].speed & 0xFF;
        sendByte[13] = hostmsg->hm[4].ID;
        sendByte[14] = (hostmsg->hm[4].speed >> 8) & 0xFF;
        sendByte[15] = hostmsg->hm[4].speed & 0xFF;
        sendByte[16] = hostmsg->hm[5].ID;
        sendByte[17] = (hostmsg->hm[5].speed >> 8) & 0xFF;
        sendByte[18] = hostmsg->hm[5].speed & 0xFF;
        sendByte[19] = getcrc(sendByte, 19);

        int cur_l = hostmsg->hm[0].speed;
        int cur_r = hostmsg->hm[1].speed;
        if (cur_l != last_logged_l_ || cur_r != last_logged_r_) {
            std::ostringstream oss;
            oss << "TX (l=" << cur_l << " r=" << cur_r << "): ";
            for (int i = 0; i < 20; ++i)
                oss << std::hex << std::setw(2) << std::setfill('0')
                    << static_cast<int>(sendByte[i]) << " ";
            RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
            last_logged_l_ = cur_l;
            last_logged_r_ = cur_r;
        }

        // Write only — no flush (known to block/drop on wjwwood/serial ROS2 branch)
        ser_.write(sendByte, 20);
    }

    void readSpeed(recvMessage *recvmsg, uint8_t *bufferArray)
    {
        recvmsg->rm[0].ID = bufferArray[1];
        recvmsg->rm[0].speed = (int16_t)((bufferArray[2] << 8) | (bufferArray[3] & 0xFF));
        recvmsg->rm[1].ID = bufferArray[4] & 0xFF;
        recvmsg->rm[1].speed = (int16_t)((bufferArray[5] << 8) | (bufferArray[6] & 0xFF));
        recvmsg->rm[2].ID = bufferArray[7];
        recvmsg->rm[2].speed = (int16_t)((bufferArray[8] << 8) | (bufferArray[9] & 0xFF));
        recvmsg->rm[3].ID = bufferArray[10] & 0xFF;
        recvmsg->rm[3].speed = (int16_t)((bufferArray[11] << 8) | (bufferArray[12] & 0xFF));
        recvmsg->rm[4].ID = bufferArray[13] & 0xFF;
        recvmsg->rm[4].speed = (int16_t)((bufferArray[14] << 8) | (bufferArray[15] & 0xFF));
        recvmsg->rm[5].ID = bufferArray[16] & 0xFF;
        recvmsg->rm[5].speed = (int16_t)((bufferArray[17] << 8) | (bufferArray[18] & 0xFF));

        // NOTE: (x << 8) & 0xFF is always 0 - that silently dropped the high byte
        // and every negative value. Compose the full 16-bit big-endian word.
        recvmsg->acc_x  = (int16_t)((bufferArray[19] << 8) | bufferArray[20]);
        recvmsg->acc_y  = (int16_t)((bufferArray[21] << 8) | bufferArray[22]);
        recvmsg->acc_z  = (int16_t)((bufferArray[23] << 8) | bufferArray[24]);
        recvmsg->gyro_x = (int16_t)((bufferArray[25] << 8) | bufferArray[26]);
        recvmsg->gyro_y = (int16_t)((bufferArray[27] << 8) | bufferArray[28]);
        recvmsg->gyro_z = (int16_t)((bufferArray[29] << 8) | bufferArray[30]);
        recvmsg->Q0 = (int16_t)((bufferArray[31] << 8) | bufferArray[32]);
        recvmsg->Q1 = (int16_t)((bufferArray[33] << 8) | bufferArray[34]);
        recvmsg->Q2 = (int16_t)((bufferArray[35] << 8) | bufferArray[36]);
        recvmsg->Q3 = (int16_t)((bufferArray[37] << 8) | bufferArray[38]);
        recvmsg->sensor1 = (int16_t)((bufferArray[39] << 8) | bufferArray[40]);
        recvmsg->sensor2 = (int16_t)((bufferArray[41] << 8) | bufferArray[42]);
        recvmsg->d80nk1 = bufferArray[43];
        recvmsg->d80nk2 = bufferArray[44];
        recvmsg->d80nk3 = bufferArray[45];
        recvmsg->d80nk4 = bufferArray[46];
    }

    void handle_speed(const recvMessage &recv)
    {
        double speed_id_1 = recv.rm[0].speed;
        double speed_id_2 = recv.rm[1].speed;
        double speed_id_3 = recv.rm[2].speed;
        double speed_id_4 = recv.rm[3].speed;
        double speed_id_5 = recv.rm[4].speed;
        double speed_id_6 = recv.rm[5].speed;

        if (std::abs(speed_id_1) > 5000 || std::abs(speed_id_2) > 5000 ||
            std::abs(speed_id_3) > 5000 || std::abs(speed_id_4) > 5000 ||
            std::abs(speed_id_5) > 5000 || std::abs(speed_id_6) > 5000) {
            return;
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "RPM: %.0f %.0f %.0f %.0f %.0f %.0f",
            speed_id_1, speed_id_2, speed_id_3, speed_id_4, speed_id_5, speed_id_6);

        // 3 motors per side -> average, not sum/2
        double rpm_left  =  (speed_id_1 + speed_id_3 + speed_id_5) / 3.0;
        double rpm_right =  (speed_id_2 + speed_id_4 + speed_id_6) / 3.0;

        double speed_act_left  =  rpm_left  * wheel_cir_;
        double speed_act_right = -rpm_right * wheel_cir_;   // right side motors turn backwards

        // real elapsed time between telemetry frames (was a fixed 0.1 s!)
        rclcpp::Time now = this->now();
        double dt = 0.0;
        if (have_odom_time_) {
            dt = (now - last_odom_time_).seconds();
        }
        last_odom_time_ = now;
        have_odom_time_ = true;
        if (dt <= 0.0 || dt > 0.5) dt = 1.0 / std::max(loop_hz_, 1.0);

        // The published base_link yaw is theta_ + M_PI, so the body x-axis points
        // opposite to the theta_ propagation direction. Integrate the travel
        // backwards as well, otherwise RViz shows the robot driving towards -x.
        // dth keeps its sign so the left/right turn behaviour is unchanged.
        double dxy = -((speed_act_left + speed_act_right) * dt / 2.0);
        double dth = ((speed_act_right - speed_act_left) * dt) / Track_;

        if (dth > 0) dth *= 0.8;
        if (dth < 0) dth *= 0.8;

        double dx = std::cos(dth) * dxy;
        double dy = std::sin(dth) * dxy;

        x_pos_ += (std::cos(theta_) * dx - std::sin(theta_) * dy);
        y_pos_ += (std::sin(theta_) * dx + std::cos(theta_) * dy);
        theta_ += dth;
        theta_ = std::atan2(std::sin(theta_), std::cos(theta_));

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = this->now();
        t.header.frame_id = "odom";
        t.child_frame_id = "base_link";
        t.transform.translation.x = x_pos_;
        t.transform.translation.y = y_pos_;
        tf2::Quaternion q;
        q.setRPY(0, 0, theta_ + M_PI);
        t.transform.rotation = tf2::toMsg(q);
        tf_broadcaster_->sendTransform(t);

        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header = t.header;
        odom_msg.child_frame_id = "base_link";
        odom_msg.pose.pose.position.x = x_pos_;
        odom_msg.pose.pose.position.y = y_pos_;
        odom_msg.pose.pose.orientation = t.transform.rotation;
        odom_msg.twist.twist.linear.x = (speed_act_left + speed_act_right) / 2.0;
        odom_msg.twist.twist.angular.z = dth / dt;      // rate, not the increment
        odom_pub_->publish(odom_msg);
    }

    void publishSensors(const recvMessage &recv)
    {
        auto stamp = this->now();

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

        sensor_msgs::msg::Imu imu;
        imu.header.stamp = stamp;
        imu.header.frame_id = "imu_link";
        imu.linear_acceleration.x = recv.acc_x;
        imu.linear_acceleration.y = recv.acc_y;
        imu.linear_acceleration.z = recv.acc_z;
        imu.angular_velocity.x = recv.gyro_x;
        imu.angular_velocity.y = recv.gyro_y;
        imu.angular_velocity.z = recv.gyro_z;
        imu_pub_->publish(imu);

        std_msgs::msg::Int8MultiArray wsad;
        wsad.data = {
            static_cast<int8_t>(recv.d80nk1 - 48),
            static_cast<int8_t>(recv.d80nk2 - 48),
            static_cast<int8_t>(recv.d80nk3 - 48),
            static_cast<int8_t>(recv.d80nk4 - 48)
        };
        wsad_pub_->publish(wsad);
    }

    void loop()
    {
        // ---------------- 1. RX: drain port into a stream buffer ----------------
        size_t available = ser_.available();
        if (available > 0) {
            rx_buf_ += ser_.read(available);
        }

        // extract every complete 48-byte frame: sync on 0xAA + verify CRC
        // (firmware puts sum(bytes 0..46) in byte 47)
        while (rx_buf_.size() >= kFrameLen) {
            if (static_cast<uint8_t>(rx_buf_[0]) != kFrameHdr) {
                size_t idx = rx_buf_.find(static_cast<char>(kFrameHdr), 1);
                if (idx == std::string::npos) { rx_buf_.clear(); break; }
                rx_buf_.erase(0, idx);
                continue;
            }
            uint8_t frame[kFrameLen];
            std::memcpy(frame, rx_buf_.data(), kFrameLen);
            uint8_t crc = 0;
            for (int i = 0; i < kFrameLen - 1; i++) crc += frame[i];
            if (crc == frame[kFrameLen - 1]) {
                rx_buf_.erase(0, kFrameLen);
                readSpeed(&recv_, frame);
                handle_speed(recv_);
                rx_frames_++;
            } else {
                rx_buf_.erase(0, 1);   // false header, slide one byte
            }
        }
        if (rx_buf_.size() > 1024) rx_buf_.clear();   // overflow guard

        if ((this->now() - last_publish_time_).seconds() * 1000.0 >= 100.0) {
            publishSensors(recv_);
            last_publish_time_ = this->now();
        }

        // ---------------- 2. TX: command frame (rate limited) -------------------
        if (++tx_div_ >= tx_divider_) {
            tx_div_ = 0;
            hostmsg_.hm[0].speed = l_rpm_;
            hostmsg_.hm[2].speed = l_rpm_;
            hostmsg_.hm[4].speed = l_rpm_;
            hostmsg_.hm[1].speed = -r_rpm_;
            hostmsg_.hm[3].speed = -r_rpm_;
            hostmsg_.hm[5].speed = -r_rpm_;
            putSpeed(&hostmsg_);
        }
    }

    serial::Serial ser_;
    std::string port_;
    int baud_;

    static constexpr int    kFrameLen = 48;
    static constexpr uint8_t kFrameHdr = 0xAA;
    std::string rx_buf_;             // serial RX stream buffer (resyncable)
    uint32_t rx_frames_ = 0;         // valid telemetry frames seen
    int tx_div_ = 0;                 // TX rate divider
    int tx_divider_ = 1;             // derived from loop_hz_ / tx_hz

    double fakewheelDia_, fakeTrack_, wheelDia_, Track_, wheel_cir_, loop_hz_;
    double tx_hz_ = 40.0;
    rclcpp::Time last_odom_time_;
    bool   have_odom_time_ = false;
    int l_rpm_ = 0, r_rpm_ = 0;
    int last_logged_l_ = 9999, last_logged_r_ = 9999;

    double x_pos_ = 0.0, y_pos_ = 0.0, theta_ = 0.0;

    Hostmessage hostmsg_;
    recvMessage recv_;

    rclcpp::Time last_publish_time_;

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