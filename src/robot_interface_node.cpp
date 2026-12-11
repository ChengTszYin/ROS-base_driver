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
#include <algorithm>   // std::max, std::abs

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
        // wheelDia MUST hold the same number as fakewheelDia: it is the size the
        // rpm in cmdCallback is computed FROM, and the size odometry divides
        // back OUT.  It used to default to 0.01007 / 2.0 - one zero too many, 10x
        // smaller than the command side - so the drives were told to run 10x the
        // rpm the odometry expected and every metre driven integrated as 10 cm.
        this->declare_parameter<double>("wheelDia", 0.1007 / 2.0);
        this->declare_parameter<double>("Track", 0.280);
        this->declare_parameter<double>("loop_hz", 100.0);
        this->declare_parameter<double>("odom_linear_scale", 1.0);
        // Skid-steer slip: the wheels of a 4-wheel skid-steer base travel further
        // than the body does, so an in-place turn measures as too much rotation.
        // 0.8 is the factor the ROS1 / r2 node settled on - keep it tunable.
        this->declare_parameter<double>("turn_scale", 0.8);
        // Open-loop odometry from cmd_vel, for the case where the drive feedback
        // path is dead (RS-485 RO -> PA3).  Off by default: an odometry that
        // silently invents motion is worse than one that honestly reports none.
        this->declare_parameter<bool>("odom_from_cmd_vel", false);
        // A telemetry frame older than this means the STM32 has stopped sending.
        this->declare_parameter<double>("feedback_timeout", 0.5);
        // The published base_link is rotated by this much against the heading
        // odometry integrates (the ROS1 / r2 node hard-coded 180 deg because on
        // this chassis base_link +x points at the robot's rear).  Set 0 if the
        // model in RViz drives backwards - the travel direction follows it.
        this->declare_parameter<double>("base_yaw_offset_deg", 180.0);
        // Which wheel speed the pose integrates: "auto" (default) uses the drive
        // rpm from the STM32 telemetry for as long as the bus answers and falls
        // back to cmd_vel when the drives report 0 rpm while being commanded -
        // that is the signature of a dead RS-485 return path (RO -> PA3) and it
        // keeps RViz moving instead of freezing, while warning about it.
        // "feedback" never invents motion; "cmd_vel" always integrates open loop.
        this->declare_parameter<std::string>("odom_source", "auto");
        // Command watchdog: timerCallback re-sends l_rpm_/r_rpm_ every cycle, so
        // without this a /cmd_vel publisher that dies (or a dropped stop command)
        // leaves the chassis driving at the last speed forever.  The ROS1 node
        // had no such guard; every real base station does.
        this->declare_parameter<double>("cmd_timeout", 0.5);

        port_         = this->get_parameter("ser_port").as_string();
        baud_         = this->get_parameter("baud_rate").as_int();
        fakewheelDia_ = this->get_parameter("fakewheelDia").as_double();
        fakeTrack_    = this->get_parameter("fakeTrack").as_double();
        wheelDia_     = this->get_parameter("wheelDia").as_double();
        Track_        = this->get_parameter("Track").as_double();
        loop_hz_      = this->get_parameter("loop_hz").as_double();
        odom_linear_scale = this->get_parameter("odom_linear_scale").as_double();
        turn_scale_       = this->get_parameter("turn_scale").as_double();
        odom_from_cmd_vel_ = this->get_parameter("odom_from_cmd_vel").as_bool();
        feedback_timeout_  = this->get_parameter("feedback_timeout").as_double();
        cmd_timeout_       = this->get_parameter("cmd_timeout").as_double();
        if (cmd_timeout_ < 0.1) cmd_timeout_ = 0.1;
        odom_source_       = this->get_parameter("odom_source").as_string();
        if (odom_source_ != "auto" && odom_source_ != "feedback" && odom_source_ != "cmd_vel") {
            RCLCPP_WARN(this->get_logger(),
                "odom_source '%s' is not auto|feedback|cmd_vel - using auto",
                odom_source_.c_str());
            odom_source_ = "auto";
        }
        yaw_offset_rad_    = this->get_parameter("base_yaw_offset_deg").as_double() * M_PI / 180.0;
        // base_link rotated by ~180 deg means its +x points backwards, so travel
        // has to be integrated in the opposite direction to stay consistent.
        body_flip_ = (std::cos(yaw_offset_rad_) < 0.0) ? -1.0 : 1.0;

        if (loop_hz_ < 1.0)            loop_hz_ = 1.0;
        if (feedback_timeout_ < 0.1)   feedback_timeout_ = 0.1;
        if (wheelDia_ <= 0.0)          wheelDia_ = fakewheelDia_;   // never divide by 0
        if (Track_    <= 0.0)          Track_    = fakeTrack_;

        // Metres of travel per minute of wheel rotation: rpm * wheel_cir_ = m/s.
        wheel_cir_ = (wheelDia_ * M_PI) / 60.0;

        if (std::abs(wheelDia_ - fakewheelDia_) > 1e-6) {
            RCLCPP_WARN(this->get_logger(),
                "wheelDia (%.5f) != fakewheelDia (%.5f): cmd_vel and odometry use "
                "different wheel sizes, so commanded and reported speed cannot agree",
                wheelDia_, fakewheelDia_);
        }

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
        auto period = std::chrono::duration<double>(1.0 / loop_hz_);
        timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&RobotInterfaceNode::timerCallback, this));

        RCLCPP_INFO(this->get_logger(),
            "geometry: cmd D=%.5f m track=%.3f | odom D=%.5f m track=%.3f "
            "(linear_scale %.3f, turn_scale %.2f, odom_source %s)",
            fakewheelDia_, fakeTrack_, wheelDia_, Track_, odom_linear_scale, turn_scale_,
            odom_source_.c_str());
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
        last_cmd_  = this->now();
        have_cmd_  = true;
    }

    void timerCallback()
    {
        // 0. Watchdog: no /cmd_vel for cmd_timeout_ means stop.  Without this the
        //    chassis would keep the last speed until something sends a zero.
        if (have_cmd_ && (this->now() - last_cmd_).seconds() > cmd_timeout_) {
            if (l_rpm_ != 0 || r_rpm_ != 0) {
                RCLCPP_WARN(this->get_logger(),
                    "no cmd_vel for %.2f s - stopping the chassis", cmd_timeout_);
            }
            have_cmd_ = false;
        }
        if (!have_cmd_) l_rpm_ = r_rpm_ = 0;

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
                storeFeedback(recv);
                ++rx_frames_;
            } else {
                rx_buf_.erase(0, 1);   // false header, slide one byte
            }
        }
        if (rx_buf_.size() > 1024) rx_buf_.clear();   // overflow guard

        // 3. Odometry runs off the timer, not off the frames: the pose keeps
        //    being published (and still holds a valid odom -> base_link) even
        //    when a telemetry frame is late or the STM32 stops sending.
        integrateOdometry();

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

    // The telemetry frame carries the drives' own rpm, not the command: in
    // chassis.cpp m_velocty[] is filled from the DDSM115 reply in writeBuffer()
    // and only the value that comes back is put on the wire to the host.
    // ID map (Chassis builds its drives as 0x01..0x04):
    //   0x01 upper-left, 0x02 upper-right, 0x03 lower-left, 0x04 lower-right
    void storeFeedback(const RecvMessage &recv)
    {
        const double rpm_ul = recv.Hleftspeed;    // 0x01
        const double rpm_ur = recv.Hrightspeed;   // 0x02
        const double rpm_ll = recv.Lleftspeed;    // 0x03
        const double rpm_lr = recv.Lrightspeed;   // 0x04

        // A false 0xAA in the stream can pass the 8 bit sum check and carry any
        // int16 at all.  A DDSM115 cannot turn faster than kMaxRpm; anything
        // above that would teleport the pose, so drop the sample and leave the
        // previous one (and its timestamp) alone.
        if (std::abs(rpm_ul) > kMaxRpm || std::abs(rpm_ur) > kMaxRpm ||
            std::abs(rpm_ll) > kMaxRpm || std::abs(rpm_lr) > kMaxRpm) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "implausible wheel rpm %+.0f %+.0f %+.0f %+.0f - frame ignored",
                rpm_ul, rpm_ur, rpm_ll, rpm_lr);
            return;
        }

        rpm_ul_ = rpm_ul;
        rpm_ur_ = rpm_ur;
        rpm_ll_ = rpm_ll;
        rpm_lr_ = rpm_lr;
        // Sticky: once the bus has answered with a real speed we trust it and
        // "auto" stops falling back to cmd_vel for the rest of the run.
        if (rpm_ul != 0.0 || rpm_ur != 0.0 || rpm_ll != 0.0 || rpm_lr != 0.0) {
            if (!feedback_seen_) {
                RCLCPP_INFO(this->get_logger(),
                    "drive feedback is alive: the motor bus answers, so odometry "
                    "will integrate the measured wheel speeds");
            }
            feedback_seen_ = true;
        }

        last_frame_ = this->now();
        have_frame_ = true;

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "wheel rpm: UL=%+.0f UR=%+.0f LL=%+.0f LR=%+.0f", rpm_ul, rpm_ur, rpm_ll, rpm_lr);
    }

    void integrateOdometry()
    {
        const rclcpp::Time now = this->now();

        double dt = have_last_odom_ ? (now - last_odom_).seconds() : 0.0;
        last_odom_ = now;
        have_last_odom_ = true;
        // A stalled thread or a clock step must not integrate one huge step.
        if (dt <= 0.0 || dt > 0.5) dt = 1.0 / loop_hz_;

        const double age = have_frame_ ? (now - last_frame_).seconds() : 1e9;
        if (!have_frame_) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "no telemetry frame received yet on %s - the STM32 is not sending "
                "0xAA frames (wrong port, wrong baud, or the board is not running). "
                "Odometry cannot move.", port_.c_str());
        } else if (age > feedback_timeout_) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "no telemetry frame for %.1f s on %s - the STM32 stopped sending 0xAA "
                "frames. Odometry cannot move.", age, port_.c_str());
        }

        // Two motors per side.  The right-hand pair is mounted mirrored: the
        // forward command reaches it as -r_rpm_ (cmdCallback) and the drives
        // report their own rpm in that same negative sense, so it is negated
        // once below, exactly as robot_interface_node_r2 did.
        double rpm_left  = (rpm_ul_ + rpm_ll_) / 2.0;
        double rpm_right = (rpm_ur_ + rpm_lr_) / 2.0;

        const bool cmd_moves = (std::abs(l_rpm_) + std::abs(r_rpm_)) > kRpmEps;
        const bool fb_moves  = (std::abs(rpm_left) + std::abs(rpm_right)) > kRpmEps;
        // Resolve the source for this step.  "auto" only falls back when the
        // drives are being commanded and the bus still answers 0 rpm - i.e. the
        // telemetry link works but the RS-485 return path does not.
        const bool open_loop = (odom_source_ == "cmd_vel") || odom_from_cmd_vel_ ||
                               (odom_source_ == "auto" && !feedback_seen_);

        if (!have_frame_ || age > feedback_timeout_) {
            rpm_left = rpm_right = 0.0;          // nothing reported: stand still
        } else if (cmd_moves && !fb_moves) {
            // The drives are told to turn but all four answer 0 rpm.  A DDSM115
            // always replies to a 0x64 frame, so this means the feedback path is
            // dead (RS-485 RO not reaching PA3) and no wheel rpm ever arrives.
            if (open_loop) {
                rpm_left  =  l_rpm_;
                rpm_right = -r_rpm_;             // the sign the drives would report
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "all four drives report 0 rpm while cmd_vel is non-zero: the "
                    "RS-485 return path is dead (RO -> PA3), so the pose is being "
                    "integrated OPEN-LOOP from cmd_vel. Distance will be close but "
                    "not exact until the wheel feedback works.");
            } else {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                    "cmd_vel asks for %+d/%+d rpm but all four drives report 0 rpm: "
                    "drive feedback is dead, odometry cannot integrate and the pose will "
                    "stay put in RViz. Fix RS-485 RO -> PA3, or run with "
                    "odom_source:=auto to integrate cmd_vel instead.",
                    static_cast<int>(l_rpm_), static_cast<int>(r_rpm_));
            }
        }

        const double speed_act_left  =  rpm_left  * wheel_cir_;
        const double speed_act_right = -rpm_right * wheel_cir_;   // mirrored side
        const double v_body = (speed_act_left + speed_act_right) / 2.0;   // m/s, forward +

        // base_link is published at theta_ + yaw_offset_rad_, so its +x axis may
        // point along the robot's rear (the 180 deg default); travel then
        // integrates in the opposite direction to stay consistent with it.
        const double dxy = body_flip_ * v_body * dt * odom_linear_scale;
        const double dth = ((speed_act_right - speed_act_left) * dt * turn_scale_) / Track_;

        // Integrate along the mid-heading of the step: using the end heading (as
        // the old code did) curls a straight drive into a slow arc.
        const double theta_mid = theta_ + 0.5 * dth;
        x_pos_ += dxy * std::cos(theta_mid);
        y_pos_ += dxy * std::sin(theta_mid);
        theta_  = std::atan2(std::sin(theta_ + dth), std::cos(theta_ + dth));

        publishOdometry(now, dxy / dt, dth / dt);
    }


    void publishOdometry(const rclcpp::Time &stamp, double v_base, double w_base)
    {
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = "odom";
        t.child_frame_id  = "base_link";
        t.transform.translation.x = x_pos_;
        t.transform.translation.y = y_pos_;
        t.transform.translation.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0, 0, theta_ + yaw_offset_rad_);
        t.transform.rotation = tf2::toMsg(q);

        tf_broadcaster_->sendTransform(t);

        nav_msgs::msg::Odometry odom;
        odom.header = t.header;
        odom.header.frame_id = "odom";
        odom.child_frame_id  = "base_link";
        odom.pose.pose.position.x = x_pos_;
        odom.pose.pose.position.y = y_pos_;
        odom.pose.pose.orientation = t.transform.rotation;
        // twist lives in base_link, i.e. after the M_PI yaw offset above
        odom.twist.twist.linear.x  = v_base;
        odom.twist.twist.angular.z = w_base;

        // AMCL / nav2 / robot_localization all read these.  All-zero covariance
        // means "perfectly known", which makes the filter treat odometry as
        // truth and distrust the laser; give it a realistic skid-steer drift.
        odom.pose.covariance[0]   = 0.02;   // x
        odom.pose.covariance[7]   = 0.02;   // y
        odom.pose.covariance[35]  = 0.05;   // yaw
        odom.twist.covariance[0]  = 0.02;
        odom.twist.covariance[7]  = 0.02;
        odom.twist.covariance[35] = 0.05;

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
    double loop_hz_ = 100.0, turn_scale_ = 0.8, feedback_timeout_ = 0.5;
    double cmd_timeout_ = 0.5;
    rclcpp::Time last_cmd_{0, 0, RCL_STEADY_TIME};
    bool   have_cmd_ = false;
    bool   feedback_seen_ = false;
    std::string odom_source_ = "auto";
    double yaw_offset_rad_ = M_PI, body_flip_ = -1.0;
    bool   odom_from_cmd_vel_ = false;
    int16_t l_rpm_ = 0, r_rpm_ = 0;

    // Newest wheel rpm reported by the STM32 (0x01 / 0x02 / 0x03 / 0x04), the
    // time it arrived, and the odometry integrator state.
    double rpm_ul_ = 0.0, rpm_ur_ = 0.0, rpm_ll_ = 0.0, rpm_lr_ = 0.0;
    bool   have_frame_ = false;
    rclcpp::Time last_frame_;
    bool   have_last_odom_ = false;
    rclcpp::Time last_odom_;

    // Anything above this is not a DDSM115 rpm but a misaligned frame.
    static constexpr double kMaxRpm = 1000.0;
    // Below this the wheels count as standing still.
    static constexpr double kRpmEps = 1.0;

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