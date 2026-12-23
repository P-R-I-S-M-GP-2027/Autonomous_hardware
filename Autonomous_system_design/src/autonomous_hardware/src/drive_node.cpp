#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include "autonomous_hardware/motor_driver.hpp"

namespace autonomous_hardware
{
using Clock = std::chrono::steady_clock;
using Twist = geometry_msgs::msg::Twist;
using Odom = nav_msgs::msg::Odometry;
using Joints = sensor_msgs::msg::JointState;
using namespace std::chrono_literals;

class Drive : public rclcpp::Node
{
public:
    Drive() : Node("drive_node")
    {
        const auto device = declare_parameter<std::string>("i2c_device", "/dev/i2c-1");
        const int ticks = declare_parameter<int>("enc_ticks_per_rev", 896);
        if (ticks <= 0 || limit_ < 1 || limit_ > 127 ||
            (left_sign_ != 1 && left_sign_ != -1) || (right_sign_ != 1 && right_sign_ != -1))
            throw std::invalid_argument("Invalid ticks, speed limit or encoder polarity");
        for (double value : {radius_, separation_, rate_, timeout_})
            if (!std::isfinite(value) || value <= 0)
                throw std::invalid_argument("Drive parameters must be positive and finite");
        radians_ = 2.0 * std::acos(-1.0) / ticks;
        if (!mock_ && (!driver_.setup(device) || !driver_.read_encoder_values(previous_)))
            throw std::runtime_error("Cannot initialize motors and encoders on " + device);

        joints_.name = {"left_wheel_joint", "right_wheel_joint"};
        joints_.position.resize(2);
        joints_.velocity.resize(2);
        odom_.header.frame_id = "odom";
        odom_.child_frame_id = "base_footprint";
        // Initial planar variance estimates. Tune with recorded encoder data.
        for (int i : {0, 7, 35}) {
            odom_.pose.covariance[i] = 0.01;
            odom_.twist.covariance[i] = 0.01;
        }
        odom_pub_ = create_publisher<Odom>("/odom", 10);
        joint_pub_ = create_publisher<Joints>("/joint_states", 10);
        command_ = create_subscription<Twist>("/cmd_vel", 1, [this](const Twist & msg) {
            const double turn = msg.angular.z * separation_ / 2;
            const double left = msg.linear.x - turn;
            const double right = msg.linear.x + turn;
            if (!std::isfinite(left) || !std::isfinite(right)) {
                target_ = {};
                return;
            }
            target_ = {to_ticks(left), to_ticks(right)};
            received_ = Clock::now();
        });
        last_ = Clock::now();
        timer_ = create_wall_timer(20ms, [this] { update(); });
        RCLCPP_INFO(get_logger(), "Drive ready (%s)", mock_ ? "mock" : device.c_str());
    }

private:
    int to_ticks(double speed) const
    {
        const double ticks = speed / (radius_ * radians_ * rate_);
        return static_cast<int>(std::round(std::clamp(ticks, -double(limit_), double(limit_))));
    }

    static int64_t delta(int32_t current, int32_t previous)
    {
        const uint32_t diff = uint32_t(current) - uint32_t(previous);
        return diff <= INT32_MAX ? int64_t(diff) : int64_t(diff) - (1LL << 32);
    }

    void update()
    {
        const auto time = Clock::now();
        const double dt = std::chrono::duration<double>(time - last_).count();
        if (dt <= 0) return;
        last_ = time;
        if (std::chrono::duration<double>(time - received_).count() >= timeout_)
            target_ = {};

        // Integrate the previous command over the interval that just ended.
        double left, right;
        if (mock_) {
            left = applied_[0] * rate_ * dt * radians_;
            right = applied_[1] * rate_ * dt * radians_;
            applied_ = target_;
        } else {
            MotorDriver::Encoders counts;
            if (!driver_.read_encoder_values(counts)) {
                driver_.set_motor_values(0, 0);
                throw std::runtime_error("Encoder read failed, stopping drive");
            }
            left = left_sign_ * delta(counts[0], previous_[0]) * radians_;
            right = right_sign_ * delta(counts[1], previous_[1]) * radians_;
            previous_ = counts;
            if (!driver_.set_motor_values(target_[0], target_[1]))
                throw std::runtime_error("Motor write failed, stopping drive");
        }
        joints_.position[0] += left;
        joints_.position[1] += right;
        joints_.velocity = {left / dt, right / dt};
        const double distance = radius_ * (right + left) / 2;
        const double angle = radius_ * (right - left) / separation_;
        const double half = angle / 2;
        const double chord = std::abs(half) < 1e-8 ? distance : distance * std::sin(half) / half;
        auto & pose = odom_.pose.pose;
        pose.position.x += chord * std::cos(yaw_ + half);
        pose.position.y += chord * std::sin(yaw_ + half);
        yaw_ += angle;
        pose.orientation.z = std::sin(yaw_ / 2);
        pose.orientation.w = std::cos(yaw_ / 2);
        odom_.twist.twist.linear.x = distance / dt;
        odom_.twist.twist.angular.z = angle / dt;
        joints_.header.stamp = odom_.header.stamp = now();
        joint_pub_->publish(joints_);
        odom_pub_->publish(odom_);
    }

    const bool mock_ = declare_parameter("mock_hardware", false);
    const double radius_ = declare_parameter("wheel_radius", 0.03425);
    const double separation_ = declare_parameter("wheel_separation", 0.173);
    const double rate_ = declare_parameter("pid_rate_hz", 100.0);
    const double timeout_ = declare_parameter("cmd_vel_timeout", 0.3);
    const int limit_ = declare_parameter<int>("max_ticks_per_frame", 6);
    const int left_sign_ = declare_parameter<int>("left_encoder_sign", 1);
    const int right_sign_ = declare_parameter<int>("right_encoder_sign", 1);
    MotorDriver driver_;
    MotorDriver::Encoders previous_{};
    std::array<int, 2> target_{}, applied_{};
    Clock::time_point last_, received_{};
    double radians_, yaw_ = 0;
    Joints joints_;
    Odom odom_;
    rclcpp::Publisher<Joints>::SharedPtr joint_pub_;
    rclcpp::Publisher<Odom>::SharedPtr odom_pub_;
    rclcpp::Subscription<Twist>::SharedPtr command_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<autonomous_hardware::Drive>());
    } catch (const std::exception & error) {
        RCLCPP_FATAL(rclcpp::get_logger("drive_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
