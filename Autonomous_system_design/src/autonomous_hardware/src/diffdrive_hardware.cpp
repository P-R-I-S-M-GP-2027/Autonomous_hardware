#include "autonomous_hardware/diffdrive_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace autonomous_hardware
{

hardware_interface::CallbackReturn DiffDriveHardware::on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params)
{
    if (hardware_interface::SystemInterface::on_init(params) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger_, "Initializing autonomous differential-drive hardware.");

    const auto & info = params.hardware_info;

    try
    {
        const auto & parameters = info.hardware_parameters;

        const auto get_parameter =
            [&parameters](const std::string & name,
                          const std::string & default_value)
        {
            const auto it = parameters.find(name);
            return it != parameters.end() ? it->second : default_value;
        };

        config_.left_wheel_name =
            get_parameter(kLeftWheelNameParam, config_.left_wheel_name);
        config_.right_wheel_name =
            get_parameter(kRightWheelNameParam, config_.right_wheel_name);
        config_.serial_device =
            get_parameter(kSerialDeviceParam, config_.serial_device);
        config_.baud_rate = std::stoi(
            get_parameter(kBaudRateParam, std::to_string(config_.baud_rate)));
        config_.timeout_ms = std::stoi(
            get_parameter(kTimeoutParam, std::to_string(config_.timeout_ms)));
        config_.enc_ticks_per_rev = std::stoi(get_parameter(
            kEncTicksPerRevParam, std::to_string(config_.enc_ticks_per_rev)));
        config_.pid_rate_hz = std::stod(
            get_parameter(kPidRateHzParam, std::to_string(config_.pid_rate_hz)));
        config_.max_ticks_per_frame = std::stoi(get_parameter(
            kMaxTicksPerFrameParam,
            std::to_string(config_.max_ticks_per_frame)));
        config_.left_encoder_sign = std::stoi(get_parameter(
            kLeftEncoderSignParam, std::to_string(config_.left_encoder_sign)));
        config_.right_encoder_sign = std::stoi(get_parameter(
            kRightEncoderSignParam,
            std::to_string(config_.right_encoder_sign)));
    }
    catch (const std::exception & error)
    {
        RCLCPP_FATAL(logger_, "Invalid hardware parameter: %s", error.what());
        return hardware_interface::CallbackReturn::ERROR;
    }

    const bool valid_baud =
        (config_.baud_rate == 115200 || config_.baud_rate == 57600);

    if (config_.enc_ticks_per_rev <= 0 ||
        !std::isfinite(config_.pid_rate_hz) ||
        config_.pid_rate_hz <= 0.0 ||
        config_.timeout_ms <= 0 ||
        config_.max_ticks_per_frame <= 0 ||
        !valid_baud)
    {
        RCLCPP_FATAL(logger_, "Invalid hardware configuration.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (std::abs(config_.left_encoder_sign) != 1 ||
        std::abs(config_.right_encoder_sign) != 1)
    {
        RCLCPP_FATAL(logger_, "Encoder signs must be either +1 or -1.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (config_.left_wheel_name == config_.right_wheel_name)
    {
        RCLCPP_FATAL(logger_, "Left and right wheel joint names must differ.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (info.joints.size() != 2)
    {
        RCLCPP_FATAL(
            logger_,
            "Exactly two wheel joints are required; found %zu.",
            info.joints.size());
        return hardware_interface::CallbackReturn::ERROR;
    }

    bool left_found = false;
    bool right_found = false;

    for (const auto & joint : info.joints)
    {
        const bool is_left = (joint.name == config_.left_wheel_name);
        const bool is_right = (joint.name == config_.right_wheel_name);

        if (!is_left && !is_right)
        {
            RCLCPP_FATAL(logger_, "Unexpected wheel joint: %s", joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        left_found = left_found || is_left;
        right_found = right_found || is_right;

        if (joint.command_interfaces.size() != 1 ||
            joint.command_interfaces[0].name !=
                hardware_interface::HW_IF_VELOCITY)
        {
            RCLCPP_FATAL(
                logger_,
                "Joint '%s' must expose exactly one velocity command interface.",
                joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        bool position_found = false;
        bool velocity_found = false;

        for (const auto & interface : joint.state_interfaces)
        {
            if (interface.name == hardware_interface::HW_IF_POSITION)
            {
                position_found = true;
            }
            else if (interface.name == hardware_interface::HW_IF_VELOCITY)
            {
                velocity_found = true;
            }
        }

        if (joint.state_interfaces.size() != 2 ||
            !position_found ||
            !velocity_found)
        {
            RCLCPP_FATAL(
                logger_,
                "Joint '%s' must expose position and velocity state interfaces.",
                joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    if (!left_found || !right_found)
    {
        RCLCPP_FATAL(logger_, "Both configured wheel joints must exist.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    try
    {
        left_wheel_.setup(config_.left_wheel_name, config_.enc_ticks_per_rev);
        right_wheel_.setup(config_.right_wheel_name, config_.enc_ticks_per_rev);
    }
    catch (const std::exception & error)
    {
        RCLCPP_FATAL(logger_, "Wheel initialization failed: %s", error.what());
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(
        logger_,
        "Hardware parameters: device=%s baud=%d TPR=%d PID=%.2f Hz "
        "max=%d ticks/frame signs=%+d/%+d",
        config_.serial_device.c_str(),
        config_.baud_rate,
        config_.enc_ticks_per_rev,
        config_.pid_rate_hz,
        config_.max_ticks_per_frame,
        config_.left_encoder_sign,
        config_.right_encoder_sign);

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveHardware::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(
        logger_,
        "Connecting to ESP32 on %s at %d baud...",
        config_.serial_device.c_str(),
        config_.baud_rate);

    if (!motor_driver_.setup(
            config_.serial_device,
            config_.baud_rate,
            config_.timeout_ms,
            true))
    {
        RCLCPP_ERROR(
            logger_,
            "Could not connect to motor controller on %s.",
            config_.serial_device.c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }

    left_wheel_.enc_ = 0;
    right_wheel_.enc_ = 0;
    left_wheel_.pos_ = 0.0;
    right_wheel_.pos_ = 0.0;
    left_wheel_.vel_ = 0.0;
    right_wheel_.vel_ = 0.0;

    encoder_initialized_ = false;
    encoder_elapsed_s_ = 0.0;
    consecutive_read_failures_ = 0;

    RCLCPP_INFO(logger_, "ESP32 connection established.");
    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
DiffDriveHardware::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> interfaces;
    interfaces.emplace_back(
        left_wheel_.name_, hardware_interface::HW_IF_POSITION, &left_wheel_.pos_);
    interfaces.emplace_back(
        left_wheel_.name_, hardware_interface::HW_IF_VELOCITY, &left_wheel_.vel_);
    interfaces.emplace_back(
        right_wheel_.name_, hardware_interface::HW_IF_POSITION, &right_wheel_.pos_);
    interfaces.emplace_back(
        right_wheel_.name_, hardware_interface::HW_IF_VELOCITY, &right_wheel_.vel_);
    return interfaces;
}

std::vector<hardware_interface::CommandInterface>
DiffDriveHardware::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> interfaces;
    interfaces.emplace_back(
        left_wheel_.name_, hardware_interface::HW_IF_VELOCITY, &left_wheel_.cmd_);
    interfaces.emplace_back(
        right_wheel_.name_, hardware_interface::HW_IF_VELOCITY, &right_wheel_.cmd_);
    return interfaces;
}

hardware_interface::CallbackReturn DiffDriveHardware::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(logger_, "Activating differential-drive hardware.");

    left_wheel_.cmd_ = 0.0;
    right_wheel_.cmd_ = 0.0;
    left_wheel_.vel_ = 0.0;
    right_wheel_.vel_ = 0.0;

    encoder_initialized_ = false;
    encoder_elapsed_s_ = 0.0;
    consecutive_read_failures_ = 0;

    if (!motor_driver_.is_connected())
    {
        RCLCPP_ERROR(logger_, "Cannot activate: ESP32 is disconnected.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (!motor_driver_.set_motor_values(0, 0))
    {
        RCLCPP_ERROR(
            logger_,
            "Motor controller did not acknowledge activation stop command.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger_, "Hardware activated with zero wheel command.");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveHardware::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(logger_, "Deactivating differential-drive hardware.");

    left_wheel_.cmd_ = 0.0;
    right_wheel_.cmd_ = 0.0;

    if (motor_driver_.is_connected() && !motor_driver_.set_motor_values(0, 0))
    {
        RCLCPP_ERROR(
            logger_,
            "Motor controller did not acknowledge deactivation stop command.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    motor_driver_.close();
    RCLCPP_INFO(logger_, "Hardware deactivated and serial port closed.");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DiffDriveHardware::read(
    const rclcpp::Time & /*time*/,
    const rclcpp::Duration & period)
{
    if (!motor_driver_.is_connected())
    {
        RCLCPP_ERROR(logger_, "Motor driver is not connected.");
        return hardware_interface::return_type::ERROR;
    }

    const double period_s = period.seconds();
    if (period_s > 0.0 && std::isfinite(period_s))
    {
        encoder_elapsed_s_ += period_s;
    }

    MotorDriver::Encoders encoders{};
    if (!motor_driver_.read_encoder_values(encoders))
    {
        ++consecutive_read_failures_;
        if (consecutive_read_failures_ >= kMaxConsecutiveReadFailures)
        {
            RCLCPP_ERROR(
                logger_,
                "Encoder communication failed %d consecutive times.",
                consecutive_read_failures_);
            return hardware_interface::return_type::ERROR;
        }
        return hardware_interface::return_type::OK;
    }

    consecutive_read_failures_ = 0;

    if (!encoder_initialized_)
    {
        previous_left_encoder_raw_ = encoders[0];
        previous_right_encoder_raw_ = encoders[1];
        left_wheel_.enc_ = 0;
        right_wheel_.enc_ = 0;
        left_wheel_.pos_ = 0.0;
        right_wheel_.pos_ = 0.0;
        left_wheel_.vel_ = 0.0;
        right_wheel_.vel_ = 0.0;
        encoder_initialized_ = true;
        encoder_elapsed_s_ = 0.0;
        return hardware_interface::return_type::OK;
    }

    const auto encoder_delta = [](int32_t current, int32_t previous) -> int64_t
    {
        constexpr int64_t COUNTER_RANGE = 4294967296LL;
        constexpr int64_t HALF_RANGE = 2147483648LL;

        int64_t delta =
            static_cast<int64_t>(current) - static_cast<int64_t>(previous);
        if (delta > HALF_RANGE)
        {
            delta -= COUNTER_RANGE;
        }
        else if (delta < -HALF_RANGE)
        {
            delta += COUNTER_RANGE;
        }
        return delta;
    };

    const int64_t left_delta =
        encoder_delta(encoders[0], previous_left_encoder_raw_);
    const int64_t right_delta =
        encoder_delta(encoders[1], previous_right_encoder_raw_);

    previous_left_encoder_raw_ = encoders[0];
    previous_right_encoder_raw_ = encoders[1];

    left_wheel_.enc_ += left_delta * config_.left_encoder_sign;
    right_wheel_.enc_ += right_delta * config_.right_encoder_sign;

    const double previous_left_position = left_wheel_.pos_;
    const double previous_right_position = right_wheel_.pos_;

    left_wheel_.pos_ = left_wheel_.angle();
    right_wheel_.pos_ = right_wheel_.angle();

    if (encoder_elapsed_s_ > 0.0 && std::isfinite(encoder_elapsed_s_))
    {
        left_wheel_.vel_ =
            (left_wheel_.pos_ - previous_left_position) / encoder_elapsed_s_;
        right_wheel_.vel_ =
            (right_wheel_.pos_ - previous_right_position) / encoder_elapsed_s_;
    }

    encoder_elapsed_s_ = 0.0;
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type DiffDriveHardware::write(
    const rclcpp::Time & /*time*/,
    const rclcpp::Duration & /*period*/)
{
    if (!motor_driver_.is_connected())
    {
        RCLCPP_ERROR(logger_, "Motor driver is not connected.");
        return hardware_interface::return_type::ERROR;
    }

    const auto to_ticks_per_frame =
        [this](double command_rad_s, const Wheel & wheel) -> int
    {
        if (!std::isfinite(command_rad_s) || wheel.rads_per_tick_ <= 0.0)
        {
            return 0;
        }

        const double raw =
            command_rad_s / wheel.rads_per_tick_ / config_.pid_rate_hz;
        const double limited = std::clamp(
            raw,
            -static_cast<double>(config_.max_ticks_per_frame),
            static_cast<double>(config_.max_ticks_per_frame));
        return static_cast<int>(std::lround(limited));
    };

    const int left_target = to_ticks_per_frame(left_wheel_.cmd_, left_wheel_);
    const int right_target = to_ticks_per_frame(right_wheel_.cmd_, right_wheel_);

    if (!motor_driver_.set_motor_values(left_target, right_target))
    {
        RCLCPP_ERROR(logger_, "Motor command acknowledgement failed.");
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

}  // namespace autonomous_hardware

PLUGINLIB_EXPORT_CLASS(
    autonomous_hardware::DiffDriveHardware,
    hardware_interface::SystemInterface)