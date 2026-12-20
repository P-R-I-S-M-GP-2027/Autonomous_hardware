#pragma once

#include <array>
#include <cstdint>
#include <string>

#include <libserial/SerialPort.h>

namespace autonomous_hardware
{

class MotorDriver
{
public:
    // Encoder readings: [0] = left wheel, [1] = right wheel
    using Encoders = std::array<int32_t, 2>;

    MotorDriver() = default;
    ~MotorDriver();

    bool setup(
        const std::string & serial_device,
        int32_t baud_rate,
        int32_t timeout_ms,
        bool require_handshake = true);

    void send_empty_msg();

    bool read_encoder_values(Encoders & encoders);

    bool set_motor_values(int left_value, int right_value);

    void set_pid_values(float kp, float kd, float ki, float ko);

    bool is_connected() const;

    std::string send_msg(const std::string & message);

    void write_msg(const std::string & message);

    void close();

private:
    LibSerial::SerialPort serial_port_;
    int32_t timeout_ms_{100};
};

}  // namespace autonomous_hardware