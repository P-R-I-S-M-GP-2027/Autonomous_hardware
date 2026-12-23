#pragma once
#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace autonomous_hardware
{
class MotorDriver
{
public:
    using Encoders = std::array<int32_t, 2>;
    ~MotorDriver();
    bool setup(const std::string & device);
    bool is_connected() const { return fd_ >= 0; }
    bool set_motor_values(int left, int right);
    bool read_encoder_values(Encoders & values);

private:
    void close_device();
    bool send(int left, int right);
    int fd_{-1};
    std::mutex mutex_;
    std::thread watchdog_;
    bool running_{false};
    bool moving_{false};
    std::chrono::steady_clock::time_point last_command_;
};
}
