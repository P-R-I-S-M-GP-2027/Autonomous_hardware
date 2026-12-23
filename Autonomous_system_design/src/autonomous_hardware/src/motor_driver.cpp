#include "autonomous_hardware/motor_driver.hpp"
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace autonomous_hardware
{
using namespace std::chrono_literals;
constexpr uint16_t address = 0x34;

MotorDriver::~MotorDriver() { close_device(); }

void MotorDriver::close_device()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        running_ = false;
        if (fd_ >= 0) {
            send(0, 0);
            ::close(fd_);
            fd_ = -1;
        }
    }
    if (watchdog_.joinable()) watchdog_.join();
}

bool MotorDriver::setup(const std::string & device)
{
    close_device();
    fd_ = ::open(device.c_str(), O_RDWR | O_CLOEXEC);
    if (fd_ < 0) return false;
    if (ioctl(fd_, I2C_SLAVE, address) < 0) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    // JGB37 motor type and normal encoder polarity.
    const uint8_t settings[][2] = {{0x14, 3}, {0x15, 0}};
    for (const auto & setting : settings) {
        if (::write(fd_, setting, 2) != 2) {
            close_device();
            return false;
        }
        std::this_thread::sleep_for(5ms);
    }
    if (!set_motor_values(0, 0)) {
        close_device();
        return false;
    }
    running_ = true;
    watchdog_ = std::thread([this] {
        while (true) {
            std::this_thread::sleep_for(50ms);
            std::lock_guard<std::mutex> lock(mutex_);
            if (!running_) return;
            if (moving_ && std::chrono::steady_clock::now() - last_command_ >= 1s) {
                if (send(0, 0)) moving_ = false;
            }
        }
    });
    return true;
}

bool MotorDriver::send(int left, int right)
{
    const uint8_t data[] = {0x33, static_cast<uint8_t>(left),
                            static_cast<uint8_t>(right), 0, 0};
    return ::write(fd_, data, sizeof(data)) == sizeof(data);
}

bool MotorDriver::set_motor_values(int left, int right)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!send(left, right)) {
        moving_ = !send(0, 0);
        return false;
    }
    moving_ = left || right;
    last_command_ = std::chrono::steady_clock::now();
    return true;
}

bool MotorDriver::read_encoder_values(Encoders & values)
{
    uint8_t reg = 0x3c;
    uint8_t data[16]{};
    i2c_msg messages[] = {{address, 0, 1, &reg}, {address, I2C_M_RD, 16, data}};
    i2c_rdwr_ioctl_data request{messages, 2};
    std::lock_guard<std::mutex> lock(mutex_);
    if (ioctl(fd_, I2C_RDWR, &request) != 2) return false;
    for (size_t i = 0; i < values.size(); ++i) {
        uint32_t count = 0;
        for (unsigned j = 0; j < 4; ++j)
            count |= static_cast<uint32_t>(data[4*i+j]) << (8*j);
        values[i] = static_cast<int32_t>(count);
    }
    return true;
}
}
