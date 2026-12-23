#include "autonomous_hardware/motor_driver.hpp"
#include <gtest/gtest.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <atomic>
#include <cstdarg>
#include <vector>

namespace {
using Bytes = std::vector<uint8_t>;
std::vector<Bytes> writes;
std::mutex bus;
std::atomic<bool> fail_write{false};
std::atomic<bool> fail_read{false};
constexpr int fake_fd = 12345;
}

extern "C" int __wrap_open(const char * path, int, ...)
{
    EXPECT_STREQ(path, "/test/i2c");
    return fake_fd;
}

extern "C" int __wrap_close(int fd)
{
    EXPECT_EQ(fd, fake_fd);
    return 0;
}

extern "C" ssize_t __wrap_write(int fd, const void * data, size_t len)
{
    EXPECT_EQ(fd, fake_fd);
    std::lock_guard<std::mutex> lock(bus);
    const auto * bytes = static_cast<const uint8_t *>(data);
    writes.emplace_back(bytes, bytes + len);
    if (fail_write.exchange(false)) return -1;
    return len;
}

extern "C" int __wrap_ioctl(int fd, unsigned long op, ...)
{
    EXPECT_EQ(fd, fake_fd);
    va_list args;
    va_start(args, op);
    if (op == I2C_SLAVE) {
        EXPECT_EQ(va_arg(args, int), 0x34);
        va_end(args);
        return 0;
    }
    EXPECT_EQ(op, I2C_RDWR);
    auto * request = va_arg(args, i2c_rdwr_ioctl_data *);
    va_end(args);
    if (fail_read.exchange(false)) return -1;
    EXPECT_EQ(request->nmsgs, 2u);
    auto * msgs = request->msgs;
    EXPECT_EQ(msgs[0].addr, 0x34);
    EXPECT_EQ(msgs[0].buf[0], 0x3c);
    EXPECT_EQ(msgs[1].flags, I2C_M_RD);
    EXPECT_EQ(msgs[1].len, 16);
    const Bytes counts{0x34, 0x12, 0, 0, 0xfe, 0xff, 0xff, 0xff};
    std::copy(counts.begin(), counts.end(), msgs[1].buf);
    return 2;
}

TEST(MotorDriver, HiwonderProtocolAndStops)
{
    using namespace std::chrono_literals;
    const Bytes stop{0x33, 0, 0, 0, 0};
    {
        autonomous_hardware::MotorDriver driver;
        ASSERT_TRUE(driver.setup("/test/i2c"));
        ASSERT_EQ(writes.size(), 3u);
        EXPECT_EQ(writes[0], Bytes({0x14, 3}));
        EXPECT_EQ(writes[1], Bytes({0x15, 0}));
        EXPECT_EQ(writes[2], stop);
        autonomous_hardware::MotorDriver::Encoders counts{};
        fail_read = true;
        EXPECT_FALSE(driver.read_encoder_values(counts));
        ASSERT_TRUE(driver.read_encoder_values(counts));
        EXPECT_EQ(counts[0], 0x1234);
        EXPECT_EQ(counts[1], -2);
        fail_write = true;
        EXPECT_FALSE(driver.set_motor_values(1, 2));
        EXPECT_EQ(writes.back(), stop);
        ASSERT_TRUE(driver.set_motor_values(-6, 5));
        std::this_thread::sleep_for(1250ms);
        {
            std::lock_guard<std::mutex> lock(bus);
            EXPECT_EQ(writes[5], Bytes({0x33, 250, 5, 0, 0}));
            EXPECT_EQ(writes.back(), stop);
        }
        ASSERT_TRUE(driver.set_motor_values(1, 1));
    }
    EXPECT_EQ(writes.back(), stop);
}
