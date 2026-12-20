#pragma once

#include <cstdint>
#include <string>

namespace autonomous_hardware
{

class Wheel
{
public:
    Wheel() = default;

    void setup(const std::string & wheel_name, int ticks_per_rev);

    double angle() const;

    std::string name_;
    int64_t enc_ = 0;
    double cmd_ = 0.0;
    double pos_ = 0.0;
    double vel_ = 0.0;
    double eff_ = 0.0;
    double vel_set_pt_ = 0.0;
    double rads_per_tick_ = 0.0;
};

}  // namespace autonomous_hardware