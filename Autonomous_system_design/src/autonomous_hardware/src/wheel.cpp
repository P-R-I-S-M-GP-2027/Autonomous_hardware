#include "autonomous_hardware/wheel.hpp"

#include <stdexcept>

namespace autonomous_hardware
{

void Wheel::setup(const std::string & wheel_name, int ticks_per_rev)
{
    if (ticks_per_rev <= 0)
    {
        throw std::invalid_argument(
            "Encoder ticks per revolution must be positive.");
    }

    name_ = wheel_name;
    constexpr double PI = 3.14159265358979323846;
    rads_per_tick_ = (2.0 * PI) / static_cast<double>(ticks_per_rev);
}

double Wheel::angle() const
{
    return static_cast<double>(enc_) * rads_per_tick_;
}

}  // namespace autonomous_hardware