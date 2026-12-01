#ifndef PCA9685_HARDWARE_INTERFACE__PWM_TICKS_HPP_
#define PCA9685_HARDWARE_INTERFACE__PWM_TICKS_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace PiPCA9685
{

// Pulse width (ms) to the nearest PCA9685 off-count. One step is 4.88 us at
// 50 Hz, about 0.13 m/s of car speed. The last count is 4095: 4096 is the
// chip's full-off bit, not a longer pulse.
inline std::uint16_t pwm_ticks(double ms, double frequency_hz)
{
  const double ticks = std::round(ms * 4096.0 * frequency_hz / 1000.0);
  return static_cast<std::uint16_t>(std::clamp(ticks, 0.0, 4095.0));
}

}  // namespace PiPCA9685

#endif  // PCA9685_HARDWARE_INTERFACE__PWM_TICKS_HPP_
