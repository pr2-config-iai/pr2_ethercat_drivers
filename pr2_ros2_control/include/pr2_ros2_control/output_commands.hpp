// What Pr2EthercatSystem writes to ethercat_hardware's digital outputs and projector (the camera
// triggers and the texture projector), apart from the component so that it can be tested.
#ifndef PR2_ROS2_CONTROL__OUTPUT_COMMANDS_HPP_
#define PR2_ROS2_CONTROL__OUTPUT_COMMANDS_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <pr2_hardware_interface/hardware_interface.h>

namespace pr2_ros2_control
{

// Non-finite values (nothing commanded yet) keep the output as it is.
inline void applyDigitalOut(pr2_hardware_interface::DigitalOut &out, double value)
{
  if (std::isfinite(value))
  {
    out.command_.data_ = static_cast<uint8_t>(std::lround(std::clamp(value, 0.0, 255.0)));
  }
}

// The current is limited to [0, the board's and LED's limit] by WG021::packCommand. A projector is
// only enabled when all three values are there.
inline void applyProjector(pr2_hardware_interface::Projector &projector, double enable, double current,
                           double pulse_replicator)
{
  if (!std::isfinite(enable) || !std::isfinite(current) || !std::isfinite(pulse_replicator))
  {
    return;
  }
  projector.command_.enable_ = enable >= 0.5;
  projector.command_.current_ = current;
  projector.command_.pulse_replicator_ = pulse_replicator >= 0.5;
}

// ROS 1's ProjectorController::stopping()
inline void stopProjector(pr2_hardware_interface::Projector &projector)
{
  projector.command_.enable_ = false;
  projector.command_.pulse_replicator_ = true;
  projector.command_.current_ = 0;
}

}  // namespace pr2_ros2_control

#endif  // PR2_ROS2_CONTROL__OUTPUT_COMMANDS_HPP_
