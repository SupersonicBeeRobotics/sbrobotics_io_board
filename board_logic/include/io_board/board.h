#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "io_board/config.h"
#include "io_board/motor.h"

namespace io_board {

struct BoardInputs {
  std::array<PulseInput, kMotorCount> motors{};
};

struct BoardOutputs {
  std::array<DriveSignals, kMotorCount> motors{};
  bool horn{false};
  bool lights{false};
};

// The whole IO board: four motors, horn and lights. It knows nothing about CAN,
// pins or Gazebo. The caller passes the time in microseconds, which may
// overflow, and calls Update about 100 times per second. Not safe to call from
// an interrupt.
class Board {
 public:
  // The motors only work together: a robot with one dead wheel would turn.
  bool Enable(uint32_t now_us);
  void Disable();
  void ResetFaults();

  bool SetTarget(std::size_t motor, float speed, uint32_t now_us);
  // Speed control of all motors, see SpeedController.
  void SetGains(float proportional, float integral);
  // Must be repeated like a speed, so the horn cannot get stuck.
  void SetHorn(bool on, uint32_t now_us);
  // Stay as they are when the connection is lost.
  void SetLights(bool on) { lights_ = on; }

  BoardOutputs Update(const BoardInputs& inputs, uint32_t now_us);

  const Motor& motor(std::size_t index) const { return motors_[index]; }

 private:
  std::array<Motor, kMotorCount> motors_{};
  bool horn_{false};
  bool lights_{false};
  uint32_t last_horn_us_{0};
  bool updated_before_{false};
  uint32_t last_update_us_{0};
};

}  // namespace io_board
