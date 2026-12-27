// A ZS-X11H drive with its wheel, for tests and the simulated IO board.
#pragma once

#include <cmath>
#include <cstdint>

#include "io_board/config.h"
#include "io_board/motor.h"
#include "io_board/speed_controller.h"

namespace io_board {

class SimulatedDrive {
 public:
  // load below 1 makes the wheel slower than the measured table.
  explicit SimulatedDrive(float load = 1.0F) : load_(load) {}

  void Update(const DriveSignals& signals, uint32_t now_us, uint32_t step_us) {
    const float dt = static_cast<float>(step_us) * 1e-6F;
    const bool driven = signals.run && !signals.brake;
    const float target = driven ? load_ * SpeedForDuty(signals.pwm / 255.0F) *
                                      (signals.forward ? 1.0F : -1.0F)
                                : 0.0F;
    const float time_constant = signals.brake ? 0.05F : 0.2F;
    speed_ += (target - speed_) * std::fmin(dt / time_constant, 1.0F);
    if (blocked_) speed_ = 0.0F;

    angle_ += std::fabs(speed_) * dt;
    while (angle_ >= kRadiansPerEdge) {
      angle_ -= kRadiansPerEdge;
      ++pulses_.edge_count;
      pulses_.last_edge_us = now_us;
    }
  }

  void set_blocked(bool blocked) { blocked_ = blocked; }
  void set_pulses(const PulseInput& pulses) { pulses_ = pulses; }
  const PulseInput& pulses() const { return pulses_; }
  float speed() const { return speed_; }

 private:
  float load_;
  bool blocked_{false};
  float speed_{0.0F};  // rad/s, the true speed
  float angle_{0.0F};  // since the last edge
  PulseInput pulses_{0, 0};
};

}  // namespace io_board
