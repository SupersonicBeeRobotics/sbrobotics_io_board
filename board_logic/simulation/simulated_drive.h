// A ZS-X11H drive with its wheel, for tests and the simulated IO board.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "io_board/config.h"
#include "io_board/motor.h"

namespace io_board {

// Speed that the real drive reaches with this duty cycle, without load.
// Measured on Comb at 29.4 V. The board does not know this curve.
inline float SpeedForDuty(float duty) {
  struct Point {
    float speed;  // m/s, with a wheel radius of 0.085 m
    float pwm;    // 0 to 255
  };
  constexpr std::array<Point, 19> kMeasured{{
      {0.00F, 0.0F},   {0.05F, 1.0F},   {0.17F, 5.0F},   {0.28F, 10.0F},
      {0.51F, 20.0F},  {0.68F, 30.0F},  {1.00F, 50.0F},  {1.48F, 70.0F},
      {1.89F, 90.0F},  {2.17F, 105.0F}, {2.40F, 120.0F}, {2.67F, 135.0F},
      {2.92F, 150.0F}, {3.10F, 165.0F}, {3.38F, 180.0F}, {3.79F, 205.0F},
      {4.00F, 220.0F}, {4.17F, 235.0F}, {4.40F, 255.0F},
  }};
  constexpr float kRadius = 0.085F;
  const float pwm = duty * 255.0F;
  for (std::size_t i = 1; i < kMeasured.size(); ++i) {
    const Point& low = kMeasured[i - 1];
    const Point& high = kMeasured[i];
    if (pwm <= high.pwm) {
      const float part = (pwm - low.pwm) / (high.pwm - low.pwm);
      return (low.speed + part * (high.speed - low.speed)) / kRadius;
    }
  }
  return kMeasured.back().speed / kRadius;
}

// SC output: turns wheel motion into speed pulses.
class SimulatedPulses {
 public:
  void Move(float angle, uint32_t now_us, uint32_t step_us) {
    const float distance = std::fabs(angle);
    angle_ += distance;
    while (angle_ >= kRadiansPerEdge) {
      angle_ -= kRadiansPerEdge;
      ++pulses_.edge_count;
      // The edge came before the end of the step.
      pulses_.last_edge_us =
          now_us - static_cast<uint32_t>(static_cast<float>(step_us) *
                                         std::fmin(angle_ / distance, 1.0F));
    }
  }

  void set_pulses(const PulseInput& pulses) { pulses_ = pulses; }
  const PulseInput& pulses() const { return pulses_; }

 private:
  float angle_{0.0F};  // since the last edge
  PulseInput pulses_{0, 0};
};

// Motor and drive electronics.
class SimulatedMotor {
 public:
  // load below 1 makes the wheel slower than the measured curve.
  explicit SimulatedMotor(float load = 1.0F) : load_(load) {}

  // Returns the speed in rad/s that the motor gives the wheel.
  float Update(const DriveSignals& signals, uint32_t step_us) {
    const bool driven = signals.run && !signals.brake;
    const float target = driven ? load_ * SpeedForDuty(signals.pwm / 255.0F) *
                                      (signals.forward ? 1.0F : -1.0F)
                                : 0.0F;
    const float time_constant_us = signals.brake ? 50e3F : 200e3F;
    speed_ += (target - speed_) *
              std::fmin(static_cast<float>(step_us) / time_constant_us, 1.0F);
    return speed_;
  }

 private:
  float load_;
  float speed_{0.0F};
};

// Drive and wheel together, without Gazebo.
class SimulatedDrive {
 public:
  explicit SimulatedDrive(float load = 1.0F) : motor_(load) {}

  void Update(const DriveSignals& signals, uint32_t now_us, uint32_t step_us) {
    speed_ = motor_.Update(signals, step_us);
    if (blocked_) speed_ = 0.0F;
    pulses_.Move(speed_ * static_cast<float>(step_us) * 1e-6F, now_us, step_us);
  }

  void set_blocked(bool blocked) { blocked_ = blocked; }
  void set_pulses(const PulseInput& pulses) { pulses_.set_pulses(pulses); }
  const PulseInput& pulses() const { return pulses_.pulses(); }
  float speed() const { return speed_; }

 private:
  SimulatedMotor motor_;
  SimulatedPulses pulses_;
  bool blocked_{false};
  float speed_{0.0F};  // rad/s, the true speed
};

}  // namespace io_board
