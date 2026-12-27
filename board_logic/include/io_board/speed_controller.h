#pragma once

namespace io_board {

// Duty cycle (0 to 1) that gives about this speed (rad/s, not negative),
// interpolated from measurements on the real wheel.
float DutyForSpeed(float speed);

// Speed that this duty cycle gives. The inverse of DutyForSpeed.
float SpeedForDuty(float duty);

// PI control of the wheel speed. The measured table gives the starting value,
// PI corrects the rest. Works with absolute speeds.
class SpeedController {
 public:
  // Returns the duty cycle, 0 to 1. dt is in seconds.
  float Update(float setpoint, float speed, float dt);
  void Reset() { integral_ = 0.0F; }

 private:
  float integral_{0.0F};
};

}  // namespace io_board
