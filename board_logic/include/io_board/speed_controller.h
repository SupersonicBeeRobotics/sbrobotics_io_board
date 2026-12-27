#pragma once

#include "io_board/config.h"

namespace io_board {

// PI control of the wheel speed. It starts from a straight line, full duty for
// full speed, and PI corrects the difference to the real motor, battery and
// load. Works with absolute speeds.
class SpeedController {
 public:
  // Returns the duty cycle, 0 to 1. dt is in seconds.
  float Update(float setpoint, float speed, float dt);
  void Reset() { integral_ = 0.0F; }
  void SetGains(float proportional, float integral);

 private:
  float proportional_gain_{kProportionalGain};
  float integral_gain_{kIntegralGain};
  float integral_{0.0F};
};

}  // namespace io_board
