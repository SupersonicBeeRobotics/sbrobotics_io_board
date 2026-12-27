#include "io_board/speed_controller.h"

#include <algorithm>

namespace io_board {

void SpeedController::SetGains(float proportional, float integral) {
  proportional_gain_ = proportional;
  integral_gain_ = integral;
}

float SpeedController::Update(float setpoint, float speed, float dt) {
  const float error = setpoint - speed;
  const float base = setpoint / kMaxSpeed + proportional_gain_ * error;
  const float integral = integral_ + integral_gain_ * error * dt;
  const float duty = base + integral;

  // Anti-windup: do not integrate further into the output limit.
  const bool pushes_into_limit =
      (duty > 1.0F && error > 0.0F) || (duty < 0.0F && error < 0.0F);
  if (!pushes_into_limit) integral_ = integral;

  return std::clamp(base + integral_, 0.0F, 1.0F);
}

}  // namespace io_board
