#include "io_board/speed_controller.h"

#include <algorithm>
#include <array>
#include <cstddef>

#include "io_board/config.h"

namespace io_board {
namespace {

struct Point {
  float speed;  // m/s, with the radius of 0.085 m used for the measurement
  float pwm;    // 0 to 255
};

constexpr std::array<Point, 19> kTable{{
    {0.00F, 0.0F},   {0.05F, 1.0F},   {0.17F, 5.0F},   {0.28F, 10.0F},
    {0.51F, 20.0F},  {0.68F, 30.0F},  {1.00F, 50.0F},  {1.48F, 70.0F},
    {1.89F, 90.0F},  {2.17F, 105.0F}, {2.40F, 120.0F}, {2.67F, 135.0F},
    {2.92F, 150.0F}, {3.10F, 165.0F}, {3.38F, 180.0F}, {3.79F, 205.0F},
    {4.00F, 220.0F}, {4.17F, 235.0F}, {4.40F, 255.0F},
}};
constexpr float kTableRadius = 0.085F;
constexpr float kMaxPwm = 255.0F;

float Interpolate(float x, float Point::* from, float Point::* to) {
  if (x <= kTable.front().*from) return kTable.front().*to;
  for (std::size_t i = 1; i < kTable.size(); ++i) {
    const Point& low = kTable[i - 1];
    const Point& high = kTable[i];
    if (x <= high.*from) {
      const float part = (x - low.*from) / (high.*from - low.*from);
      return low.*to + part * (high.*to - low.*to);
    }
  }
  return kTable.back().*to;
}

}  // namespace

float DutyForSpeed(float speed) {
  return Interpolate(speed * kTableRadius, &Point::speed, &Point::pwm) /
         kMaxPwm;
}

float SpeedForDuty(float duty) {
  return Interpolate(duty * kMaxPwm, &Point::pwm, &Point::speed) / kTableRadius;
}

float SpeedController::Update(float setpoint, float speed, float dt) {
  const float error = setpoint - speed;
  const float base = DutyForSpeed(setpoint) + kProportionalGain * error;
  const float integral = integral_ + kIntegralGain * error * dt;
  const float duty = base + integral;

  // Anti-windup: do not integrate further into the output limit.
  const bool pushes_into_limit =
      (duty > 1.0F && error > 0.0F) || (duty < 0.0F && error < 0.0F);
  if (!pushes_into_limit) integral_ = integral;

  return std::clamp(base + integral_, 0.0F, 1.0F);
}

}  // namespace io_board
