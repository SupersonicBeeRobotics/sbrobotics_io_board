// Settings of the board logic. Speeds are wheel speeds in rad/s: the wheel
// radius is only known to ROS.
#pragma once

#include <cstddef>
#include <cstdint>

namespace io_board {

inline constexpr std::size_t kMotorCount = 4;

// SC output of the ZS-X11H, both edges counted.
inline constexpr float kEdgesPerTurn = 90.0F;
inline constexpr float kRadiansPerEdge = 2.0F * 3.14159265F / kEdgesPerTurn;

// 4.4 m/s at 29.4 V, measured with a radius of 0.085 m.
inline constexpr float kMaxSpeed = 4.4F / 0.085F;
// Slower targets count as zero: below 0.28 rad/s the edges come too rarely to
// tell a slow wheel from a standing one (kStandstillUs).
inline constexpr float kMinSpeed = 0.35F;
inline constexpr float kAcceleration = 50.0F;  // rad/s^2, about 4 m/s^2
// The direction only changes below this speed.
inline constexpr float kReverseSpeed = 0.5F;

// Duty cycle (0 to 1) per rad/s of error. Tune on the hardware, the gains can
// be changed over CANopen while the board runs.
inline constexpr float kProportionalGain = 0.01F;
inline constexpr float kIntegralGain = 0.045F;

inline constexpr uint32_t kCommandTimeoutUs = 150'000;
// Without an edge for this long, the wheel counts as standing.
inline constexpr uint32_t kStandstillUs = 250'000;
// A driven wheel without any edge for this long is a fault.
inline constexpr uint32_t kNoPulsesUs = 2'000'000;

}  // namespace io_board
