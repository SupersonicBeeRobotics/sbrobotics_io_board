#include "io_board/motor.h"

#include <algorithm>
#include <cmath>

#include "io_board/config.h"

namespace io_board {
namespace {
constexpr float kMaxPwm = 255.0F;
}  // namespace

bool Motor::Enable(uint32_t now_us) {
  if (state_ == MotorState::kFault) return false;
  if (state_ == MotorState::kEnabled) return true;
  state_ = MotorState::kEnabled;
  target_ = 0.0F;
  last_command_us_ = now_us;
  last_pulse_us_ = now_us;
  return true;
}

void Motor::Disable() {
  if (state_ == MotorState::kEnabled) state_ = MotorState::kDisabled;
}

void Motor::ResetFault() {
  if (state_ != MotorState::kFault) return;
  state_ = MotorState::kDisabled;
  fault_ = Fault::kNone;
}

void Motor::Trip(Fault fault) {
  if (state_ == MotorState::kFault) return;
  state_ = MotorState::kFault;
  fault_ = fault;
}

bool Motor::SetTarget(float speed, uint32_t now_us) {
  if (state_ != MotorState::kEnabled || !std::isfinite(speed)) return false;
  target_ = std::fabs(speed) < kMinSpeed
                ? 0.0F
                : std::clamp(speed, -kMaxSpeed, kMaxSpeed);
  last_command_us_ = now_us;
  return true;
}

DriveSignals Motor::Update(const PulseInput& input, uint32_t now_us, float dt) {
  meter_.Update(input, now_us, forward_);
  if (state_ == MotorState::kEnabled) {
    UpdateSetpoint(dt);
    CheckFaults(now_us);
  }

  DriveSignals signals;
  if (state_ != MotorState::kEnabled) {
    setpoint_ = 0.0F;
    controller_.Reset();
    signals.forward = forward_;
    return signals;  // drive off, brake on
  }

  signals.forward = forward_;
  signals.run = true;
  signals.brake = setpoint_ == 0.0F;
  if (signals.brake) {
    controller_.Reset();
  } else {
    const float duty =
        controller_.Update(std::fabs(setpoint_), meter_.speed(), dt);
    signals.pwm = static_cast<uint8_t>(std::lround(duty * kMaxPwm));
  }
  return signals;
}

void Motor::UpdateSetpoint(float dt) {
  const float step = kAcceleration * dt;
  setpoint_ += std::clamp(target_ - setpoint_, -step, step);

  const bool wants_other_direction =
      setpoint_ != 0.0F && (setpoint_ > 0.0F) != forward_;
  if (!wants_other_direction) return;
  if (meter_.speed() < kReverseSpeed) {
    forward_ = !forward_;
  } else {
    setpoint_ = 0.0F;  // brake first
  }
}

void Motor::CheckFaults(uint32_t now_us) {
  if (now_us - last_command_us_ >= kCommandTimeoutUs) {
    Trip(Fault::kCommandTimeout);
    return;
  }
  if (setpoint_ == 0.0F || meter_.speed() > 0.0F) {
    last_pulse_us_ = now_us;
  } else if (now_us - last_pulse_us_ >= kNoPulsesUs) {
    Trip(Fault::kNoPulses);
  }
}

}  // namespace io_board
