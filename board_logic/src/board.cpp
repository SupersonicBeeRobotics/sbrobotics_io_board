#include "io_board/board.h"

#include <algorithm>

namespace io_board {
namespace {
// A late control step must not cause a jump.
constexpr uint32_t kMaxStepUs = 50'000;
constexpr float kSecondsPerMicro = 1e-6F;
}  // namespace

bool Board::Enable(uint32_t now_us) {
  const bool has_fault = std::any_of(
      motors_.begin(), motors_.end(),
      [](const Motor& motor) { return motor.state() == MotorState::kFault; });
  if (has_fault) return false;
  for (Motor& motor : motors_) motor.Enable(now_us);
  return true;
}

void Board::Disable() {
  for (Motor& motor : motors_) motor.Disable();
}

void Board::ResetFaults() {
  for (Motor& motor : motors_) motor.ResetFault();
}

bool Board::SetTarget(std::size_t motor, float speed, uint32_t now_us) {
  return motor < motors_.size() && motors_[motor].SetTarget(speed, now_us);
}

void Board::SetGains(float proportional, float integral) {
  for (Motor& motor : motors_) motor.SetGains(proportional, integral);
}

void Board::SetHorn(bool on, uint32_t now_us) {
  horn_ = on;
  last_horn_us_ = now_us;
}

BoardOutputs Board::Update(const BoardInputs& inputs, uint32_t now_us) {
  const uint32_t step_us =
      updated_before_ ? std::min(now_us - last_update_us_, kMaxStepUs) : 0;
  updated_before_ = true;
  last_update_us_ = now_us;
  const float dt = static_cast<float>(step_us) * kSecondsPerMicro;

  BoardOutputs outputs;
  bool fault = false;
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    outputs.motors[i] = motors_[i].Update(inputs.motors[i], now_us, dt);
    fault = fault || motors_[i].state() == MotorState::kFault;
  }
  if (fault) {
    for (std::size_t i = 0; i < motors_.size(); ++i) {
      motors_[i].Trip(Fault::kOtherMotor);
      outputs.motors[i].pwm = 0;
      outputs.motors[i].brake = true;
      outputs.motors[i].run = false;
    }
  }

  if (now_us - last_horn_us_ >= kCommandTimeoutUs) horn_ = false;
  outputs.horn = horn_;
  outputs.lights = lights_;
  return outputs;
}

}  // namespace io_board
