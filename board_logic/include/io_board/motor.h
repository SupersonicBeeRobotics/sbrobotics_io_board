#pragma once

#include <cstdint>

#include "io_board/pulse_meter.h"
#include "io_board/speed_controller.h"

namespace io_board {

// Signals to one ZS-X11H drive. True is a high pin.
struct DriveSignals {
  uint8_t pwm{0};
  bool forward{true};  // DIR: high is forward
  bool brake{true};    // BRAKE: high brakes
  bool run{false};     // STOP: low switches the drive off
};

enum class MotorState : uint8_t { kDisabled, kEnabled, kFault };
enum class Fault : uint8_t { kNone, kCommandTimeout, kNoPulses, kOtherMotor };

// One wheel: ramp, safe reversal, speed control and faults.
class Motor {
 public:
  // Starts with target zero. Refused while a fault is latched.
  bool Enable(uint32_t now_us);
  void Disable();
  // Leaves the motor disabled: it never starts again by itself.
  void ResetFault();
  // Stops the motor until ResetFault. The first fault is kept.
  void Trip(Fault fault);

  // Wheel speed in rad/s, limited to the maximum. Returns false when it is
  // not a number or the motor is not enabled. Must be repeated within
  // kCommandTimeoutUs.
  bool SetTarget(float speed, uint32_t now_us);

  void SetGains(float proportional, float integral) {
    controller_.SetGains(proportional, integral);
  }

  // One control step. dt is in seconds.
  DriveSignals Update(const PulseInput& input, uint32_t now_us, float dt);

  MotorState state() const { return state_; }
  Fault fault() const { return fault_; }
  // rad/s, negative is backwards.
  float speed() const { return forward_ ? meter_.speed() : -meter_.speed(); }
  int32_t position() const { return meter_.position(); }

 private:
  void UpdateSetpoint(float dt);
  void CheckFaults(uint32_t now_us);

  MotorState state_{MotorState::kDisabled};
  Fault fault_{Fault::kNone};
  bool forward_{true};
  float target_{0.0F};
  float setpoint_{0.0F};  // target_ after the ramp
  uint32_t last_command_us_{0};
  uint32_t last_pulse_us_{0};
  PulseMeter meter_;
  SpeedController controller_;
};

}  // namespace io_board
