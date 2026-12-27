#include "can_board.h"

#include <algorithm>
#include <cmath>

#include "OD.h"

namespace io_board {
namespace {

constexpr uint16_t kControlword = 0x6040;
constexpr uint16_t kStatusword = 0x6041;
constexpr uint16_t kErrorCode = 0x603F;
constexpr uint16_t kPosition = 0x6064;
constexpr uint16_t kVelocity = 0x606C;
constexpr uint16_t kTargetVelocity = 0x60FF;
constexpr uint16_t kDigitalOutputs = 0x6200;
constexpr uint16_t kSpeedControl = 0x2001;
constexpr uint16_t kMotorOffset = 0x800;

constexpr uint8_t kHornBit = 0x01;
constexpr uint8_t kLightsBit = 0x02;
constexpr uint16_t kFaultResetBit = 0x80;

// Speeds on the bus are in 0.001 rad/s.
constexpr float kSpeedUnit = 0.001F;

constexpr uint16_t kFirstHeartbeatMs = 100;
constexpr uint16_t kSdoTimeoutMs = 1000;

OD_entry_t* Find(uint16_t index, std::size_t motor = 0) {
  return OD_find(OD, static_cast<uint16_t>(index + motor * kMotorOffset));
}

uint16_t StatusCode(DriveState state) {
  constexpr uint16_t kRemote = 0x0200;
  switch (state) {
    case DriveState::kSwitchOnDisabled:
      return kRemote | 0x40;
    case DriveState::kReadyToSwitchOn:
      return kRemote | 0x21;
    case DriveState::kSwitchedOn:
      return kRemote | 0x23;
    case DriveState::kEnabled:
      return kRemote | 0x27;
    case DriveState::kFault:
      break;
  }
  return kRemote | 0x08;
}

uint16_t FaultCode(Fault fault) {
  switch (fault) {
    case Fault::kNone:
      return 0;
    case Fault::kCommandTimeout:
      return 0x8100;  // communication
    case Fault::kNoPulses:
      return 0x7305;  // speed sensor
    case Fault::kOtherMotor:
      break;
  }
  return 0xFF01;
}

DriveState NextState(DriveState state, uint16_t controlword) {
  switch (controlword & 0x0F) {
    case 0x06:
      return DriveState::kReadyToSwitchOn;
    case 0x07:
      return state == DriveState::kSwitchOnDisabled ? state
                                                    : DriveState::kSwitchedOn;
    case 0x0F:
      return state == DriveState::kSwitchedOn || state == DriveState::kEnabled
                 ? DriveState::kEnabled
                 : state;
    default:
      return DriveState::kSwitchOnDisabled;
  }
}

}  // namespace

bool CanBoard::Init(void* can) {
  can_ = can;
  uint32_t memory = 0;
  co_ = CO_new(nullptr, &memory);
  // The PDOs look up the connected objects when communication starts.
  return co_ != nullptr && ConnectObjects() && StartCommunication();
}

bool CanBoard::StartCommunication() {
  co_->CANmodule->CANnormal = false;
  CO_CANsetConfigurationMode(can_);
  CO_CANmodule_disable(co_->CANmodule);
  if (CO_CANinit(co_, can_, kBitrate) != CO_ERROR_NO) return false;

  uint32_t error_info = 0;
  // The board waits in pre-operational until the PC starts it.
  if (CO_CANopenInit(co_, nullptr, nullptr, OD, nullptr, 0, kFirstHeartbeatMs,
                     kSdoTimeoutMs, 0, false, kNodeId,
                     &error_info) != CO_ERROR_NO) {
    return false;
  }
  if (CO_CANopenInitPDO(co_, co_->em, OD, kNodeId, &error_info) !=
      CO_ERROR_NO) {
    return false;
  }
  CO_CANsetNormalMode(co_->CANmodule);
  return true;
}

bool CanBoard::ConnectObjects() {
  std::array<OD_entry_t*, kMotorCount + 2> entries{};
  for (std::size_t i = 0; i < kMotorCount; ++i) {
    entries[i] = Find(kTargetVelocity, i);
  }
  entries[kMotorCount] = Find(kDigitalOutputs);
  entries[kMotorCount + 1] = Find(kSpeedControl);

  for (std::size_t i = 0; i < entries.size(); ++i) {
    extensions_[i] = {};
    extensions_[i].object = this;
    extensions_[i].read = OD_readOriginal;
    extensions_[i].write = Write;
    if (OD_extension_init(entries[i], &extensions_[i]) != ODR_OK) return false;
  }
  return OD_set_f32(Find(kSpeedControl), 1, kProportionalGain, true) ==
             ODR_OK &&
         OD_set_f32(Find(kSpeedControl), 2, kIntegralGain, true) == ODR_OK;
}

ODR_t CanBoard::Write(OD_stream_t* stream, const void* data, OD_size_t count,
                      OD_size_t* count_written) {
  const ODR_t result = OD_writeOriginal(stream, data, count, count_written);
  if (result != ODR_OK) return result;
  return static_cast<CanBoard*>(stream->object)->OnWrite(*stream);
}

ODR_t CanBoard::OnWrite(const OD_stream_t& stream) {
  if (stream.index == kDigitalOutputs) {
    uint8_t outputs = 0;
    OD_get_u8(Find(kDigitalOutputs), 1, &outputs, true);
    board_.SetHorn((outputs & kHornBit) != 0, now_us_);
    board_.SetLights((outputs & kLightsBit) != 0);
    return ODR_OK;
  }
  if (stream.index == kSpeedControl) {
    float proportional = 0.0F;
    float integral = 0.0F;
    OD_get_f32(Find(kSpeedControl), 1, &proportional, true);
    OD_get_f32(Find(kSpeedControl), 2, &integral, true);
    const bool valid = std::isfinite(proportional) && proportional >= 0.0F &&
                       std::isfinite(integral) && integral >= 0.0F;
    if (!valid) return ODR_INVALID_VALUE;
    board_.SetGains(proportional, integral);
    return ODR_OK;
  }
  const std::size_t motor = (stream.index - kTargetVelocity) / kMotorOffset;
  int32_t target = 0;
  OD_get_i32(Find(kTargetVelocity, motor), 0, &target, true);
  board_.SetTarget(motor, static_cast<float>(target) * kSpeedUnit, now_us_);
  return ODR_OK;
}

void CanBoard::Process(uint32_t now_us) {
  const uint32_t elapsed_us = now_us - now_us_;
  now_us_ = now_us;
  if (CO_process(co_, false, elapsed_us, nullptr) != CO_RESET_NOT) {
    // The PC asked for a restart.
    board_.Disable();
    states_.fill(DriveState::kSwitchOnDisabled);
    StartCommunication();
    return;
  }
  CO_process_RPDO(co_, false, elapsed_us, nullptr);
  CO_process_TPDO(co_, false, elapsed_us, nullptr);
}

BoardOutputs CanBoard::Update(const BoardInputs& inputs, uint32_t now_us) {
  UpdateDriveStates();
  const BoardOutputs outputs = board_.Update(inputs, now_us);
  for (std::size_t i = 0; i < kMotorCount; ++i) {
    if (board_.motor(i).state() == MotorState::kFault) {
      states_[i] = DriveState::kFault;
    }
  }
  PublishStatus();
  ReportFault();
  return outputs;
}

void CanBoard::UpdateDriveStates() {
  bool reset = false;
  bool all_enabled = true;
  for (std::size_t i = 0; i < kMotorCount; ++i) {
    uint16_t controlword = 0;
    OD_get_u16(Find(kControlword, i), 0, &controlword, true);
    if (states_[i] == DriveState::kFault) {
      const bool was_set = (last_controlwords_[i] & kFaultResetBit) != 0;
      reset = reset || ((controlword & kFaultResetBit) != 0 && !was_set);
    } else {
      states_[i] = NextState(states_[i], controlword);
    }
    last_controlwords_[i] = controlword;
    all_enabled = all_enabled && states_[i] == DriveState::kEnabled;
  }
  // The motors have faults together, so they are also reset together.
  if (reset) {
    board_.ResetFaults();
    states_.fill(DriveState::kSwitchOnDisabled);
  }
  if (all_enabled) {
    board_.Enable(now_us_);
  } else {
    board_.Disable();
  }
}

void CanBoard::PublishStatus() {
  const bool enabled = board_.motor(0).state() == MotorState::kEnabled;
  for (std::size_t i = 0; i < kMotorCount; ++i) {
    const Motor& motor = board_.motor(i);
    // Enabled is only reported when the motors really are.
    const DriveState state = states_[i] == DriveState::kEnabled && !enabled
                                 ? DriveState::kSwitchedOn
                                 : states_[i];
    OD_set_u16(Find(kStatusword, i), 0, StatusCode(state), true);
    OD_set_u16(Find(kErrorCode, i), 0, FaultCode(motor.fault()), true);
    OD_set_i32(Find(kPosition, i), 0, motor.position(), true);
    OD_set_i32(Find(kVelocity, i), 0,
               static_cast<int32_t>(std::lround(motor.speed() / kSpeedUnit)),
               true);
  }
}

void CanBoard::ReportFault() {
  for (std::size_t i = 0; i < kMotorCount; ++i) {
    const Fault fault = board_.motor(i).fault();
    if (fault == Fault::kNone || fault == Fault::kOtherMotor) continue;
    if (!fault_reported_) {
      // Emergency message with the cause and the motor, 1 to 4.
      CO_errorReport(co_->em, CO_EM_MANUFACTURER_START, FaultCode(fault),
                     static_cast<uint32_t>(i + 1));
    }
    fault_reported_ = true;
    return;
  }
  if (fault_reported_) CO_errorReset(co_->em, CO_EM_MANUFACTURER_START, 0);
  fault_reported_ = false;
}

}  // namespace io_board
