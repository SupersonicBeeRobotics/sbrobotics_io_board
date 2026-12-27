// The IO board as a CANopen device: connects the board logic to the object
// dictionary. Shared by the Blue Pill and the simulated board.
#pragma once

#include <array>
#include <cstdint>

#include "CANopen.h"
#include "io_board/board.h"

namespace io_board {

inline constexpr uint8_t kNodeId = 10;
inline constexpr uint16_t kBitrate = 500;  // kbit/s

// Per motor, following CiA 402: the PC steps the controlword through 0x06, 0x07
// and 0x0F, and the statusword confirms every step. After a fault, bit 7 resets
// it and the steps start again.
enum class DriveState : uint8_t {
  kSwitchOnDisabled,
  kReadyToSwitchOn,
  kSwitchedOn,
  kEnabled,
  kFault,
};

class CanBoard {
 public:
  // can is passed to the CAN driver of the target.
  bool Init(void* can);

  // Handles CAN messages. Call it about every millisecond. The time is in
  // microseconds and may overflow.
  void Process(uint32_t now_us);

  // One control step, 100 times per second.
  BoardOutputs Update(const BoardInputs& inputs, uint32_t now_us);

  const Board& board() const { return board_; }
  CO_CANmodule_t* can_module() { return co_->CANmodule; }

 private:
  bool StartCommunication();
  bool ConnectObjects();
  static ODR_t Write(OD_stream_t* stream, const void* data, OD_size_t count,
                     OD_size_t* count_written);
  ODR_t OnWrite(const OD_stream_t& stream);
  void UpdateDriveStates();
  void PublishStatus();
  void ReportFault();

  Board board_;
  void* can_{nullptr};
  CO_t* co_{nullptr};
  uint32_t now_us_{0};
  std::array<DriveState, kMotorCount> states_{};
  std::array<uint16_t, kMotorCount> last_controlwords_{};
  bool fault_reported_{false};
  // One per object that must react to a write: targets, outputs and gains.
  std::array<OD_extension_t, kMotorCount + 2> extensions_{};
};

}  // namespace io_board
