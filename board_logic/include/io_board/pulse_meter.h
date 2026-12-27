#pragma once

#include <cstdint>

namespace io_board {

// Speed pulses of one drive, as counted by the hardware.
struct PulseInput {
  uint32_t edge_count;    // may overflow
  uint32_t last_edge_us;  // time of the newest edge, may overflow
};

// Turns the pulses into speed and position. It measures the time between edges,
// which also works at low speed, where a control step sees less than one edge.
class PulseMeter {
 public:
  // The drive does not report a direction, so the commanded one is assumed.
  void Update(const PulseInput& input, uint32_t now_us, bool forward);

  // rad/s, not negative.
  float speed() const { return speed_; }
  // Edges since the start, signed, may overflow.
  int32_t position() const { return static_cast<int32_t>(position_); }

 private:
  bool started_{false};
  bool moving_{false};
  uint32_t edge_count_{0};
  uint32_t last_edge_us_{0};
  uint32_t position_{0};
  float speed_{0.0F};
};

}  // namespace io_board
