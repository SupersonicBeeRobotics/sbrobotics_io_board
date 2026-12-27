#include "io_board/pulse_meter.h"

#include <algorithm>

#include "io_board/config.h"

namespace io_board {
namespace {
constexpr float kMicrosPerSecond = 1e6F;
}  // namespace

void PulseMeter::Update(const PulseInput& input, uint32_t now_us,
                        bool forward) {
  if (!started_) {
    started_ = true;
    edge_count_ = input.edge_count;
    last_edge_us_ = input.last_edge_us;
    return;
  }

  // Unsigned differences stay right when the counters overflow.
  const uint32_t edges = input.edge_count - edge_count_;
  if (edges > 0) {
    const uint32_t duration_us = input.last_edge_us - last_edge_us_;
    // After standing still, the first edge only starts the measurement.
    if (moving_ && duration_us > 0) {
      speed_ = static_cast<float>(edges) * kRadiansPerEdge * kMicrosPerSecond /
               static_cast<float>(duration_us);
    }
    moving_ = true;
    edge_count_ = input.edge_count;
    last_edge_us_ = input.last_edge_us;
    position_ += forward ? edges : 0U - edges;
    return;
  }

  // An edge can arrive just after now_us was read: that is not a long wait.
  const auto waiting_us = static_cast<int32_t>(now_us - last_edge_us_);
  if (!moving_ || waiting_us <= 0) return;
  if (static_cast<uint32_t>(waiting_us) >= kStandstillUs) {
    moving_ = false;
    speed_ = 0.0F;
    return;
  }
  // The next edge is late, so the wheel is at most this fast.
  speed_ = std::min(speed_, kRadiansPerEdge * kMicrosPerSecond /
                                static_cast<float>(waiting_us));
}

}  // namespace io_board
