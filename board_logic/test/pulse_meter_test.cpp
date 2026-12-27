#include "io_board/pulse_meter.h"

#include <gtest/gtest.h>

#include "io_board/config.h"

namespace io_board {
namespace {

// Edges at a fixed interval, read every 10 ms.
void Simulate(PulseMeter& meter, uint32_t start_us, uint32_t start_count,
              uint32_t interval_us, uint32_t duration_us, bool forward = true) {
  for (uint32_t t = 0; t <= duration_us; t += 10'000) {
    const uint32_t edges = t / interval_us;
    meter.Update({start_count + edges, start_us + edges * interval_us},
                 start_us + t, forward);
  }
}

float SpeedFor(uint32_t interval_us) {
  return kRadiansPerEdge * 1e6F / static_cast<float>(interval_us);
}

TEST(PulseMeter, MeasuresFastAndSlowWheels) {
  for (const uint32_t interval_us : {1'350U, 7'000U, 60'000U}) {
    PulseMeter meter;
    Simulate(meter, 0, 0, interval_us, 600'000);
    EXPECT_NEAR(meter.speed(), SpeedFor(interval_us),
                SpeedFor(interval_us) * 0.01F)
        << interval_us;
  }
}

TEST(PulseMeter, OneTurnIsNinetyEdges) {
  PulseMeter meter;
  Simulate(meter, 0, 0, 10'000, 900'000);
  EXPECT_EQ(meter.position(), 90);
}

TEST(PulseMeter, CountsBackwards) {
  PulseMeter meter;
  Simulate(meter, 0, 0, 10'000, 900'000, false);
  EXPECT_EQ(meter.position(), -90);
}

TEST(PulseMeter, SurvivesOverflow) {
  PulseMeter meter;
  Simulate(meter, UINT32_MAX - 300'000, UINT32_MAX - 20, 10'000, 900'000);
  EXPECT_EQ(meter.position(), 90);
  EXPECT_NEAR(meter.speed(), SpeedFor(10'000), 0.01F);
}

TEST(PulseMeter, StandsStillWithoutEdges) {
  PulseMeter meter;
  Simulate(meter, 0, 0, 10'000, 500'000);
  meter.Update({50, 500'000}, 600'000, true);
  EXPECT_LE(meter.speed(), SpeedFor(100'000) + 0.01F);
  EXPECT_GT(meter.speed(), 0.0F);
  meter.Update({50, 500'000}, 750'000, true);
  EXPECT_FLOAT_EQ(meter.speed(), 0.0F);
}

TEST(PulseMeter, EdgeNewerThanTheClockIsNotStandstill) {
  PulseMeter meter;
  Simulate(meter, 0, 0, 10'000, 500'000);
  const float speed = meter.speed();
  meter.Update({50, 500'000}, 499'990, true);
  EXPECT_FLOAT_EQ(meter.speed(), speed);
}

TEST(PulseMeter, IgnoresTheCountBeforeTheStart) {
  PulseMeter meter;
  meter.Update({12'345, 0}, 1'000, true);
  EXPECT_EQ(meter.position(), 0);
  EXPECT_FLOAT_EQ(meter.speed(), 0.0F);
}

}  // namespace
}  // namespace io_board
