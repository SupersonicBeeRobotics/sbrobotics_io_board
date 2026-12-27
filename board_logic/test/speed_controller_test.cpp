#include "io_board/speed_controller.h"

#include <gtest/gtest.h>

#include "io_board/config.h"

namespace io_board {
namespace {

TEST(SpeedTable, MatchesTheMeasurements) {
  EXPECT_FLOAT_EQ(DutyForSpeed(0.0F), 0.0F);
  EXPECT_NEAR(DutyForSpeed(1.0F / 0.085F) * 255.0F, 50.0F, 0.01F);
  EXPECT_NEAR(DutyForSpeed(1.24F / 0.085F) * 255.0F, 60.0F, 0.01F);
  EXPECT_FLOAT_EQ(DutyForSpeed(kMaxSpeed), 1.0F);
}

TEST(SpeedTable, StaysInRange) {
  EXPECT_FLOAT_EQ(DutyForSpeed(-1.0F), 0.0F);
  EXPECT_FLOAT_EQ(DutyForSpeed(1000.0F), 1.0F);
}

TEST(SpeedTable, InverseMatches) {
  for (float speed = 0.0F; speed <= kMaxSpeed; speed += 0.5F) {
    EXPECT_NEAR(SpeedForDuty(DutyForSpeed(speed)), speed, 0.01F);
  }
}

TEST(SpeedController, OutputIsLimited) {
  SpeedController controller;
  EXPECT_FLOAT_EQ(controller.Update(kMaxSpeed, 0.0F, 0.01F), 1.0F);
  EXPECT_FLOAT_EQ(controller.Update(0.5F, kMaxSpeed, 0.01F), 0.0F);
}

TEST(SpeedController, DoesNotWindUp) {
  SpeedController controller;
  // Ten seconds at a speed that the wheel cannot reach.
  for (int i = 0; i < 1000; ++i) controller.Update(kMaxSpeed, 30.0F, 0.01F);
  // The next, reachable speed must not start from a stored error.
  const float duty = controller.Update(10.0F, 10.0F, 0.01F);
  EXPECT_NEAR(duty, DutyForSpeed(10.0F), 0.02F);
}

}  // namespace
}  // namespace io_board
