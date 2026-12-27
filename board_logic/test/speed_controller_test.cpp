#include "io_board/speed_controller.h"

#include <gtest/gtest.h>

namespace io_board {
namespace {

TEST(SpeedController, StartsFromAStraightLine) {
  SpeedController controller;
  EXPECT_NEAR(controller.Update(kMaxSpeed / 2, kMaxSpeed / 2, 0.01F), 0.5F,
              1e-4F);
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
  EXPECT_NEAR(controller.Update(10.0F, 10.0F, 0.01F), 10.0F / kMaxSpeed, 0.02F);
}

TEST(SpeedController, GainsCanBeChanged) {
  SpeedController controller;
  controller.SetGains(0.0F, 0.0F);
  EXPECT_FLOAT_EQ(controller.Update(10.0F, 0.0F, 0.01F), 10.0F / kMaxSpeed);
}

}  // namespace
}  // namespace io_board
