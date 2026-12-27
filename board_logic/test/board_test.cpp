#include "io_board/board.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <functional>
#include <limits>

#include "simulated_drive.h"

namespace io_board {
namespace {

constexpr uint32_t kPhysicsStepUs = 100;
constexpr uint32_t kControlStepUs = 10'000;

class BoardTest : public testing::Test {
 protected:
  // Runs board and drives. Commands are repeated while connected_.
  void Simulate(float seconds, const std::function<void()>& check = {}) {
    const auto steps = static_cast<int>(std::lround(seconds * 100.0F));
    for (int step = 0; step < steps; ++step) {
      if (connected_) {
        for (std::size_t i = 0; i < kMotorCount; ++i) {
          board_.SetTarget(i, targets_[i], now_us_);
        }
      }
      BoardInputs inputs;
      for (std::size_t i = 0; i < kMotorCount; ++i) {
        inputs.motors[i] = drives_[i].pulses();
      }
      outputs_ = board_.Update(inputs, now_us_);
      if (check) check();
      for (uint32_t t = 0; t < kControlStepUs; t += kPhysicsStepUs) {
        now_us_ += kPhysicsStepUs;
        for (std::size_t i = 0; i < kMotorCount; ++i) {
          drives_[i].Update(outputs_.motors[i], now_us_, kPhysicsStepUs);
        }
      }
    }
  }

  void ExpectAllOff() {
    for (const DriveSignals& signals : outputs_.motors) {
      EXPECT_EQ(signals.pwm, 0);
      EXPECT_TRUE(signals.brake);
      EXPECT_FALSE(signals.run);
    }
  }

  uint32_t now_us_{0};
  bool connected_{true};
  std::array<float, kMotorCount> targets_{};
  // The wheels differ from the table, as real ones do.
  std::array<SimulatedDrive, kMotorCount> drives_{
      SimulatedDrive{1.0F}, SimulatedDrive{0.8F}, SimulatedDrive{1.1F},
      SimulatedDrive{0.9F}};
  Board board_;
  BoardOutputs outputs_;
};

TEST_F(BoardTest, StartsDisabledAndIgnoresCommands) {
  targets_.fill(10.0F);
  Simulate(1.0F, [&] { ExpectAllOff(); });
  EXPECT_FALSE(board_.SetTarget(0, 10.0F, now_us_));
}

TEST_F(BoardTest, ReachesTheTargetInBothDirections) {
  // 0.1 m/s to 3.3 m/s
  for (const float target : {1.2F, 6.0F, 24.0F, 40.0F, -6.0F, -40.0F}) {
    ASSERT_TRUE(board_.Enable(now_us_));
    targets_.fill(target);
    Simulate(8.0F);
    for (std::size_t i = 0; i < kMotorCount; ++i) {
      const float tolerance = std::fabs(target) * 0.05F + 0.1F;
      EXPECT_NEAR(drives_[i].speed(), target, tolerance) << "wheel " << i;
      EXPECT_NEAR(board_.motor(i).speed(), target, tolerance) << "wheel " << i;
    }
  }
}

TEST_F(BoardTest, SlowestSpeedIsNotAFault) {
  board_.Enable(now_us_);
  targets_.fill(kMinSpeed);
  Simulate(5.0F);
  // About five edges per second: the speed ripples, the average must fit.
  const int32_t start = board_.motor(0).position();
  float peak = 0.0F;
  Simulate(20.0F, [&] { peak = std::fmax(peak, drives_[0].speed()); });
  const auto edges = static_cast<float>(board_.motor(0).position() - start);
  EXPECT_NEAR(edges * kRadiansPerEdge / 20.0F, kMinSpeed, 0.07F);
  EXPECT_LT(peak, 2.0F * kMinSpeed);
  EXPECT_EQ(board_.motor(0).state(), MotorState::kEnabled);
}

TEST_F(BoardTest, WheelsAreIndependent) {
  board_.Enable(now_us_);
  targets_ = {5.0F, -5.0F, 10.0F, 0.0F};
  Simulate(5.0F);
  for (std::size_t i = 0; i < kMotorCount; ++i) {
    EXPECT_NEAR(drives_[i].speed(), targets_[i], 0.6F) << "wheel " << i;
  }
}

TEST_F(BoardTest, SpeedsUpGradually) {
  board_.Enable(now_us_);
  targets_.fill(kMaxSpeed);
  Simulate(0.05F);
  EXPECT_LT(outputs_.motors[0].pwm, 40);
}

TEST_F(BoardTest, LimitsTooFastTargets) {
  board_.Enable(now_us_);
  targets_.fill(1000.0F);
  Simulate(5.0F);
  EXPECT_NEAR(drives_[0].speed(), kMaxSpeed, 1.0F);
}

TEST_F(BoardTest, ZeroTargetBrakesButStaysEnabled) {
  board_.Enable(now_us_);
  targets_.fill(20.0F);
  Simulate(3.0F);
  targets_.fill(0.0F);
  Simulate(1.5F);
  EXPECT_NEAR(drives_[0].speed(), 0.0F, 0.01F);
  EXPECT_TRUE(outputs_.motors[0].brake);
  EXPECT_TRUE(outputs_.motors[0].run);
  EXPECT_EQ(board_.motor(0).state(), MotorState::kEnabled);
}

TEST_F(BoardTest, OnlyReversesAWheelThatStands) {
  board_.Enable(now_us_);
  targets_.fill(30.0F);
  Simulate(3.0F);
  targets_.fill(-30.0F);
  bool was_forward = true;
  int changes = 0;
  Simulate(4.0F, [&] {
    if (outputs_.motors[0].forward != was_forward) {
      ++changes;
      EXPECT_LT(std::fabs(drives_[0].speed()), 1.0F);
    }
    was_forward = outputs_.motors[0].forward;
  });
  EXPECT_EQ(changes, 1);
  EXPECT_NEAR(drives_[0].speed(), -30.0F, 1.6F);
}

TEST_F(BoardTest, PositionFollowsTheWheel) {
  board_.Enable(now_us_);
  targets_.fill(10.0F);
  Simulate(5.0F);
  targets_.fill(0.0F);
  Simulate(1.0F);
  EXPECT_EQ(board_.motor(0).position(),
            static_cast<int32_t>(drives_[0].pulses().edge_count));
  EXPECT_GT(board_.motor(0).position(), 0);
}

TEST_F(BoardTest, LostConnectionStopsAndStaysStopped) {
  board_.Enable(now_us_);
  targets_.fill(20.0F);
  Simulate(3.0F);
  connected_ = false;
  Simulate(0.13F);
  EXPECT_EQ(board_.motor(0).state(), MotorState::kEnabled);
  Simulate(0.05F);
  ExpectAllOff();
  EXPECT_EQ(board_.motor(0).fault(), Fault::kCommandTimeout);

  // The connection returns: nothing moves before a reset and an enable.
  connected_ = true;
  Simulate(1.0F, [&] { ExpectAllOff(); });
  EXPECT_NEAR(drives_[0].speed(), 0.0F, 0.01F);
  EXPECT_FALSE(board_.Enable(now_us_));
  board_.ResetFaults();
  Simulate(0.5F, [&] { ExpectAllOff(); });
  EXPECT_TRUE(board_.Enable(now_us_));
  Simulate(3.0F);
  EXPECT_NEAR(drives_[0].speed(), 20.0F, 1.1F);
}

TEST_F(BoardTest, OneSilentWheelCommandStopsAll) {
  board_.Enable(now_us_);
  targets_.fill(10.0F);
  Simulate(1.0F);
  connected_ = false;
  for (int i = 0; i < 20; ++i) {
    for (std::size_t m = 0; m < 3; ++m) board_.SetTarget(m, 10.0F, now_us_);
    Simulate(0.01F);
  }
  ExpectAllOff();
  EXPECT_EQ(board_.motor(3).fault(), Fault::kCommandTimeout);
  EXPECT_EQ(board_.motor(0).fault(), Fault::kOtherMotor);
}

TEST_F(BoardTest, BlockedWheelStopsAll) {
  board_.Enable(now_us_);
  drives_[2].set_blocked(true);
  targets_.fill(5.0F);
  Simulate(1.9F);
  EXPECT_EQ(board_.motor(2).state(), MotorState::kEnabled);
  Simulate(0.4F);
  ExpectAllOff();
  EXPECT_EQ(board_.motor(2).fault(), Fault::kNoPulses);
  EXPECT_EQ(board_.motor(0).fault(), Fault::kOtherMotor);
}

TEST_F(BoardTest, RejectsInvalidInput) {
  board_.Enable(now_us_);
  EXPECT_FALSE(board_.SetTarget(kMotorCount, 1.0F, now_us_));
  EXPECT_FALSE(
      board_.SetTarget(0, std::numeric_limits<float>::quiet_NaN(), now_us_));
  EXPECT_FALSE(
      board_.SetTarget(0, std::numeric_limits<float>::infinity(), now_us_));
}

TEST_F(BoardTest, InvalidCommandsDoNotCountAsConnected) {
  board_.Enable(now_us_);
  targets_.fill(std::numeric_limits<float>::quiet_NaN());
  Simulate(0.2F);
  EXPECT_EQ(board_.motor(0).fault(), Fault::kCommandTimeout);
}

TEST_F(BoardTest, DisableStops) {
  board_.Enable(now_us_);
  targets_.fill(10.0F);
  Simulate(1.0F);
  board_.Disable();
  Simulate(0.5F, [&] { ExpectAllOff(); });
  // The old target must not come back.
  connected_ = false;
  board_.Enable(now_us_);
  Simulate(0.1F);
  EXPECT_EQ(outputs_.motors[0].pwm, 0);
}

TEST_F(BoardTest, ClockOverflowDoesNotStopTheRobot) {
  now_us_ = std::numeric_limits<uint32_t>::max() - 2'000'000;
  for (SimulatedDrive& drive : drives_) drive.set_pulses({0, now_us_});
  board_.Enable(now_us_);
  targets_.fill(10.0F);
  Simulate(5.0F);
  EXPECT_EQ(board_.motor(0).state(), MotorState::kEnabled);
  EXPECT_NEAR(drives_[0].speed(), 10.0F, 0.6F);
}

TEST_F(BoardTest, HornStopsWithoutCommandsAndLightsStay) {
  board_.SetHorn(true, now_us_);
  board_.SetLights(true);
  Simulate(0.1F);
  EXPECT_TRUE(outputs_.horn);
  EXPECT_TRUE(outputs_.lights);
  Simulate(0.1F);
  EXPECT_FALSE(outputs_.horn);
  EXPECT_TRUE(outputs_.lights);
}

}  // namespace
}  // namespace io_board
