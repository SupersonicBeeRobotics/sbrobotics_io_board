// Talks to the board in CANopen messages, over a CAN bus in memory.
#include "can_board.h"

#include <gtest/gtest.h>

#include <array>
#include <cstring>
#include <deque>
#include <initializer_list>
#include <map>
#include <vector>

#include "can_port.h"
#include "co_driver.h"
#include "simulated_drive.h"

namespace io_board {
namespace {

class MemoryPort : public CanPort {
 public:
  bool Send(const can_frame& frame) override {
    last[frame.can_id] = frame;
    ++count[frame.can_id];
    return true;
  }
  bool Receive(can_frame& frame) override {
    if (to_board.empty()) return false;
    frame = to_board.front();
    to_board.pop_front();
    return true;
  }

  std::deque<can_frame> to_board;
  std::map<uint32_t, can_frame> last;
  std::map<uint32_t, int> count;
};

class CanBoardTest : public testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(board_.Init(&port_));
    // The object dictionary is global: clear what an earlier test left.
    SendSpeeds(0);
    SendControl(0);
    Send(0x000, {0x01, kNodeId});
    Simulate(50);
  }

  void Send(uint32_t id, const std::vector<uint8_t>& data) {
    can_frame frame{};
    frame.can_id = id;
    frame.can_dlc = static_cast<uint8_t>(data.size());
    std::copy(data.begin(), data.end(), frame.data);
    port_.to_board.push_back(frame);
  }

  void SendControl(uint16_t controlword) {
    std::vector<uint8_t> data;
    for (std::size_t i = 0; i < kMotorCount; ++i) {
      data.push_back(controlword & 0xFF);
      data.push_back(controlword >> 8);
    }
    Send(0x20A, data);
  }

  // In 0.001 rad/s.
  void SendSpeeds(int32_t speed) {
    std::vector<uint8_t> data(8);
    std::memcpy(data.data(), &speed, 4);
    std::memcpy(data.data() + 4, &speed, 4);
    Send(0x30A, data);
    Send(0x40A, data);
  }

  void Simulate(int milliseconds) {
    for (int i = 0; i < milliseconds; ++i) {
      now_us_ += 1000;
      if (i % 10 == 0 && speed_ != kSilent) SendSpeeds(speed_);
      ReceiveCanMessages(board_.can_module());
      board_.Process(now_us_);
      if (now_us_ % 10'000 == 0) {
        BoardInputs inputs;
        for (std::size_t m = 0; m < kMotorCount; ++m) {
          inputs.motors[m] = drives_[m].pulses();
        }
        outputs_ = board_.Update(inputs, now_us_);
      }
      for (std::size_t m = 0; m < kMotorCount; ++m) {
        drives_[m].Update(outputs_.motors[m], now_us_, 1000);
      }
    }
  }

  void Enable() {
    for (const uint16_t controlword : {0x06, 0x07, 0x0F}) {
      SendControl(controlword);
      Simulate(30);
    }
  }

  uint16_t Status(std::size_t motor = 0) {
    uint16_t value = 0;
    std::memcpy(&value, port_.last[0x18A].data + 2 * motor, 2);
    return value & 0x6F;
  }

  int32_t Value(uint32_t id, std::size_t part = 0) {
    int32_t value = 0;
    std::memcpy(&value, port_.last[id].data + 4 * part, 4);
    return value;
  }

  static constexpr int32_t kSilent = INT32_MIN;
  int32_t speed_{0};
  uint32_t now_us_{0};
  MemoryPort port_;
  CanBoard board_;
  std::array<SimulatedDrive, kMotorCount> drives_;
  BoardOutputs outputs_;
};

TEST_F(CanBoardTest, SendsHeartbeatAndStatus) {
  Simulate(1000);
  EXPECT_GE(port_.count[0x70A], 9);
  EXPECT_EQ(port_.last[0x70A].data[0], 0x05);  // operational
  for (const uint32_t id : {0x18A, 0x28A, 0x38A, 0x48A, 0x68A}) {
    EXPECT_NEAR(port_.count[id], 104, 6) << std::hex << id;
  }
  EXPECT_EQ(Status(), 0x40);
}

TEST_F(CanBoardTest, NeedsAllStepsToEnable) {
  SendControl(0x0F);
  Simulate(50);
  EXPECT_EQ(Status(), 0x40);
  EXPECT_FALSE(outputs_.motors[0].run);
  SendControl(0x06);
  Simulate(30);
  EXPECT_EQ(Status(), 0x21);
  SendControl(0x07);
  Simulate(30);
  EXPECT_EQ(Status(), 0x23);
  SendControl(0x0F);
  Simulate(30);
  EXPECT_EQ(Status(), 0x27);
  EXPECT_TRUE(outputs_.motors[0].run);
}

TEST_F(CanBoardTest, DrivesAndReports) {
  Enable();
  speed_ = -20'000;
  Simulate(5000);
  for (const uint32_t id : {0x28A, 0x38A}) {
    EXPECT_NEAR(Value(id, 0), -20'000, 1000);
    EXPECT_NEAR(Value(id, 1), -20'000, 1000);
  }
  EXPECT_NEAR(drives_[3].speed(), -20.0F, 1.0F);
  // About 5 s at 20 rad/s, 90 edges per turn.
  EXPECT_NEAR(Value(0x48A), -1400, 150);
  EXPECT_NEAR(Value(0x68A, 1), -1400, 150);
}

TEST_F(CanBoardTest, LostConnectionNeedsResetAndAllSteps) {
  Enable();
  speed_ = 10'000;
  Simulate(1000);
  speed_ = kSilent;
  Simulate(200);
  EXPECT_EQ(Status(), 0x08);
  EXPECT_FALSE(outputs_.motors[0].run);
  // Emergency message: communication, with the first motor.
  EXPECT_EQ(port_.count[0x08A], 1);
  EXPECT_EQ(port_.last[0x08A].data[0], 0x00);
  EXPECT_EQ(port_.last[0x08A].data[1], 0x81);

  // The old controlword 0x0F is still there, it must not start the motors.
  speed_ = 10'000;
  Simulate(500);
  EXPECT_EQ(Status(), 0x08);
  SendControl(0x80);
  Simulate(30);
  EXPECT_EQ(Status(), 0x40);
  SendControl(0x0F);
  Simulate(100);
  EXPECT_EQ(Status(), 0x40);
  Enable();
  EXPECT_EQ(Status(), 0x27);
}

TEST_F(CanBoardTest, OneDisabledMotorStopsAll) {
  Enable();
  Send(0x20A, {0x0F, 0, 0x0F, 0, 0x00, 0, 0x0F, 0});
  Simulate(30);
  EXPECT_FALSE(outputs_.motors[0].run);
  EXPECT_EQ(Status(0), 0x23);
  EXPECT_EQ(Status(2), 0x40);
}

TEST_F(CanBoardTest, HornAndLights) {
  Send(0x50A, {0x03});
  Simulate(50);
  EXPECT_TRUE(outputs_.horn);
  EXPECT_TRUE(outputs_.lights);
  Simulate(200);
  EXPECT_FALSE(outputs_.horn);
  EXPECT_TRUE(outputs_.lights);
  Send(0x50A, {0x00});
  Simulate(20);
  EXPECT_FALSE(outputs_.lights);
}

TEST_F(CanBoardTest, SettingsOverSdo) {
  // Read the device type.
  Send(0x60A, {0x40, 0x00, 0x10, 0x00, 0, 0, 0, 0});
  Simulate(5);
  EXPECT_EQ(port_.last[0x58A].data[0], 0x43);
  EXPECT_EQ(static_cast<uint32_t>(Value(0x58A, 1)), 0xFFFF0192U);

  // Write the proportional gain 0.02.
  Send(0x60A, {0x23, 0x01, 0x20, 0x01, 0x0A, 0xD7, 0xA3, 0x3C});
  Simulate(5);
  EXPECT_EQ(port_.last[0x58A].data[0], 0x60);

  // A negative gain is refused.
  Send(0x60A, {0x23, 0x01, 0x20, 0x01, 0x0A, 0xD7, 0xA3, 0xBC});
  Simulate(5);
  EXPECT_EQ(port_.last[0x58A].data[0], 0x80);
}

TEST_F(CanBoardTest, RestartByThePcStopsTheMotors) {
  Enable();
  speed_ = 10'000;
  Simulate(1000);
  Send(0x000, {0x82, kNodeId});
  Simulate(20);
  EXPECT_FALSE(outputs_.motors[0].run);
}

}  // namespace
}  // namespace io_board
