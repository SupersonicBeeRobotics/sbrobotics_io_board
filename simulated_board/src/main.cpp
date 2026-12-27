// The IO board as a Linux program. Speaks CANopen on a CAN interface and drives
// either the wheels of a Gazebo model or wheels of its own.
#include <gz/msgs/double.pb.h>
#include <gz/msgs/model.pb.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <gz/transport/Node.hh>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "can_board.h"
#include "can_port.h"
#include "co_driver.h"
#include "simulated_drive.h"

namespace io_board {
namespace {

using std::chrono::steady_clock;
constexpr uint32_t kControlStepUs = 10'000;

volatile std::sig_atomic_t stop_requested = 0;

struct WheelAngles {
  uint32_t time_us;
  std::array<double, kMotorCount> angles;
};

// Runs the board with 100 control steps per second of the given time.
class SimulatedBoard {
 public:
  bool Init(CanPort& can) { return board_.Init(&can); }

  void HandleCan() {
    ReceiveCanMessages(board_.can_module());
    board_.Process(now_us_);
  }

  // Moves the time forward. wheel_angles are the turned angles since the last
  // call. Returns the speeds that the motors give the wheels.
  std::array<float, kMotorCount> Step(
      uint32_t step_us, const std::array<float, kMotorCount>& wheel_angles) {
    now_us_ += step_us;
    HandleCan();
    since_control_us_ += step_us;
    const bool control = since_control_us_ >= kControlStepUs;
    if (control) since_control_us_ -= kControlStepUs;

    BoardInputs inputs;
    for (std::size_t i = 0; i < kMotorCount; ++i) {
      pulses_[i].Move(wheel_angles[i], now_us_, step_us);
      inputs.motors[i] = pulses_[i].pulses();
    }
    if (control) {
      const BoardOutputs outputs = board_.Update(inputs, now_us_);
      Report(outputs);
      outputs_ = outputs;
    }
    std::array<float, kMotorCount> speeds{};
    for (std::size_t i = 0; i < kMotorCount; ++i) {
      speeds[i] = motors_[i].Update(outputs_.motors[i], step_us);
    }
    return speeds;
  }

 private:
  void Report(const BoardOutputs& outputs) {
    if (outputs.horn != outputs_.horn) {
      std::cout << "Horn " << (outputs.horn ? "on" : "off") << std::endl;
    }
    if (outputs.lights != outputs_.lights) {
      std::cout << "Lights " << (outputs.lights ? "on" : "off") << std::endl;
    }
    if (outputs.motors[0].run != outputs_.motors[0].run) {
      std::cout << "Motors " << (outputs.motors[0].run ? "enabled" : "disabled")
                << std::endl;
    }
  }

  CanBoard board_;
  uint32_t now_us_{0};
  uint32_t since_control_us_{0};
  BoardOutputs outputs_;
  std::array<SimulatedPulses, kMotorCount> pulses_;
  // The motors differ a little, as real ones do.
  std::array<SimulatedMotor, kMotorCount> motors_{
      SimulatedMotor{1.0F}, SimulatedMotor{0.95F}, SimulatedMotor{1.05F},
      SimulatedMotor{0.9F}};
};

// Without Gazebo: the wheels turn exactly as the motors say.
void RunAlone(SimulatedBoard& board) {
  constexpr uint32_t kStepUs = 1000;
  std::array<float, kMotorCount> angles{};
  auto next = steady_clock::now();
  while (stop_requested == 0) {
    const auto speeds = board.Step(kStepUs, angles);
    std::transform(speeds.begin(), speeds.end(), angles.begin(),
                   [](float speed) { return speed * kStepUs * 1e-6F; });
    next += std::chrono::microseconds(kStepUs);
    std::this_thread::sleep_until(next);
  }
}

// Follows the simulated time of Gazebo, so it also works when Gazebo is slow.
class GazeboWheels {
 public:
  GazeboWheels(const std::string& model, std::vector<std::string> joints)
      : joints_(std::move(joints)) {
    const std::string prefix = "/model/" + model + "/";
    for (std::size_t i = 0; i < kMotorCount; ++i) {
      publishers_[i] = node_.Advertise<gz::msgs::Double>(
          prefix + "joint/" + joints_[i] + "/cmd_vel");
    }
    node_.Subscribe(prefix + "joint_state", &GazeboWheels::OnJointState, this);
  }

  void Run(SimulatedBoard& board) {
    std::optional<WheelAngles> last;
    while (stop_requested == 0) {
      std::vector<WheelAngles> states;
      {
        std::unique_lock lock(mutex_);
        received_.wait_for(lock, std::chrono::milliseconds(5),
                           [this] { return !states_.empty(); });
        states.swap(states_);
      }
      // CAN keeps working while Gazebo is paused.
      board.HandleCan();
      for (const WheelAngles& state : states) {
        const auto step_us =
            static_cast<int32_t>(last ? state.time_us - last->time_us : 0);
        // A big step means that the world was reset.
        constexpr int32_t kMaxStepUs = 100'000;
        if (last && step_us > 0 && step_us <= kMaxStepUs) {
          std::array<float, kMotorCount> turned{};
          for (std::size_t i = 0; i < kMotorCount; ++i) {
            turned[i] = static_cast<float>(state.angles[i] - last->angles[i]);
          }
          Publish(board.Step(static_cast<uint32_t>(step_us), turned));
        }
        last = state;
      }
    }
    Publish({});
    // Give the last message time to leave.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

 private:
  void OnJointState(const gz::msgs::Model& message) {
    WheelAngles state{};
    const auto& stamp = message.header().stamp();
    state.time_us =
        static_cast<uint32_t>(stamp.sec() * 1'000'000LL + stamp.nsec() / 1000);
    std::size_t found = 0;
    for (const auto& joint : message.joint()) {
      const auto name = std::find(joints_.begin(), joints_.end(), joint.name());
      if (name == joints_.end()) continue;
      state.angles[name - joints_.begin()] = joint.axis1().position();
      ++found;
    }
    if (found != kMotorCount) return;
    {
      const std::lock_guard lock(mutex_);
      states_.push_back(state);
    }
    received_.notify_one();
  }

  void Publish(const std::array<float, kMotorCount>& speeds) {
    for (std::size_t i = 0; i < kMotorCount; ++i) {
      gz::msgs::Double message;
      message.set_data(speeds[i]);
      publishers_[i].Publish(message);
    }
  }

  std::vector<std::string> joints_;
  std::array<gz::transport::Node::Publisher, kMotorCount> publishers_;
  std::mutex mutex_;
  std::condition_variable received_;
  std::vector<WheelAngles> states_;
  gz::transport::Node node_;  // last, so it stops before the rest is gone
};

int Main(int argc, char** argv) {
  std::vector<std::string> arguments(argv + 1, argv + argc);
  // ROS launch files add their own arguments at the end.
  arguments.erase(std::find(arguments.begin(), arguments.end(), "--ros-args"),
                  arguments.end());
  if (arguments.size() != 1 && arguments.size() != 2 + kMotorCount) {
    std::cerr << "Usage: simulated_board <can interface> [<gazebo model> "
                 "<front left joint> <front right> <back left> <back right>]\n";
    return EXIT_FAILURE;
  }

  SocketCanPort can;
  if (!can.Open(arguments[0])) {
    std::cerr << "Cannot open " << arguments[0]
              << ". For a virtual CAN bus run: scripts/setup.sh can\n";
    return EXIT_FAILURE;
  }
  SimulatedBoard board;
  if (!board.Init(can)) {
    std::cerr << "CANopen does not start\n";
    return EXIT_FAILURE;
  }
  std::signal(SIGINT, [](int) { stop_requested = 1; });
  std::signal(SIGTERM, [](int) { stop_requested = 1; });
  std::cout << "Simulated IO board on " << arguments[0] << ", node "
            << static_cast<int>(kNodeId) << std::endl;

  if (arguments.size() == 1) {
    RunAlone(board);
  } else {
    GazeboWheels(arguments[1], {arguments.begin() + 2, arguments.end()})
        .Run(board);
  }
  return EXIT_SUCCESS;
}

}  // namespace
}  // namespace io_board

int main(int argc, char** argv) { return io_board::Main(argc, argv); }
