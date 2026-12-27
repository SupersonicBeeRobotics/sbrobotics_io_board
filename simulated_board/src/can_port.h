#pragma once

#include <linux/can.h>

#include <string>

namespace io_board {

// Where the CANopen stack sends and receives. The tests use one in memory.
class CanPort {
 public:
  virtual ~CanPort() = default;
  virtual bool Send(const can_frame& frame) = 0;
  // Returns false when no message waits.
  virtual bool Receive(can_frame& frame) = 0;
};

// A Linux CAN interface, for example vcan0.
class SocketCanPort : public CanPort {
 public:
  ~SocketCanPort() override;
  bool Open(const std::string& interface);
  bool Send(const can_frame& frame) override;
  bool Receive(can_frame& frame) override;

 private:
  int socket_{-1};
};

}  // namespace io_board
