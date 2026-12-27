#include "can_port.h"

#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

namespace io_board {

SocketCanPort::~SocketCanPort() {
  if (socket_ >= 0) close(socket_);
}

bool SocketCanPort::Open(const std::string& interface) {
  socket_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = static_cast<int>(if_nametoindex(interface.c_str()));
  return socket_ >= 0 && address.can_ifindex != 0 &&
         bind(socket_, reinterpret_cast<sockaddr*>(&address),
              sizeof(address)) == 0;
}

bool SocketCanPort::Send(const can_frame& frame) {
  return write(socket_, &frame, sizeof(frame)) == sizeof(frame);
}

bool SocketCanPort::Receive(can_frame& frame) {
  return read(socket_, &frame, sizeof(frame)) == sizeof(frame);
}

}  // namespace io_board
