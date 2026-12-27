// CAN driver functions that CANopenNode expects, on top of a CanPort.
#include "co_driver.h"

#include <algorithm>

#include "can_port.h"

namespace {
constexpr uint16_t kRemoteRequest = 0x0800;
constexpr uint16_t kIdMask = 0x07FF;
}  // namespace

extern "C" {

void CO_CANsetConfigurationMode(void* /*can*/) {}

void CO_CANsetNormalMode(CO_CANmodule_t* module) { module->CANnormal = true; }

CO_ReturnError_t CO_CANmodule_init(CO_CANmodule_t* module, void* can,
                                   CO_CANrx_t* rx_array, uint16_t rx_size,
                                   CO_CANtx_t* tx_array, uint16_t tx_size,
                                   uint16_t /*bitrate*/) {
  if (module == nullptr || can == nullptr || rx_array == nullptr ||
      tx_array == nullptr) {
    return CO_ERROR_ILLEGAL_ARGUMENT;
  }
  *module = {};
  module->CANptr = can;
  module->rxArray = rx_array;
  module->rxSize = rx_size;
  module->txArray = tx_array;
  module->txSize = tx_size;
  std::fill_n(rx_array, rx_size, CO_CANrx_t{0, 0xFFFF, nullptr, nullptr});
  std::fill_n(tx_array, tx_size, CO_CANtx_t{});
  return CO_ERROR_NO;
}

void CO_CANmodule_disable(CO_CANmodule_t* /*module*/) {}

CO_ReturnError_t CO_CANrxBufferInit(CO_CANmodule_t* module, uint16_t index,
                                    uint16_t ident, uint16_t mask, bool_t rtr,
                                    void* object,
                                    void (*callback)(void*, void*)) {
  if (module == nullptr || object == nullptr || callback == nullptr ||
      index >= module->rxSize) {
    return CO_ERROR_ILLEGAL_ARGUMENT;
  }
  const uint16_t remote = rtr != 0 ? kRemoteRequest : 0;
  module->rxArray[index] = {
      static_cast<uint16_t>((ident & kIdMask) | remote),
      static_cast<uint16_t>((mask & kIdMask) | kRemoteRequest), object,
      callback};
  return CO_ERROR_NO;
}

CO_CANtx_t* CO_CANtxBufferInit(CO_CANmodule_t* module, uint16_t index,
                               uint16_t ident, bool_t /*rtr*/, uint8_t length,
                               bool_t sync) {
  if (module == nullptr || index >= module->txSize) return nullptr;
  CO_CANtx_t* buffer = &module->txArray[index];
  *buffer = {};
  buffer->ident = ident & kIdMask;
  buffer->DLC = length;
  buffer->syncFlag = sync;
  return buffer;
}

CO_ReturnError_t CO_CANsend(CO_CANmodule_t* module, CO_CANtx_t* buffer) {
  can_frame frame{};
  frame.can_id = buffer->ident;
  frame.can_dlc = buffer->DLC;
  std::copy_n(buffer->data, buffer->DLC, frame.data);
  return static_cast<io_board::CanPort*>(module->CANptr)->Send(frame)
             ? CO_ERROR_NO
             : CO_ERROR_TX_OVERFLOW;
}

void CO_CANclearPendingSyncPDOs(CO_CANmodule_t* /*module*/) {}

void CO_CANmodule_process(CO_CANmodule_t* /*module*/) {}

}  // extern "C"

namespace io_board {

void ReceiveCanMessages(CO_CANmodule_t* module) {
  can_frame frame{};
  while (static_cast<CanPort*>(module->CANptr)->Receive(frame)) {
    if ((frame.can_id & (CAN_EFF_FLAG | CAN_ERR_FLAG)) != 0) continue;
    const uint32_t remote =
        (frame.can_id & CAN_RTR_FLAG) != 0 ? kRemoteRequest : 0;
    CO_CANrxMsg_t message{};
    message.ident = (frame.can_id & CAN_SFF_MASK) | remote;
    message.DLC = std::min<uint8_t>(frame.can_dlc, CAN_MAX_DLEN);
    std::copy_n(frame.data, message.DLC, message.data);
    for (uint16_t i = 0; i < module->rxSize; ++i) {
      const CO_CANrx_t& buffer = module->rxArray[i];
      if (((message.ident ^ buffer.ident) & buffer.mask) != 0) continue;
      if (buffer.CANrx_callback != nullptr) {
        message.ident &= CAN_SFF_MASK;
        buffer.CANrx_callback(buffer.object, &message);
      }
      break;
    }
  }
}

}  // namespace io_board
