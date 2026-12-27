#pragma once

#include "301/CO_driver.h"

namespace io_board {

// Passes all waiting messages of the CanPort to the CANopen stack.
void ReceiveCanMessages(CO_CANmodule_t* module);

}  // namespace io_board
