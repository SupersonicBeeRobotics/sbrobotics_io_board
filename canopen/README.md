# CANopen

The CAN side of the IO board, shared by the Blue Pill and the simulated IO board. It connects [CANopenNode](https://github.com/CANopenNode/CANopenNode) to `board_logic`.

- **io_board.eds**: The object list. Change this file, then run `generate.sh`
- **OD.c, OD.h**: Generated, do not edit
- **can_board**: Connects the objects to the board logic

## Messages

Node 10, 500 kbit/s. Motor order: front left, front right, back left, back right.

| ID | Direction | Content |
|---|---|---|
| 0x20A | to board | Controlword of motors 1 to 4 |
| 0x30A, 0x40A | to board | Target speeds of motors 1, 2 and 3, 4 |
| 0x50A | to board | Bit 0 horn, bit 1 lights |
| 0x18A | from board | Statusword of motors 1 to 4 |
| 0x28A, 0x38A | from board | Speeds of motors 1, 2 and 3, 4 |
| 0x48A, 0x68A | from board | Positions of motors 1, 2 and 3, 4 |
| 0x08A | from board | Emergency message with the motor number |
| 0x70A | from board | Heartbeat every 100 ms |

Speeds are in 0.001 rad/s, positions in pulse edges, 90 per wheel turn. The other messages are sent every 10 ms. That uses about a quarter of the bus.

Controlword and statusword work as in CiA 402: `0x06`, `0x07`, `0x0F` to enable, `0x80` to reset a fault. The board does not claim to follow the full standard.

The PI values can be changed while running, in object `0x2001`. They are lost at power off.

> Note: When the messages change, raise the upper half of the revision in `0x1018`. The ROS driver refuses a board with another one.
