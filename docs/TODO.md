# IO board TODO

One Blue Pill (STM32F103C8T6) controls the whole robot base: four motors, the horn and the lights. The same board logic also runs as a simulated IO board on Linux. The simulator comes first, the Blue Pill firmware after it.

## Decided

- One board for all four motors, horn and lights. No ESP32, no gateway, no micro-ROS.
- CANopen with CANopenNode, one device, node ID 10, bitrate configurable (500 kbit/s today).
- Motor drivers: four ZS-X11H V2 with PWM speed, direction, stop and SC speed pulses.
- PC side: Kvaser Leaf Light v2 through SocketCAN. The Linux driver is `kvaser_usb`.
- Bare metal, C++17, STM32 HAL. No FreeRTOS without a concrete need.
- Safety is enforced on the board, not in ROS. It does not replace a hardware emergency stop.
- Kinematics, odometry and navigation stay on the PC.
- This repository stays the home of the firmware. No separate `comb_firmware`.

## 1. Simulated IO board

- [ ] Board logic without any STM32 code: four motors, horn, lights
- [ ] PI speed control per motor: anti-windup, output limit, acceleration limit, deadband, safe reversal
- [ ] Speed and relative position from SC pulses. Direction is assumed from the command and must be reported as such
- [ ] Safety: start disabled, explicit enable, command timeout, latched faults, no restart by itself when communication returns
- [ ] Object dictionary and EDS file
- [ ] Linux program on `vcan0`, connected to the Gazebo wheels
- [ ] Unit tests: control, pulse overflow, limits, direction change, timeout, faults, unit conversion, invalid input
- [ ] Drive Comb in simulation over CAN

## 2. Blue Pill firmware

- [ ] Build with CMake, Ninja and the ARM GNU Toolchain; flash with ST-Link and OpenOCD
- [ ] Check flash (64 KB) and RAM (20 KB) with CANopenNode before anything else
- [ ] PWM, pulse capture, direction, stop, horn and light outputs
- [ ] Hardware watchdog, safe behaviour on reset and CAN bus-off
- [ ] Replace the current CAN filter. It compares only two bits of the message ID, so the front-right board would accept the light frame 0x31 as a speed command

## 3. Hardware bring-up

Wheels off the ground, one step at a time. Never mark a step as passed without running it.

- [ ] Board alone, no motors
- [ ] CAN communication
- [ ] PWM, direction and stop signals on a scope
- [ ] SC pulses: voltage, polarity, pulses per turn
- [ ] One motor open loop, then closed loop
- [ ] Four motors together
- [ ] Unplug CAN, trigger the watchdog, recover from faults
- [ ] ROS 2 integration

## CANopen

- Four axes on one device with standard CiA 402 objects, each axis offset by 0x800. The `canopen_402_driver` package of ROS 2 Lyrical supports this through its channel number.
- Velocity mode only. Do not claim CiA 402 compliance.
- Per axis: controlword 0x6040, statusword 0x6041, target velocity 0x60FF, actual velocity 0x606C, position 0x6064.
- Horn and lights: digital outputs 0x6200.
- [ ] The package that connects CANopen to `ros2_control` is not in the Lyrical package list. Build it from source, or write a small plugin in `sbrobotics_control`
- [ ] Calculate the bus load for the final messages

## Pins to settle

| Function | Proposal A | Proposal B | Check |
|---|---|---|---|
| PWM | PA6, PA7, PB0, PB1 | same | Timer 3, four channels |
| SC pulses | PA0 to PA3 | PB6 to PB9 | PA0 to PA3 are not 5 V tolerant. PB6 to PB9 are, and Timer 4 can capture all four |
| CAN | PB8, PB9 | PA11, PA12 | The current board uses PA11 and PA12. They are shared with the Blue Pill USB connector |
| Direction | PB12 to PB15 | same | |
| Stop | PA4, PA5, PB10, PB11 | same | One per motor. Motors must stay off during reset |
| Lights, horn | not assigned | PA8, PA9 | Through a transistor or relay |

Proposal B is preferred: the SC inputs tolerate 5 V, and CAN stays where it is wired today.

## Measure on the hardware, do not assume

- [ ] SC voltage, polarity and pulses per wheel turn. The current firmware uses 90
- [ ] Whether the speed input reaches full speed with a 3.3 V PWM signal, and which PWM frequency it accepts
- [ ] Active level of the direction and stop inputs
- [ ] What the motors do while the Blue Pill resets
- [ ] Pulse rate at low speed, to choose between measuring pulse length and counting pulses. Start with a 100 Hz control loop
