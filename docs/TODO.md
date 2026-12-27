# IO board TODO

One Blue Pill (STM32F103C8T6) controls the whole robot base: four motors, the horn and the lights. The same board logic also runs as a simulated IO board on Linux. The simulator comes first, the Blue Pill firmware after it.

## Decided

- One board for all four motors, horn and lights. No ESP32, no gateway, no micro-ROS.
- CANopen with CANopenNode, one device, node ID 10, bitrate configurable (500 kbit/s today).
- Motor drivers: four ZS-X11H V2 with PWM speed, direction, stop and SC speed pulses.
- PC side: Kvaser Leaf Light v2 through SocketCAN. The Linux driver is `kvaser_usb`.
- Bare metal, C++17, STM32 HAL. No FreeRTOS without a concrete need.
- The board logic is shared, not simulator code: the same C++17 source files are compiled for Linux and for the Blue Pill. No STM32 HAL, no heap, no exceptions and no `std::map` in it. CANopenNode itself is C.
- Code style: Google C++ style with `#pragma once` instead of header guards. Generated STM32CubeMX files stay as they are.
- Safety is enforced on the board, not in ROS. It does not replace a hardware emergency stop.
- Kinematics, odometry and navigation stay on the PC.
- This repository stays the home of the firmware. No separate `comb_firmware`.

## Shared and separate parts

| Part | Blue Pill | Simulation |
|---|---|---|
| Board logic: speed control, pulses to speed and position, limits, timeout, faults, horn, lights | shared | shared |
| ZS-X11H rules: direction, brake and stop levels, order when reversing | shared | shared |
| CANopen object dictionary | shared | shared |
| CAN connection | STM32 CAN | SocketCAN on `vcan0` |
| Inputs and outputs | timers and pins | simulated drives, connected to the Gazebo wheels |

## ZS-X11H behaviour in the current firmware

Read from the code in `Core/`. Keep it as the starting point and confirm it on the hardware.

- PWM: about 10 kHz, 8 bit (0 to 255), on PA10.
- Direction: high is forward, low is reverse.
- Brake: high brakes. The current firmware brakes whenever the speed is 0.
- Stop: low disables the drive.
- SC pulses: both edges are counted, 90 edges per wheel turn.
- Command timeout: 150 ms, then speed 0 and brake.
- Speed table: measured from 0.05 m/s (PWM 1) to 4.4 m/s (PWM 255) at 29.4 V. The new board logic does not need it: it starts from a straight line and the PI control corrects the rest. The simulated drive uses the measured values.

Change in the new logic:

- [ ] Brake has no pins in the table below. Four more outputs are needed, or one shared by all motors
- [x] The drive is enabled right after boot. It must start disabled
- [x] Direction changes at once, also at speed. Slow down first
- [x] The wheels are 6.5 inch, so the radius is 8.255 cm. The current firmware uses 8.5 cm. The new board logic works in rad/s only and the radius stays in ROS. The speed table was measured with 8.5 cm, so convert it with 8.5
- [x] The RPM formula gives about 1.5 times the real value. The speed in m/s is not affected

## 1. Simulated IO board

- [x] Board logic without any STM32 code: four motors, horn, lights (`board_logic/`)
- [x] PI speed control per motor: anti-windup, output limit, acceleration limit, deadband, safe reversal
- [x] Speed and relative position from SC pulses. Direction is assumed from the command and must be reported as such
- [x] Safety: start disabled, explicit enable, command timeout, latched faults, no restart by itself when communication returns
- [x] Object dictionary and EDS file (`canopen/`)
- [x] Linux program on `vcan0`, connected to the Gazebo wheels (`simulated_board/`)
- [x] Unit tests: control, pulse overflow, limits, direction change, timeout, faults, unit conversion, invalid input
- [x] Drive Comb in simulation over CAN

## 2. Blue Pill firmware

- [ ] Build with CMake, Ninja and the ARM GNU Toolchain; flash with ST-Link and OpenOCD
- [x] Check flash (64 KB) and RAM (20 KB) with CANopenNode. Board logic and CANopen need about 14 KB of flash and 5 KB of RAM, without the STM32 HAL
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

- Four axes on one device with standard CiA 402 objects, each axis offset by 0x800.
- Velocity mode only. Do not claim CiA 402 compliance.
- Per axis: controlword 0x6040, statusword 0x6041, target velocity 0x60FF, actual velocity 0x606C, position 0x6064.
- Horn and lights: digital outputs 0x6200.
- [x] The ROS side is a small plugin in `sbrobotics_control`. The general CANopen package for `ros2_control` is not in the Lyrical package list
- [x] Bus load: at most 115 of 500 kbit/s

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

- [ ] Tune the PI values, the acceleration and the braking in `board_logic/include/io_board/config.h`. They are only tested with a simulated drive
- [ ] SC voltage, polarity and pulses per wheel turn. The current firmware uses 90
- [ ] Whether the speed input reaches full speed with a 3.3 V PWM signal, and which PWM frequency it accepts
- [ ] Active level of the direction and stop inputs
- [ ] What the motors do while the Blue Pill resets
- [ ] Pulse rate at low speed, to choose between measuring pulse length and counting pulses. Start with a 100 Hz control loop
