# SB Robotics IO Board

Firmware and board design of the IO board: the microcontroller between the robot computer and the robot hardware, connected over CAN. It drives the motors and will also control the horn, lights and other I/O on the robot base.

## Contents

- **board_logic/**: New board logic, shared by the Blue Pill and the simulated IO board. Not used by `Core/` yet
- **Core/**: Firmware sources (CAN command loop, wheel feedback, motor driver control)
- **Drivers/**: STM32 HAL and CMSIS
- **Board/**: Circuit design
- **sbrobotics_firmware.ioc**: STM32CubeMX configuration

## Build

Open the folder in STM32CubeIDE. The target is an STM32F103C8.

> Note: The current revision controls one wheel per board, selected by GPIO, with a custom CAN protocol.

## Roadmap

The plan for the simulated board, the new firmware and the hardware tests is in [docs/TODO.md](docs/TODO.md).

## License

MIT, see [LICENSE](LICENSE). Third-party code in `Drivers/` and STMicroelectronics files in `Core/` keep their own licenses and notices.
