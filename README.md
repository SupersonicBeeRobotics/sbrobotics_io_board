# SB Robotics firmware

The STM32CubeIDE project and CubeMX configuration target an STM32F103C8. This revision runs one wheel per controller, selecting the wheel identity through GPIO. Core/Src contains the CAN command loop, wheel feedback and driver control. Board contains the original circuit design. The hardware protocol is proprietary CAN. A centralized CANopen controller remains a proposed hardware migration.
