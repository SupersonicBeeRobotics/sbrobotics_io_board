# Board logic

Everything the IO board decides by itself, without CAN, pins or Gazebo: speed control of the four motors, safe reversal, faults, horn and lights. The Blue Pill firmware and the simulated IO board use the same source files.

- **include, src**: The logic. No STM32 HAL, no heap, no exceptions
- **simulation**: A simulated ZS-X11H drive with its wheel
- **test**: Unit tests, run on the PC

Speeds are wheel speeds in rad/s. The wheel radius is only known to ROS.

## Test

Needs CMake and GoogleTest, both are in the dev container.

```bash
cmake -S board_logic -B build/board_logic && cmake --build build/board_logic -j
ctest --test-dir build/board_logic --output-on-failure
```

## Behaviour

- The motors start disabled and must be enabled.
- Speed commands must be repeated within 150 ms. Otherwise all motors stop.
- A driven wheel without pulses for 2 s stops all motors.
- After a fault, the motors only move again after a reset and a new enable.
- A wheel must almost stand still before its direction changes.
- Targets below 0.35 rad/s, about 0.03 m/s, count as zero.
- The horn stops without commands. The lights stay as they are.
