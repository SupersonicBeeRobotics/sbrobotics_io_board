# Simulated IO board

The IO board as a Linux program, with the same board logic and CANopen code as the Blue Pill. It drives the wheels of a Gazebo model, or simulated wheels of its own.

## Usage

`comb_simulation` starts it with `can_interface:=vcan0`. To run it without Gazebo:

```bash
ros2 run sbrobotics_simulated_io_board simulated_board vcan0
candump vcan0
```

It prints when the motors, horn or lights change.

> Note: Killed with `kill -9`, it cannot stop the wheels in Gazebo. On the real board, the watchdog will do that.
