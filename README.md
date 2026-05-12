# AutoMapper / Checkpoint PathFinder

AutoMapper is MSP432P401R firmware for an autonomous RSLK robot. It explores an unknown area, uses a MaxSonar rangefinder to mark free and blocked grid cells, streams telemetry and map snapshots over BLE, and plans a return path to its starting checkpoint.

## Features

- Sonar obstacle detection with a MaxSonar analog rangefinder.
- 40x40 grid map with 6 inch cells and the start position at the center.
- Grid odometry that tracks `x`, `y`, and heading after timed moves and turns.
- BFS path planning for nearest-frontier exploration and return-to-start navigation.
- BLE UART commands, telemetry, and map dumps, plus USB serial debug output.
- Optional backup collision handling path using RSLK bumper switches.

## Hardware

- TI MSP432P401R LaunchPad
- RSLK robot chassis with two DC motors and motor driver
- MaxSonar analog rangefinder
- Adafruit Bluefruit LE UART Friend
- Battery pack and jumper wiring
- Optional USB backchannel serial connection
- Optional RSLK bumper switches

## Key Connections

| Function | MSP432 pins |
| --- | --- |
| Right/left motor PWM | `P2.6` / `P2.7` using `TA0.3` / `TA0.4` |
| Motor direction | `P5.4` left, `P5.5` right |
| Motor enable/sleep | `P3.6`, `P3.7` |
| MaxSonar analog output | `P4.4` / `ADC14 A9` |
| MaxSonar RX control | `P2.4`, held high for continuous ranging |
| BLE UART | `P9.6` RX from BLE TXO, `P9.7` TX to BLE RXI |
| BLE MOD/reset control | `P1.6` |
| USB debug UART | `P1.2`, `P1.3` |
| Optional bumpers | `P4.7`, `P4.6`, `P4.5`, `P4.3`, `P4.2`, `P4.0` |

## Build and Flash

This repository is a Code Composer Studio project for the MSP432P401R. The project metadata targets CCS 12.6.0, TI ARM compiler 20.2.7.LTS, and the XDS110 connection.

1. Open Code Composer Studio with MSP432 support installed.
2. Import `FinalProject` as an existing CCS project.
3. Build the `Debug` configuration.
4. Flash using `targetConfigs/MSP432P401R.ccxml`.
5. Calibrate `MOVE_ONE_CELL_MS`, `TURN_90_MS`, `MOTOR_DRIVE_DUTY`, and `MOTOR_TURN_DUTY` in `main.c` if needed (extra weight or different driving surfaces will change timings)

Current compile-time defaults in `main.c` enable autostart, sonar-only mode, and startup sonar testing:

```c
#define PATHFINDER_AUTOSTART 1
#define PATHFINDER_SONAR_ONLY_MODE 1
#define PATHFINDER_BUMPER_ONLY_MODE 0
#define PATHFINDER_TEST_SONAR 1
```

## Operation

On boot, the firmware initializes the 48 MHz clock, USB UART, BLE UART, motors, sonar, map, and odometry. With autostart enabled, the robot waits 15 seconds before moving, performs a four-direction sonar scan, explores reachable unknown cells, and then returns home when exploration completes or the sonar exploration timer expires.

BLE commands:

| Command | Behavior |
| --- | --- |
| `START` | Start or resume the mission. |
| `STOP` | Stop the motors and return to idle. |
| `STATUS` | Send state, pose, heading, and sonar distance. |
| `RESET_MAP` | Clear the map and reset odometry to the start. |
| `SHOW_MAP` / `TRANSMIT_MAP` | Dump the current grid over BLE and USB serial. |

Map output is wrapped in `MAP BEGIN` and `MAP END`.

| Symbol | Meaning |
| --- | --- |
| `?` | Unknown cell |
| `.` | Free cell |
| `#` | Obstacle |
| `S` | Start cell |
| `R` | Current robot position |

## Project Layout

- `main.c` - robot state machine, mission control, BLE commands, sonar mapping, and timing constants.
- `src/map.c` / `inc/map.h` - fixed-size grid map and map logging.
- `src/navigation.c` / `inc/navigation.h` - BFS frontier search and return-home path planning.
- `src/odometry.c` / `inc/odometry.h` - grid pose and heading updates.
- `src/sonar.c` / `inc/sonar.h` - MaxSonar ADC14 interface and obstacle thresholding.
- `src/Motor.c`, `src/Timer_A0_PWM.c` - motor direction, enable, and PWM control.
- `src/BLE_UART.c`, `src/EUSCI_A0_UART.c` - BLE command/telemetry and USB debug UART.