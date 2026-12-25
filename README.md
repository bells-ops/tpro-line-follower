# T PRO line follower

Complete firmware for the T PRO line-following robot. This is the exact code flashed to the robot for the run.

## Robot

| Part | Value |
|---|---|
| Controller | STM32 Black Pill F411CE (WeAct) |
| Motor driver | TB6612FNG |
| Motors | 2 x N20 6 V 600 rpm |
| Wheels | 42 mm |
| Line sensor | TechGeeks ARC8, 8 analog channels, 120 mm ahead of the axle |
| Battery | 2S LiFePO4 (6.4 V) |
| Wheel spacing | 115 mm |

## Control

| Item | Value |
|---|---|
| Method | PD on the weighted line position from 8 sensors |
| Loop | fixed 2 ms (500 Hz) |
| Kp / Kd | 0.30 / 0.60 |
| Speed | full duty (BASE 1.00) |
| Junctions | 6 or more sensors on the line: drive straight |
| Finish | 6 or more sensors on the line for over 120 ms: stop |
| Line lost | spin toward the side the line was last seen; stop after 1.5 s |
| Battery cut-off | 6.2 V standing, 5.8 V driving |

## Files

| File | Contents |
|---|---|
| `src/main.cpp` | all robot code (the only source file) |
| `platformio.ini` | board, framework and pinned platform version |
| `LICENSE` | MIT |

## Dependencies

No third-party libraries. PlatformIO downloads everything below automatically from `platformio.ini`.

| Dependency | Version |
|---|---|
| PlatformIO Core | 6.2.0 |
| Platform ststm32 | 20.0.0 (pinned in `platformio.ini`) |
| framework-arduinoststm32 (STM32duino core) | package 4.30000.0 |
| toolchain-gccarmnoneeabi | package 1.120301.0 |
| tool-openocd (ST-Link upload) | package 3.1200.7 |

## Pins (v4 Maze Runners PCB)

| Signal | Pin |
|---|---|
| Sensors 1..8 (robot left to right) | PA1, PA2, PA3, PA4, PA5, PA6, PA7, PB0 |
| Left motor AIN1 / AIN2 / PWMA | PB13 / PB12 / PA15 |
| Right motor BIN1 / BIN2 / PWMB | PB15 / PA8 / PB3 |
| Driver STBY | PB14 |
| Start key | PA0 (Black Pill KEY) |
| Blue LED / red LED | PC13 / PB2 |
| Battery sense (divide by 3) | PB1 |

## Build and flash

1. Install VS Code and the PlatformIO extension.
2. Open this folder.
3. Connect an ST-Link V2 to the Black Pill (3V3, SWDIO, SWCLK, GND).
4. Run `pio run -e t_pro -t upload`.

## Use

1. Place the robot on the line and press KEY. It wiggles for about 2 s to calibrate. The blue LED stays on when calibration is done.
2. Press KEY again. The robot starts 1 s later.
3. Press KEY at any time to stop. The red LED turns on when the robot stops in the finish box.
