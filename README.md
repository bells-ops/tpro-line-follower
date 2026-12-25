# T PRO line follower

Firmware for our line-following robot (STM32 Black Pill F411CE). `src/main.cpp` is the complete code flashed to the robot.

## Files

| File | Contents |
|---|---|
| `src/main.cpp` | all robot code |
| `platformio.ini` | board, framework and pinned platform version |
| `LICENSE` | MIT |

## Dependencies

No third-party libraries. PlatformIO installs these automatically from `platformio.ini`.

| Dependency | Version |
|---|---|
| PlatformIO Core | 6.2.0 |
| Platform ststm32 | 20.0.0 |
| framework-arduinoststm32 | 4.30000.0 |
| toolchain-gccarmnoneeabi | 1.120301.0 |
| tool-openocd | 3.1200.7 |

## Build and flash

1. Install VS Code and the PlatformIO extension, then open this folder.
2. Connect an ST-Link V2 to the Black Pill (3V3, SWDIO, SWCLK, GND).
3. Run `pio run -e t_pro -t upload`.
