# Robotic Anti-Icing System (RAIS): STM32 Robot Controller

Firmware for the main controller of RAIS, a small ground robot that drives a
planned route and spreads salt and brine on walkways. Built as a University of
Akron ECE senior design project (team DT10).

This board is the robot's "brain". It runs the state machine (MANUAL, AUTO,
PAUSE, ERROR, ESTOP), reads the IMU, GPS and ultrasonic sensors, drives the
motors through a Sabertooth controller, follows GPS waypoints, tells the
spreader how much to dispense, and exchanges commands and telemetry with the
backend server over LoRa.

## The three repositories

| Repository | Role |
| --- | --- |
| **Senior-Design-Project-DT10** (this repo) | STM32F407 robot controller |
| [sb-esp32-code-DT10](https://github.com/griffinMcConaha/sb-esp32-code-DT10) | ESP32 salt/brine dispersion controller |
| [robot-lora-server](https://github.com/griffinMcConaha/robot-lora-server) | Node.js backend: path planning, missions, safety supervision, dashboard |

Start with **[docs/SYSTEM_OVERVIEW.md](docs/SYSTEM_OVERVIEW.md)** for the block
diagram and how a mission flows from the app to the robot and back.
**[docs/PROTOCOLS.md](docs/PROTOCOLS.md)** has every serial message format this
firmware speaks. **[README_DETAILED.md](README_DETAILED.md)** covers the
firmware internals.

## Hardware

| Part | Connection |
| --- | --- |
| STM32F407VGT6 board (the pin map matches an STM32F4DISCOVERY: LEDs LD3–LD6 on PD12–PD15, user button B1 on PA0) | — |
| Sabertooth 2x32 motor controller, plain-text serial mode | USART1 PB6 TX / PB7 RX, 9600 |
| USB-serial adapter for the console | USART2 PA2 TX / PA3 RX, 115200 |
| GPS receiver (NMEA) | USART3 PD8 TX / PD9 RX, 9600 |
| SB ESP32 dispersion controller | UART4 PC10 TX / PC11 RX, 230400 |
| Gateway ESP32 with LoRa radio | UART5 PC12 TX / PD2 RX, 921600 |
| ICM-20948 IMU (with AK09916 magnetometer) | I2C1 PB8 SCL / PB9 SDA, 100 kHz |
| Left HC-SR04-style ultrasonic sensor | trigger PE10, echo PE11 |
| Right HC-SR04-style ultrasonic sensor | trigger PB0, echo PB1 |
| Emergency stop | B1 user button (PA0), or any button wired to it |

The authoritative pin and peripheral setup is `Robotic Anti-Icing System.ioc`.
The GPS module model and the LoRa radio module are not named in this repo.

## Building and flashing

Tools: **STM32CubeIDE** (the project uses the STM32Cube FW_F4 V1.28.3 HAL
package) and an ST-LINK (built into the Discovery board).

1. Clone the repo and open the folder as an existing STM32CubeIDE project
   (File → Import → Existing Projects into Workspace).
2. **Restore the startup file.** `.gitignore` excludes `*.s`, so
   `Core/Startup/startup_stm32f407vgtx.s` is not in the repository and a fresh
   clone will not link. Either:
   - open `Robotic Anti-Icing System.ioc` and run *Project → Generate Code*
     (commit or back up your work first, since generation rewrites the
     CubeMX-managed parts of `main.c`), or
   - create a throwaway STM32CubeIDE project for the STM32F407VGTx and copy
     its `Core/Startup/startup_stm32f407vgtx.s` into this project.
3. Build the `Debug` or `Release` configuration (both are created by the IDE;
   build output folders are not committed).
4. Flash and run with the ST-LINK (Run → Debug, or Run).
5. Open a serial terminal on the console UART at 115200 8N1 to watch the boot log.

## What happens at power-up

1. Peripherals, console and I2C come up; the I2C bus is scanned.
2. The hardware watchdog starts (about 4 s timeout; see `README_DETAILED.md`).
3. Sensors, state machine, motors (stopped), proximity, dispersion and LoRa
   are initialised. A saved mission checkpoint, if any, is restored from flash.
4. The IMU is calibrated (keep the robot still for a few seconds).
5. The firmware waits up to 10 s for a GPS fix.
6. A 10 s window opens on the console: type `T` for the test menu, or `S` to
   tell the spreader to skip its startup check.
7. The spreader is told to skip its 180 s startup agitation
   (`STARTUP_BYPASS`), and the main loop starts in **PAUSE**.

## Robot states

| State | Motors | Notes |
| --- | --- | --- |
| `PAUSE` | stopped | Boot state and safe idle |
| `MANUAL` | from remote drive commands | Stops if no drive command for 750 ms |
| `AUTO` | GPS waypoint following with simple obstacle bypass | Goes to PAUSE when the last waypoint is reached; goes to ERROR if an obstacle is closer than 10 cm |
| `ERROR` | stopped | Can go straight to MANUAL, AUTO or PAUSE |
| `ESTOP` | stopped | Latched. Only `RESET` clears it, which goes to PAUSE |

State changes come from LoRa commands, the console, the ESTOP button and the
mission logic. LEDs: red (LD5) for ESTOP/ERROR, orange (LD3) when IMU or GPS is
degraded, green (LD4) otherwise.

## Repository layout

| Path | Contents |
| --- | --- |
| `Core/Src`, `Core/Inc` | All application code (one `.c`/`.h` pair per module) |
| `Drivers/` | ST HAL and CMSIS (vendor code, unchanged) |
| `Robotic Anti-Icing System.ioc` | CubeMX pin and peripheral configuration |
| `STM32F407VGTX_FLASH.ld`, `STM32F407VGTX_RAM.ld` | Linker scripts |
| `.cproject`, `.project`, `.mxproject` | STM32CubeIDE project files |
| `docs/` | System overview and protocol reference |

Module summary (details in `README_DETAILED.md`):

| Module | Job |
| --- | --- |
| `main.c` | Boot sequence, main loop, LoRa command dispatch, telemetry timing |
| `robot_sm.c` | State machine and allowed transitions |
| `robot_actions.c` | What each state does: waypoint navigation, manual hold timeout, demo mode |
| `mission.c` | Waypoint list and the flash mission checkpoint |
| `uart_lora.c`, `lora_contracts.h` | UART5 LoRa command parser, ACKs, telemetry frames |
| `dispersion.c` | UART4 link to the SB ESP32 |
| `sabertooth.c` | Motor controller commands and feedback |
| `imu_icm20948.c`, `heading_fusion.c` | IMU driver, calibration, heading fusion with GPS |
| `gps.c` | NMEA parser |
| `proximity.c` | Ultrasonic distance sensors |
| `system_health.c` | Sensor health flags, ESTOP latch, LEDs |
| `console_io.c`, `diagnostics.c` | Console commands, test menu, hardware tests |
| `mcu_protocol.h` | Unused draft of a multi-MCU packet protocol |

## Known limits

- The startup file is not committed (see Building).
- IMU or GPS loss is reported but does **not** stop the robot; only ESTOP
  does. The server's own fail-safes cover stale telemetry and weak GPS.
- Entering AUTO with no waypoints loaded waits 6 s, then creeps forward at 24%
  until an obstacle is closer than 10 cm. This was used for demos.
- Navigation is GPS-only (2 m arrival radius), so accuracy depends on the GPS
  module and sky view. Obstacle sensing is two forward ultrasonic sensors
  capped at 250 cm, with a fixed-time bypass manoeuvre.
- The telemetry `speed` field is derived from motor commands, not measured.
- Only one mission checkpoint is kept in flash (sector 11).

## License

MIT, see `LICENSE`.
