# RAIS System Overview

The Robotic Anti-Icing System (RAIS) is a small ground robot that drives a
planned route and spreads salt and brine as it goes. It was built as a
University of Akron ECE senior design project (team DT10).

The software is split across three repositories. This page explains how they
fit together. Each repository's README links back here.

| Repository | Runs on | Role |
| --- | --- | --- |
| [Senior-Design-Project-DT10](https://github.com/griffinMcConaha/Senior-Design-Project-DT10) | STM32F407 (bare-metal C, STM32 HAL) | Robot "brain": state machine, sensors, drive motors, navigation, safety, LoRa command/telemetry |
| [sb-esp32-code-DT10](https://github.com/griffinMcConaha/sb-esp32-code-DT10) | ESP32 (ESP-IDF, FreeRTOS) | Salt/brine ("SB") dispersion controller: turns percent commands into analog setpoints and reports flow/RPM |
| [robot-lora-server](https://github.com/griffinMcConaha/robot-lora-server) | Node.js 20 (Express, WebSocket, SQLite) | Backend: area setup, path planning, mission lifecycle, safety supervision, operator dashboard, LoRa bridge |

Three more pieces of the full system are **not** in these three repositories:

- **Gateway ESP32** on the robot, which bridges the STM32's UART5 to the LoRa radio.
- **Base station ESP32**, which bridges LoRa to Wi-Fi/HTTP and talks to the server.
  Its firmware lives in a separate teammate repository.
- The **mobile app** (`robot-app-main`), which talks to the server.

## Block diagram

```
                     ROBOT                                        OFF-ROBOT
 ┌──────────────────────────────────────────────┐
 │  GPS (USART3)   IMU ICM-20948 (I2C1)           │
 │  2x ultrasonic  Sabertooth 2x32 (USART1)       │
 │        \            |            /             │
 │       ┌──────────────────────────────┐         │
 │       │  STM32F407  (this repo:      │         │
 │       │  Senior-Design-Project-DT10) │         │
 │       └──────────────────────────────┘         │
 │        UART4 |230400          UART5 |921600    │
 │              v                      v          │
 │   ┌─────────────────────┐   ┌──────────────┐   │   LoRa 915 MHz   ┌──────────────┐   HTTP/Wi-Fi   ┌────────────────────┐   HTTP + WebSocket   ┌──────────────┐
 │   │ SB ESP32            │   │ Gateway ESP32│<──┼─────────────────>│ Base station │<──────────────>│ robot-lora-server  │<────────────────────>│ Mobile app / │
 │   │ (sb-esp32-code-DT10)│   │ (not in repo)│   │                  │ ESP32        │                │ (Node.js)          │                      │ web dashboard│
 │   └─────────────────────┘   └──────────────┘   │                  └──────────────┘                └────────────────────┘                      └──────────────┘
 │     DAC → spreader drives                      │
 │     GPIO → agitator, thrower, relay, vibration │
 │     pulse inputs ← flow meter, RPM encoder     │
 └──────────────────────────────────────────────┘
```

## How a mission flows end to end

1. **Operator sets up the area.** The app or the server's dashboard posts a base
   station point and a boundary polygon to `POST /api/input-area`. The server
   builds a coverage grid.
2. **Server plans the route.** `POST /api/path/plan` produces a lawn-mower style
   coverage path (or an A* goal path) inside the boundary, reduced to at most
   120 waypoints.
3. **Server pushes waypoints over LoRa.** The server sends a sequence of short
   text lines through the base station: `WPCLEAR`, then batched `WPB:` lines,
   then `WPLOAD:<n>`. (The STM32's radio parser in this repository only
   accepts single `WP:` lines; see the note in
   [PROTOCOLS.md](PROTOCOLS.md#12-commands-gateway--stm32).) The STM32 answers
   each line it accepts with an `ACK:` line and loads the waypoints into its
   state machine. Mission progress is
   checkpointed to on-chip flash when the robot changes state.
4. **Operator starts the mission.** `POST /api/mission/start` sends `AUTO`. The
   STM32 drives toward each waypoint using GPS position and fused heading, and
   tells the SB ESP32 the salt/brine percentages for the current waypoint.
5. **Telemetry comes back.** About every 650 ms the STM32 sends a compact
   `T:` frame (state, GPS, heading, motors, dispersion). The server marks covered
   grid cells, checks geofence/GPS/telemetry-freshness rules, and pushes updates
   to clients over WebSocket.
6. **Safety.** Any layer can stop the robot: the STM32's ESTOP latch (button or
   `ESTOP` command), the manual-drive dead-man timeout, the STM32 hardware
   watchdog, and the server's fail-safes (stale telemetry, geofence breach, weak
   GPS). An ESTOP stays latched until an explicit `RESET`.

## Message formats at each hop

| Hop | Transport | Format | Documented in |
| --- | --- | --- | --- |
| App ↔ server | HTTP JSON, WebSocket JSON | REST + `{event, payload}` | robot-lora-server `README.md` |
| Server ↔ base station | HTTP (direct on LAN, or base station polls the server) | Plain-text command lines; JSON status | robot-lora-server `README.md` |
| Base station ↔ gateway | LoRa 915 MHz, SF7, 125 kHz, CR 4/5 | `S:<seq>:M|E:<chunk>` framed text | robot-lora-server `src/contracts.js` |
| Gateway ↔ STM32 | UART5, 921600 8N1 | CR/LF-terminated ASCII lines | this repo, [`docs/PROTOCOLS.md`](PROTOCOLS.md) |
| STM32 ↔ SB ESP32 | UART4, 230400 8N1 | CR/LF-terminated ASCII lines | this repo, [`docs/PROTOCOLS.md`](PROTOCOLS.md), and sb-esp32-code-DT10 `README.md` |

The server's [`src/contracts.js`](https://github.com/griffinMcConaha/robot-lora-server/blob/main/src/contracts.js)
is the shared vocabulary for state names, command tokens, fault codes and
waypoint wire format. The STM32's [`Core/Inc/lora_contracts.h`](../Core/Inc/lora_contracts.h)
holds the matching firmware-side tokens.

## Robot states

The same five state names are used on every layer (the server adds `IDLE`
before it has heard from the robot).

| State | Meaning | Motors | How you leave it |
| --- | --- | --- | --- |
| `MANUAL` | Operator drives with joystick / arrow commands | Driven by remote commands; stop after 750 ms without a command | Any state command |
| `AUTO` | Follow loaded waypoints | Driven by navigation, with a simple obstacle bypass | `PAUSE`, `MANUAL`, `ESTOP`, mission complete (goes to `PAUSE`), obstacle closer than 10 cm (goes to `ERROR`) |
| `PAUSE` | Safe idle | Stopped | Any state command |
| `ERROR` | Recoverable fault | Stopped | `MANUAL`, `AUTO` or `PAUSE` |
| `ESTOP` | Emergency stop, latched | Stopped | Only `RESET`, which moves to `PAUSE` |
