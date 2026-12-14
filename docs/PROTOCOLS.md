# STM32 Serial Protocols

This page documents every serial link the STM32F407 firmware uses, with the
exact message formats the code sends and accepts. Where this page and the code
disagree, the code wins; the parsers are in `Core/Src/uart_lora.c`,
`Core/Src/main.c`, `Core/Src/dispersion.c` and `Core/Src/console_io.c`.

For how these links fit into the whole system, see
[SYSTEM_OVERVIEW.md](SYSTEM_OVERVIEW.md).

| UART | Pins (TX / RX) | Baud | Peer |
| --- | --- | --- | --- |
| USART1 | PB6 / PB7 | 9600 | Sabertooth 2x32 motor controller |
| USART2 | PA2 / PA3 | 115200 | USB-serial console (printf output, commands, test menu) |
| USART3 | PD8 / PD9 | 9600 | GPS receiver (NMEA) |
| UART4 | PC10 / PC11 | 230400 | SB ESP32 dispersion controller |
| UART5 | PC12 / PD2 | 921600 | Gateway ESP32 (LoRa radio bridge) |

All links are 8N1. All application messages are ASCII lines ending in `\r\n`.

---

## 1. UART5: LoRa command and telemetry link

The STM32 never talks to the radio directly. A gateway ESP32 on the robot
(firmware not in this repository) passes lines between UART5 and the LoRa
radio. On the other side of the radio a base station ESP32 passes them to the
[robot-lora-server](https://github.com/griffinMcConaha/robot-lora-server).

### 1.1 Framing of incoming lines

- A line ends at `\r` or `\n`.
- The gateway may wrap a line in a stream header: `S:<seq>:<payload>`.
  - Long messages may arrive in chunks: `S:<seq>:M:<chunk>` for middle chunks
    and `S:<seq>:E:<chunk>` for the last one. The STM32 joins the chunks and
    processes the joined text when the `E:` chunk arrives.
  - `<seq>` should go up by one per frame. A gap is counted and drops any
    half-built chunked message.
- **First-byte filter.** A line whose first byte is not `{` or one of
  `C S A M P E W D F B L R J T` (any case) is dropped up to the next newline.
  A line starting with `C` must start with `CMD:`. The filter only looks at
  the first byte of the whole line, so a line wrapped in `S:<seq>:` always
  passes it. In practice this means bare `X` (short RESET) and bare
  `VIBRATION ON`/`OFF` are dropped unless wrapped; `RESET` and
  `TEST VIBRATION ON` work either way.
- After unwrapping, state and manual commands are matched
  **case-insensitively**, with surrounding spaces trimmed. A leading `CMD:` is
  allowed and ignored. Waypoint commands are matched exactly (upper case).
- For state commands, anything after a comma is ignored (`AUTO,SALT:20` is
  treated as `AUTO`).
- A JSON object containing a `"cmd"` field is also accepted as a fallback
  (parsed in `main.c`), but every current sender uses the plain text forms
  below.

### 1.2 Commands (gateway → STM32)

**State commands**

| Command (short / long) | Effect | ACK |
| --- | --- | --- |
| `A` / `AUTO` | Request AUTO | `ACK:STATE:AUTO` |
| `M` / `MANUAL` | Request MANUAL | `ACK:STATE:MANUAL` |
| `P` / `PAUSE` | Request PAUSE | `ACK:STATE:PAUSE` |
| `E` / `ESTOP` | Request ESTOP (latched) | `ACK:STATE:ESTOP` |
| `X` / `RESET` | Clear a latched ESTOP and go to PAUSE | none from the parser; the next telemetry frame shows the new state |

The ACK means the command was parsed, not that the transition happened. The
state machine may refuse a transition (for example, anything but `RESET` while
in ESTOP). Check the state field of the next `T:` or `M:` frame.

**Manual drive commands.** Any manual drive command also requests MANUAL
state. In MANUAL, the motors stop if no drive command arrives for 750 ms.

| Command | Effect | ACK |
| --- | --- | --- |
| `F` / `FORWARD` | Both motors forward at 40% | `ACK:CMD:FORWARD` |
| `B` / `BACK` / `BACKWARD` | Both motors reverse at 35% | `ACK:CMD:BACK` |
| `L` / `LEFT` | Spin left (M1 −25%, M2 +25%) | `ACK:CMD:LEFT` |
| `R` / `RIGHT` | Spin right (M1 +25%, M2 −25%) | `ACK:CMD:RIGHT` |
| `S` / `STOP` | Stop both motors | `ACK:CMD:STOP` |
| `D:<drive>,<turn>[,S:<seq>]` | Joystick: drive and turn in percent (−100..100) | `ACK:CMD:DRIVE` |
| `J:<seq>,<drive>,<turn>` | Joystick with sequence number; ignored unless `<seq>` is newer than the last one | `ACK:S:<seq>` |
| `DRIVE THROTTLE:<d> TURN:<t>` (also `DRIVE:`, `STEER:`, `JOY`, `JOYSTICK`) | Long-form joystick | `ACK:CMD:DRIVE` |

The `S:<seq>` suffix on `D:` is accepted but not used for ordering; only `J:`
frames are checked for order. Joystick commands are slew-limited and mixed as
`M1 = drive + 0.4 × turn`, `M2 = drive − 0.4 × turn`, clamped to ±100%.

**Spreader test commands** (forwarded to the SB ESP32 on UART4, see section 2)

| Command | Effect | ACK |
| --- | --- | --- |
| `TEST SALT [<p>]` | Salt at `<p>`% (default 50), brine 0 | `ACK:TEST_SALT:<p>` |
| `TEST BRINE [<p>]` | Brine at `<p>`% (default 50), salt 0 | `ACK:TEST_BRINE:<p>` |
| `[TEST] AGITATOR ON` / `OFF` | Brine agitator | `ACK:AGITATOR:ON` / `:OFF` |
| `[TEST] THROWER ON` / `OFF` | Salt thrower | `ACK:THROWER:ON` / `:OFF` |
| `[TEST] RELAY ON` / `OFF` | Sabertooth power relay | `ACK:RELAY:ON` / `:OFF` |
| `[TEST] VIBRATION ON` / `OFF` | Vibration motor | `ACK:VIBRATION:ON` / `:OFF` |
| `ALLON` / `FULLON` | Turn all spreader outputs on | `ACK:ALLON` |

These also produce an earlier `ACK:CMD:<name>` from the parser.

**Demo mode** (indoor demo; drives timed straight/turn segments instead of GPS
waypoints)

| Command | ACK |
| --- | --- |
| `DEMOON` | `ACK:DEMOON` |
| `DEMOOFF` | `ACK:DEMOOFF` |

> **Not reachable over the radio in this version.** `uart_lora.c` has two
> command parsers. The one the radio uses (`lora_process_rx_byte()`) does not
> know `DEMOON`/`DEMOOFF`; they are only handled by
> `lora_accept_command_text()`, which is reached only through
> `LoRA_InjectCommandText()`, and nothing calls that. A `DEMOON` line from the
> radio is counted as invalid and gets no ACK, so demo mode cannot be turned
> on in this build without a code change.

**Waypoint upload**

A mission is uploaded in three steps: clear, add points, then load.

| Command | Meaning | ACK |
| --- | --- | --- |
| `WPCLEAR` | Clear the staging buffer, the current mission and the flash checkpoint | `ACK:WPCLEAR` |
| `WP:<idx>:<lat>,<lon>,<salt>,<brine>` | Put one waypoint at index `<idx>` | `ACK:WP:<idx>` |
| `WPLOAD:<n>` | Load the staged waypoints into the state machine | `ACK:WPLOAD:<n>` |

> **Batches and aliases are not handled on the radio path.** The second parser
> (`lora_accept_command_text()`, unreachable as described under Demo mode)
> also accepts `WPB:<start>:<lat>,<lon>,<salt>,<brine>[;...]` batches
> (ACK `ACK:WPB:<start>:<count>`) and the short aliases `WC`, `W:`, `WB:`,
> `WL:`. The line parser the radio uses accepts only the three commands in the
> table. The robot-lora-server's upload (`lora_bridge.js`) always sends
> `WPB:` batches (or `WB:` with `LORA_WP_USE_SHORT_ALIASES=1`) and waits for
> `ACK:WPB`, so with the firmware in this repository a server upload would
> time out at the first batch. Either the gateway/base station rewrote the
> lines, or the robot ran a different build; check before relying on it.

- `<lat>`, `<lon>` are decimal degrees. `<salt>`, `<brine>` are integer
  percentages (clamped to 0..100) to spread while heading to that waypoint.
- Up to 120 waypoints (`MAX_WAYPOINTS`), indices 0..119.
- `WPLOAD:<n>` only succeeds when `<n>` equals the number of staged waypoints
  (highest index + 1). A malformed line, an out-of-range index or a wrong count
  gets **no reply**; the sender should treat a missing ACK as a failure and
  retry. The server does this.
- Example:

  ```
  WPCLEAR
  WP:0:41.075123,-81.511456,40,60
  WP:1:41.075180,-81.511400,40,60
  WP:2:41.075240,-81.511350,0,0
  WPLOAD:3
  AUTO
  ```

### 1.3 Messages (STM32 → gateway)

Besides the ACK lines above, the STM32 sends these frames.

**`T:` full telemetry**, about every 650 ms in every state except MANUAL:

```
T:<STATE>,<lat>,<lon>,<yaw_deg>,<speed>,<fix>,<hdop>,<sats>,<m1>,<m2>,<salt>,<brine>
```

| Field | Meaning |
| --- | --- |
| `STATE` | `MANUAL`, `AUTO`, `PAUSE`, `ERROR` or `ESTOP` |
| `lat`, `lon` | GPS position, decimal degrees, 6 decimals |
| `yaw_deg` | Fused heading in degrees |
| `speed` | `|(m1 + m2) / 2| / 100`, a 0..1 drive level derived from motor commands, **not a measured speed** |
| `fix` | 1 if the GPS has a fix |
| `hdop` | GPS horizontal dilution of precision |
| `sats` | Satellites in use |
| `m1`, `m2` | Motor commands, percent (−100..100) |
| `salt`, `brine` | Current dispersion commands, percent |

**`M:` manual telemetry**, in MANUAL only. Checked every 300 ms and sent when
a value changed, or at least every 1200 ms:

```
M:<yaw_deg>,<m1>,<m2>,<imu_ok>,<gps_ok>,<lora_ok>,<degraded>
```

The last four fields are 0/1 health flags; `degraded` is 1 if any of the other
three is 0.

**`S:` state frame**, used as a heartbeat while the console test mode is
active:

```
S:<STATE>,<lat>,<lon>,0.0,<speed>,0,0.0,0
```

The zero fields are placeholders.

**`F:` fault frame**: the function `LoRA_SendFault()` builds
`F:<FAULT>,<ACTION>` (faults `NONE`, `IMU_TIMEOUT`, `GPS_LOSS`,
`MOTOR_FEEDBACK`, `BATTERY_COLD`, `PROXIMITY_WARN`, `PROXIMITY_CRIT`,
`DISPERSION_CLOG`, `GENERIC`; actions `PAUSE`, `ESTOP`, `LOG_ONLY`), but nothing
in the current firmware calls it, so `F:` frames are never sent.

Note that an outgoing `S:` state frame and the gateway's incoming `S:<seq>:`
stream wrapper share a prefix but travel in opposite directions.

---

## 2. UART4: SB ESP32 dispersion link

The STM32 tells the
[SB ESP32](https://github.com/griffinMcConaha/sb-esp32-code-DT10) how much salt
and brine to spread. That repository's README has the full command list and
its replies.

**STM32 → SB ESP32** (what this firmware sends)

| Line | When |
| --- | --- |
| `SALT:<s>,BRINE:<b>` | When the firmware sets a dispersion rate (per waypoint in AUTO, 0/0 when stopping, and for tests). A repeated identical rate is re-sent at most every 1.5 s |
| `STARTUP_BYPASS` | At boot (the firmware skips the spreader's 180 s startup agitation by default) and when entering test mode |
| `STARTUP_CHECK` | Only from the console, on request |
| `AGITATOR ON/OFF`, `THROWER ON/OFF`, `RELAY ON/OFF`, `VIBRATION ON/OFF` | Test commands from LoRa or the console |
| any text | `TEST SBESP <text>` / `TEST DISP <text>` from the console sends a raw line |

`Dispersion_SendPercentOnly()` would send a bare `<percent>` line, which the SB
ESP32 does not accept (it answers `STATUS:ERROR,BAD_CMD`). Nothing calls that
function.

**SB ESP32 → STM32** (what this firmware parses)

- `STATUS:OK...` / `STATUS:ERROR...` replies, including the startup-check
  states (`STARTUP_CHECK_STARTED`, `..._RUNNING`, `..._BYPASSED`,
  `STARTUP_REQUIRED`).
- `FLOW:SALT:<ml_min>,BRINE:<ml_min>,RPM:<rpm>,...` every 150 ms. The STM32
  reads the first three fields.

---

## 3. USART1: Sabertooth 2x32

Plain-text serial commands at 9600 baud, for example `M1: 1000`, `M2: -500`
(range −2047..2047), plus ramp settings and `getb`/`getc`/`gett` feedback
queries. `Core/Src/sabertooth.c` converts the firmware's percent commands to
this range. The Sabertooth must be set up for plain-text serial at 9600 baud.

## 4. USART3: GPS

Standard NMEA sentences at 9600 baud, parsed in `Core/Src/gps.c` for position,
fix, satellites and HDOP.

## 5. USART2: console

115200 baud on the USB-serial adapter. All `printf` output goes here.

- During the 10 s window after boot, typing `T` opens the test menu and `S`
  sends `STARTUP_BYPASS` to the spreader.
- `HELP` lists the console commands. They include the state commands
  (`AUTO`, `MANUAL`, `PAUSE`, `ESTOP`, `RESET`) and many `TEST ...` commands for
  motors, spreader, GPS, IMU, I2C scan, proximity, LoRa send/monitor and a
  mixed control shell (`CTRL` / `TC`).
- `TEST LORA <text>` sends a raw line out of UART5, and `TEST LORARX` shows
  what arrives there, which is the quickest way to check the radio link from
  the bench.
