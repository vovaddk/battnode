# battnode

[![CI](https://github.com/vovaddk/battnode/actions/workflows/ci.yml/badge.svg)](https://github.com/vovaddk/battnode/actions/workflows/ci.yml)

**An ESP32 node that watches the battery of a drone and reports it to ArduPilot.**

It reads voltage and current from an INA226 over I2C, counts the charge used, warns about low
cells, and sends everything over UART as MAVLink 2. When the sensor or the autopilot stops
answering it says so, instead of repeating the last good value.

It is a tool for safety and maintenance. It only measures and reports. It never sends a command
to the aircraft.

C++17 · Arduino core for ESP32 · PlatformIO · MAVLink 2 · Lua for ArduPilot · pytest with pymavlink

> **No part of this has run on real hardware yet.** The logic is tested on a PC against a model of
> the sensor, and against the ArduPilot simulator. See [What has been checked](#what-has-been-checked).

## Try it without hardware

You need [uv](https://docs.astral.sh/uv/) and a C++17 compiler (`g++` or `clang++`).

```sh
uv sync
uv run pytest
```

The tests compile the same C++ core that the firmware uses, connect it to a register model of the
INA226 and let [pymavlink](https://github.com/ArduPilot/pymavlink), the reference implementation,
decode every byte that the node sends.

## How it works

```mermaid
flowchart LR
  B["Battery"] --> S["INA226"]
  S -- "I2C" --> D["ina226<br/>registers to mV and mA"]
  subgraph ESP32
    D --> T["battery<br/>charge, low voltage"]
    T --> N["node<br/>timing, health"]
    N --> M["mavlink<br/>frames, checksum"]
  end
  M -- "UART, BATTERY_STATUS" --> A["ArduPilot"]
  A -- "HEARTBEAT" --> N
  A --> L["battnode.lua"] --> BM["Battery monitor<br/>log and failsafes"]
  A -- "forwards" --> G["Ground station"]
```

| Path | What it is |
| --- | --- |
| [`lib/battcore`](lib/battcore/src) | All logic. No Arduino header, so it runs on a PC |
| [`src/main.cpp`](src/main.cpp) | I2C, UART and LED of the ESP32 |
| [`ardupilot/battnode.lua`](ardupilot/battnode.lua) | Hands the values to the battery monitor of ArduPilot |
| [`sim`](sim) | Register model of the INA226, written from the datasheet |
| [`tests`](tests) | Unit tests in C++, whole node and Lua script in Python |

Decisions that are easy to get wrong:

- **ArduPilot does not use a `BATTERY_STATUS` that it receives.** It forwards the message to the
  ground station and nothing more. The Lua script is what turns it into a battery monitor with
  logging and failsafes. The simulator check runs with and without it to show the difference.
- **The current is computed from the shunt voltage, not read from the current register.** The
  INA226 forgets its calibration when its supply dips, and then reports 0 A as if all was well.
  The node also reads the configuration back before each sample and notices such a reset.
- **`-1` means "not measured" in MAVLink.** A real current of -0.01 A is therefore sent as 0.
- **Old values are not repeated.** After 0.5 s without a good sample all fields are sent as unknown.
- **0 V is not a healthy battery.** ArduPilot ignores 0 V in its voltage failsafe. A loose wire to
  `VBUS` would switch that failsafe off without a word, so the monitor is marked as unhealthy. The
  same happens when the current is above the range of the shunt.
- **The system id is a setting, not learned.** ArduPilot also forwards heartbeats of other aircraft,
  and a node that follows them could report its battery under the wrong one.
- **A short dip is not a warning.** The voltage has to stay under 3.5 V (low) or 3.3 V (critical)
  per cell for 3 s, and rise 0.1 V above the limit to clear it.
- **ArduPilot adds up the charge used, not the node.** A restart of the node in flight would otherwise
  make a half-empty pack look full.

More: [datasheet notes](docs/datasheet-notes.md) ·
[ArduPilot, PX4 and Betaflight compared](docs/autopilots.md) ·
[how answers of the AI were checked](docs/ai-checks.md) ·
[bench log](docs/bench-log.md)

## Wiring

```mermaid
flowchart LR
  P["Battery +<br/>at most 8S"] --> F["Fuse"] --> IP["IN+"]
  subgraph INA["INA226 module"]
    IP --- SH["shunt"] --- IM["IN-"]
    VB["VBUS"]
    VS["VS"]
    SDA["SDA"]
    SCL["SCL"]
    G1["GND"]
  end
  IM --> LO["Load +"]
  IM --- VB
  E3["ESP32 3V3"] --- VS
  E21["ESP32 GPIO21"] --- SDA
  E22["ESP32 GPIO22"] --- SCL
  E17["ESP32 GPIO17 (TX)"] --> TR["TELEM RX"]
  TT["TELEM TX"] --> E16["ESP32 GPIO16 (RX)"]
  GND["Common ground"] --- G1
  GND --- EG["ESP32 GND"]
  GND --- TG["TELEM GND"]
  GND --- LM["Load - and battery -"]
```

| Connection | Level | Why |
| --- | --- | --- |
| Battery to `IN+`, `IN-`, `VBUS` | 0 to 36 V | Recommended maximum. Damage is possible above 40 V |
| `VS` of the INA226 | **3.3 V, not 5 V** | With 5 V it needs 3.5 V for a logic 1, more than the ESP32 gives. The pull-ups of the module would also put 5 V on the ESP32 |
| `SDA`, `SCL` | 3.3 V | ESP32 pins take at most VDD + 0.3 V |
| `TX`, `RX` of the TELEM port | 3.3 V | Common on Pixhawk boards. Check the page of your autopilot |
| `VCC` of the TELEM port | 5 V | Only to the 5 V input of the ESP32 board, never to a pin, and not together with USB |

The largest current depends on the shunt, because the INA226 measures up to 81.92 mV:

| Marking on the shunt | Resistance | Largest current | `kShuntMicroohm` |
| --- | --- | --- | --- |
| R100 | 0.1 Ω | 0.8 A | 100000 |
| R010 | 0.01 Ω | 8 A | 10000 |
| R002 | 0.002 Ω | 41 A | 2000 |

This is the limit of the measurement. The shunt, the traces and the connectors of a small module
can overheat long before. Start with a bench supply that limits the current.

Set the shunt, the number of cells, the system id and the pins in [`src/config.h`](src/config.h), then:

```sh
pip install platformio
pio run -t upload
pio device monitor
```

The first build downloads about 1.6 GB of compilers and libraries.

The LED is on when all is well. It blinks slowly without an autopilot, and fast with a low battery or
a current above the range. It is off when the sensor does not answer or measures no battery.

On the autopilot, for a node on the port `SERIAL2`:

| Parameter | Value |
| --- | --- |
| `SERIAL2_PROTOCOL` | 2 (MAVLink 2) |
| `SERIAL2_BAUD` | 115 |
| `SCR_ENABLE` | 1 |
| `BATT_MONITOR` | 29 (Scripting) |
| `MAV_SYSID` | The same as `kSystemId`, usually 1. `SYSID_THISMAV` before version 4.7 |

Copy `ardupilot/battnode.lua` to `APM/scripts` on the SD card and reboot. It cannot run next to
another script that receives MAVLink messages, because all scripts share one queue.

**This alone does not protect the aircraft.** The low battery warning of the node only reaches its LED
and the ground station. What the aircraft does is decided by ArduPilot, and by default it does nothing:
set `BATT_LOW_VOLT`, `BATT_CRT_VOLT`, `BATT_FS_LOW_ACT` and `BATT_FS_CRT_ACT` for your aircraft.

## What has been checked

| Part | On a PC | In the ArduPilot simulator | On hardware |
| --- | --- | --- | --- |
| Conversion of the registers | Example from the datasheet | not relevant | **no** |
| MAVLink frames | Byte for byte the same as pymavlink | yes | **no** |
| Voltage, current and charge in ArduPilot | not relevant | yes | **no** |
| Lost sensor, loose wire, current above the range | With the sensor model | yes, ArduPilot reports the battery as unhealthy | **no** |
| Silent node | not relevant | yes, the same | **no** |
| Low battery | With the sensor model | yes, the failsafe of ArduPilot acts | **no** |
| Lua script | Lua 5.3 with stand-ins for ArduPilot | yes | **no** |
| Firmware for the ESP32 | Compiles and links for `esp32dev`: 313 KB of flash, 25 KB of RAM. Never started | not relevant | **no** |
| I2C timing, UART levels, noise | not possible | not possible | **no** |
| Accuracy against a multimeter | not possible | not possible | **no**, see the [bench log](docs/bench-log.md) |

The simulator runs ArduPilot itself, but it talks to the C++ core on the PC over a local connection.
The ESP32, its UART and the INA226 are not part of it.

The run was made with ArduCopter 4.7.4-beta1 for Windows. One address in a temporary copy of that
program was changed, so that it does not open the UDP port of a simulated remote control. To repeat it,
use a [ready-made build for Windows](https://firmware.ardupilot.org/Tools/MissionPlanner/sitl/CopterStable/)
(`ArduCopter.elf` and all `.dll` files, about 19 MB) or one that you built yourself:

```sh
uv run python scripts/sitl_check.py path/to/ArduCopter.elf
```

## Limits

- The sensor model was written by the same project as the driver. Both follow the datasheet, but a
  misread sentence could be in both.
- Only the voltage of the whole pack is measured. One weak cell stays hidden behind the average.
- The voltage limits are for LiPo cells and are not corrected for the load.
- The node does not know the capacity of the pack, so it sends no percentage. Set `BATT_CAPACITY` in
  ArduPilot, which then works it out.
- The charge used in the MAVLink message starts at zero with every start of the node.
- The parser reads MAVLink 2 only and does not check signatures. Whoever can write to the UART can
  make the node believe that an autopilot is there. Only the LED and the serial output depend on it.
- An autopilot that requires MAVLink signing has not been considered. The node does not sign.
- If all you need is an INA226 near the autopilot, you do not need this project: ArduPilot reads the
  chip itself (`BATT_MONITOR = 21`).

## Next steps

1. DroneCAN `BatteryInfo` over the CAN controller of the ESP32, which ArduPilot reads without a script.
2. A log on a microSD card over SPI.
3. Calibration factors from the measurements in the bench log.

[flightbox](https://github.com/vovaddk/flightbox) looks at the same battery from the other end: it
finds aged and drained packs in the flight log afterwards.

## Development

```sh
uv run ruff check . && uv run ruff format --check .
uv run pytest
SANITIZE=1 uv run pytest tests/test_core.py   # Linux and macOS
pio run
```

CI runs the tests and builds the firmware. The simulator check is started by hand.

MIT licence.
