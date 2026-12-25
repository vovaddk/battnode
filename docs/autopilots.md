# ArduPilot, PX4 and Betaflight: how to give them battery data

All three are firmware for flight controllers, and partly run on the same boards. They differ in what
they are made for and in how other devices talk to them. Checked in the source of the versions named
below, in December 2026.

| | ArduPilot 4.7.3 | PX4 1.18.0 | Betaflight 2026.12.2 |
| --- | --- | --- | --- |
| Made for | Copters, planes, rovers, boats, submarines. Missions and many sensors | The same range, popular in research and industry | FPV quadcopters flown by hand |
| Main protocol | MAVLink | MAVLink outside, uORB topics inside | MSP. MAVLink for telemetry |
| Receives MAVLink `BATTERY_STATUS` | Forwards it, does not use it | **Uses it** as a battery | No |
| Battery over DroneCAN | Yes, `BATT_MONITOR = 8` | Yes | No. Its DroneCAN driver covers GNSS, compass, airspeed and ESC |
| Other ways in | Lua script, `BATT_MONITOR = 29`. INA226 on its own I2C bus, `BATT_MONITOR = 21` | Its own INA226 driver | Voltage from its ADC or the ESC. Current also over MSP |

## The three protocols

**MAVLink** is a stream of messages over UART or a radio. Each frame carries a system id (the
aircraft) and a component id (the part of it), so several devices share one link. A receiver only
accepts a message when both sides have the same definition, because a byte derived from the
definition (`CRC_EXTRA`) goes into the checksum.

**DroneCAN** runs on a CAN bus: two wires for all devices, and the hardware resolves collisions and
detects errors. A battery publishes `BatteryInfo` and whoever is interested listens. CAN frames carry
8 bytes, so longer messages are split.

**MSP** is a question and answer protocol over UART. The other side asks for `MSP_ANALOG` or
`MSP_BATTERY_STATE` and Betaflight answers. It was made for the configurator and for displays.

## What this means for battnode

- **ArduPilot**: works through [`battnode.lua`](../ardupilot/battnode.lua). DroneCAN is the next step
  because it needs no script.
- **PX4**: should accept the messages as they are, when the node has the same system id. This has not
  been tried. Three differences are visible in the source. PX4 derives its warning only from
  `battery_remaining`, which battnode does not know. It takes an unknown voltage as 0 V of a connected
  battery. And it counts the filled cell voltages, so the whole pack looks like one cell.
- **Betaflight**: does not take a voltage from outside. The node could only read data from it.

Sources:
[`GCS_Common.cpp`](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/GCS_MAVLink/GCS_Common.cpp),
[`AP_BattMonitor_Params.cpp`](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.3/libraries/AP_BattMonitor/AP_BattMonitor_Params.cpp),
[`mavlink_receiver.cpp`](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/mavlink/mavlink_receiver.cpp),
[`voltage.h`](https://github.com/betaflight/betaflight/blob/2026.12.2/src/main/sensors/voltage.h),
[`current.h`](https://github.com/betaflight/betaflight/blob/2026.12.2/src/main/sensors/current.h),
[`io/dronecan`](https://github.com/betaflight/betaflight/tree/2026.12.2/src/main/io/dronecan).
