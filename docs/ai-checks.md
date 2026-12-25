# How answers of the AI were checked

This project was written with an AI assistant (Claude). It is fast and sounds equally sure when it is
wrong, so claims about chips, protocols and autopilots were compared with the source, and then with a
test where that was possible. These are the cases where it mattered.

| What the AI said or assumed | What the source says | What the test shows |
| --- | --- | --- |
| "Send `BATTERY_STATUS` over UART and ArduPilot has the battery data" | `GCS_Common.cpp` of ArduPilot 4.7.3 sends this message, but has no `case` that receives it. It is only forwarded | The Lua script was added for this. In the simulator the message is forwarded either way, but ArduPilot shows 15.2 V as its own battery only with the script |
| "Betaflight has no DroneCAN" | Version 2026.12.2 has `src/main/io/dronecan` for GNSS, compass, airspeed and ESC, but nothing for a battery | Not tested |
| A test expected the charge of 10 s | The first sample is taken at 0.11 s and the last frame leaves at 9.51 s, so 9.4 s are counted | The test failed. The expectation was wrong, not the code |
| The node may take its system id from the heartbeat of the autopilot | ArduPilot forwards heartbeats of other aircraft too (`MAVLink_routing.cpp`) | A second reviewer showed it: after a foreign heartbeat the script dropped all data. The id is a setting now, with a test |
| "0 V is a measurement like any other" | `AP_BattMonitor_Backend.cpp` skips its voltage failsafe at 0 V | A loose `VBUS` wire was reported as healthy. Now it is unhealthy, with a test |
| "`RC_PROTOCOLS` keeps the simulator from opening its remote control port" | `AP_RCProtocol::new_input()` calls `update()` of every backend, whatever the parameter says | Found by reading, before the run |

Rules that came out of it:

- A number from a datasheet gets its section number, or it does not go into the code.
- Expected values in tests come from the datasheet or from another implementation, never from the
  output of the code under test.
- After the tests pass, the code is broken on purpose. A test that still passes is not a test.
- "The autopilot supports it" has to be found in the source of a released version.
