# Bench log

**Empty on purpose.** Nothing has been measured yet. Only real readings belong here.

## Setup

| | |
| --- | --- |
| Date | |
| ESP32 board | |
| INA226 module, marking on the shunt | |
| Multimeter, and its accuracy from the manual | |
| Supply and load | |
| Room temperature | |

## Before power is connected

- [ ] Multimeter in continuity mode: no short between 3V3 and GND, nor between battery + and battery -.
- [ ] `kShuntMicroohm` and `kCells` in `src/config.h` match the parts.
- [ ] With the ESP32 on USB: VS of the INA226 against GND reads about 3.3 V. Reading: ____ V
- [ ] SDA and SCL idle at about 3.3 V. Readings: ____ V, ____ V
- [ ] The bench supply is set to a current limit.

## Voltage

Multimeter in DC volts, probes on `VBUS` and `GND` of the module, in parallel.

| Multimeter, V | Node, V | Error, mV | Error, % |
| --- | --- | --- | --- |
| | | | |
| | | | |
| | | | |

## Current

Multimeter in DC amperes **in series** with the load. Move the red lead to the current socket, start with
the highest range, and move it back afterwards: a meter left in the current socket is a short circuit
for the next voltage measurement.

| Multimeter, A | Node, A | Error, mA | Error, % |
| --- | --- | --- | --- |
| | | | |
| | | | |
| | | | |

## Calculation

```
error   = node - multimeter
error % = error / multimeter × 100
```

- The same error in volts or amperes in every row is an **offset**.
- The same error in percent in every row is a **gain** error, for example the tolerance of the shunt.
- An error smaller than the accuracy of the multimeter says nothing about the node.

## Photos and result

To be added.
