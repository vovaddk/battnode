# Datasheet notes

INA226: Texas Instruments [SBOS547C](https://www.ti.com/lit/ds/symlink/ina226.pdf), revised August 2026.
ESP32: Espressif [ESP32 Series Datasheet](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf), v5.3.

## Registers that the node uses

| Register | Section | Use |
| --- | --- | --- |
| `00h` Configuration | 7.1.1 | Written once, read back before every sample |
| `01h` Shunt voltage | 7.1.2 | Signed, 2.5 µV per step |
| `02h` Bus voltage | 7.1.3 | 1.25 mV per step, never negative |
| `FEh` Manufacturer ID | 7.1.9 | Must be `5449h` |
| `FFh` Die ID | 7.1.10 | Must be `226xh`. The last digit is the revision: table 7-1 lists `2260h` and `2261h` |

All registers have 16 bits, the high byte first (6.5.5.3).

## Configuration `4527h`

| Bits | Field | Value | Meaning |
| --- | --- | --- | --- |
| 15 | RST | 0 | No reset |
| 14 to 12 | reserved | 100 | As after power-on |
| 11 to 9 | AVG | 010 | 16 averages (table 7-3) |
| 8 to 6 | VBUSCT | 100 | 1.1 ms (table 7-4) |
| 5 to 3 | VSHCT | 100 | 1.1 ms (table 7-5) |
| 2 to 0 | MODE | 111 | Shunt and bus, continuous (table 7-6) |

A new result every 16 × (1.1 + 1.1) ms = 35.2 ms. The node reads every 100 ms.

## Formulas

```
bus voltage   = raw × 1.25 mV
shunt voltage = raw × 2.5 µV            (raw as a signed number)
current       = shunt voltage / shunt resistance
```

In whole numbers: `raw × 2500` is in nanovolt, and nanovolt divided by microohm is milliampere.

The example in section 6.5.1 and table 6-1 is a test in [`tests/test_core.cpp`](../tests/test_core.cpp):

| | Raw | Calculation | Result |
| --- | --- | --- | --- |
| Shunt | `1F40h` = 8000 | 8000 × 2.5 µV = 20 mV, 20 mV / 2 mΩ | 10 A |
| Bus | `2570h` = 9584 | 9584 × 1.25 mV | 11.98 V |
| Negative shunt | `8300h` = -32000 | -32000 × 2.5 µV | -80 mV |

## Why the calibration register is not used

The chip can compute the current itself: `CAL = 0.00512 / (Current_LSB × R)`, equation 1. But the
registers are volatile (6.5.4), and without `CAL` the current register stays at zero (6.5). After a
short dip of the supply the chip would report "0 A", which looks like a healthy idle aircraft. The
shunt voltage is right after every reset, and dividing it is one line of code.

## Limits that matter for the wiring

| Value | Source |
| --- | --- |
| Bus voltage 0 to 36 V, absolute maximum 40 V | INA226 5.5 and 5.1 |
| Shunt voltage ±81.92 mV | INA226 5.5 |
| Supply 2.7 to 5.5 V | INA226, features |
| Logic 1 on SDA and SCL from 0.7 × VS: 3.5 V at 5 V, 2.31 V at 3.3 V | INA226 5.5 |
| ESP32 input at most VDD + 0.3 V, logic 1 from 0.75 × VDD | ESP32 table 5-3 |

## Expected error of the chip alone

At room temperature, from section 5.5: gain error at most 0.1 %, shunt offset at most 10 µV, bus
offset at most 7.5 mV.

| Shunt | 10 µV offset equals |
| --- | --- |
| 0.1 Ω | 0.1 mA |
| 0.01 Ω | 1 mA |
| 0.002 Ω | 5 mA |

The tolerance of the shunt itself comes on top. On cheap modules it is often 1 % and then the
largest part, which is why the node needs a check against a multimeter.
