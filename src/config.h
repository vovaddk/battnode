// Settings of one aircraft. Check every value before connecting a battery.
#pragma once

#include <cstdint>

// Read it on the shunt of your module: R100 = 0.1 ohm = 100000, R010 = 10000, R002 = 2000.
// The INA226 measures up to 81.92 mV, so the largest current is 0.08192 V / shunt:
// 0.8 A with R100, 8 A with R010, 41 A with R002.
constexpr uint32_t kShuntMicroohm = 100000;

constexpr uint8_t kCells = 4;  // cells in series, at most 8 (33.6 V, the INA226 ends at 36 V)

constexpr uint8_t kSystemId = 1;  // MAV_SYSID of the autopilot (SYSID_THISMAV before 4.7)

constexpr int kPinSda = 21;
constexpr int kPinScl = 22;
constexpr uint32_t kI2cHz = 400000;

constexpr int kPinUartRx = 16;  // to TX of the TELEM port
constexpr int kPinUartTx = 17;  // to RX of the TELEM port
constexpr uint32_t kUartBaud = 115200;  // SERIALn_BAUD = 115

constexpr int kPinLed = 2;

static_assert(kShuntMicroohm > 0, "the shunt must have a resistance");
static_assert(kCells >= 1 && kCells <= 8, "the INA226 measures up to 36 V");
