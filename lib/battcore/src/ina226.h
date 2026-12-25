// INA226 current and voltage monitor. Section numbers refer to the TI datasheet SBOS547C.
#pragma once

#include <cstddef>
#include <cstdint>

namespace battcore {

// The only thing the driver needs from the hardware. main.cpp implements it with Wire,
// sim/fake_ina226.h implements it with a register model.
class I2cBus {
public:
    virtual ~I2cBus() = default;
    virtual bool write(uint8_t address, const uint8_t* data, size_t size) = 0;
    // Writes one byte (the register pointer), then reads `size` bytes.
    virtual bool write_read(uint8_t address, uint8_t reg, uint8_t* data, size_t size) = 0;
};

namespace ina226 {

constexpr uint8_t kDefaultAddress = 0x40;  // A0 and A1 to GND, table 6-2

// Table 7-1
constexpr uint8_t kRegConfig = 0x00;
constexpr uint8_t kRegShuntVoltage = 0x01;
constexpr uint8_t kRegBusVoltage = 0x02;
constexpr uint8_t kRegManufacturerId = 0xFE;
constexpr uint8_t kRegDieId = 0xFF;

constexpr uint16_t kManufacturerId = 0x5449;
constexpr uint16_t kDieIdMask = 0xFFF0;  // bits 0-3 are the revision, table 7-15
constexpr uint16_t kDieId = 0x2260;

// Section 7.1.1: 16 averages, 1.1 ms for each conversion, shunt and bus continuously.
// Bit 14 is reserved and reads as 1. A new result is ready every 16 * (1.1 + 1.1) = 35.2 ms.
constexpr uint16_t kConfig = 0x4000 | (2u << 9) | (4u << 6) | (4u << 3) | 7u;

constexpr int32_t kShuntLsbNanovolt = 2500;  // section 7.1.2
constexpr int32_t kBusLsbMicrovolt = 1250;   // section 7.1.3

struct Sample {
    int32_t bus_mv = 0;
    int32_t current_ma = 0;
    // The shunt voltage is at the end of its +-81.92 mV range, the real current may be higher.
    bool current_clipped = false;
};

int32_t bus_millivolt(uint16_t raw);
int32_t current_milliamp(uint16_t raw_shunt, uint32_t shunt_microohm);
bool shunt_clipped(uint16_t raw_shunt);

enum class ReadResult : uint8_t {
    kOk,
    kBusError,
    kWasReset,  // the sensor lost its settings, for example after a dip of its supply
};

class Driver {
public:
    Driver(I2cBus& bus, uint32_t shunt_microohm, uint8_t address = kDefaultAddress)
        : bus_(bus), shunt_microohm_(shunt_microohm), address_(address) {}

    // Checks the identity of the chip and writes the configuration.
    bool begin();
    ReadResult read(Sample& out);

private:
    bool read_register(uint8_t reg, uint16_t& value);
    bool write_register(uint8_t reg, uint16_t value);

    I2cBus& bus_;
    uint32_t shunt_microohm_;
    uint8_t address_;
};

}  // namespace ina226
}  // namespace battcore
