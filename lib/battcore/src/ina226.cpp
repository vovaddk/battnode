#include "ina226.h"

namespace battcore {
namespace ina226 {

int32_t bus_millivolt(uint16_t raw) {
    return static_cast<int32_t>(raw) * kBusLsbMicrovolt / 1000;
}

int32_t current_milliamp(uint16_t raw_shunt, uint32_t shunt_microohm) {
    if (shunt_microohm == 0) {
        return 0;
    }
    // Two's complement, section 7.1.2. Nanovolt divided by microohm gives milliampere.
    const int64_t nanovolt = static_cast<int64_t>(static_cast<int16_t>(raw_shunt)) * kShuntLsbNanovolt;
    return static_cast<int32_t>(nanovolt / static_cast<int64_t>(shunt_microohm));
}

bool shunt_clipped(uint16_t raw_shunt) {
    return raw_shunt == 0x7FFF || raw_shunt == 0x8000;
}

bool Driver::begin() {
    uint16_t manufacturer = 0;
    uint16_t die = 0;
    if (!read_register(kRegManufacturerId, manufacturer) || !read_register(kRegDieId, die)) {
        return false;
    }
    if (manufacturer != kManufacturerId || (die & kDieIdMask) != kDieId) {
        return false;
    }
    return write_register(kRegConfig, kConfig);
}

ReadResult Driver::read(Sample& out) {
    // The registers are volatile (section 6.5.4). After a reset the measurement registers hold 0
    // until the first conversion, so the values of this round must not be used.
    uint16_t config = 0;
    if (!read_register(kRegConfig, config)) {
        return ReadResult::kBusError;
    }
    if (config != kConfig) {
        return ReadResult::kWasReset;
    }
    uint16_t shunt = 0;
    uint16_t bus = 0;
    if (!read_register(kRegShuntVoltage, shunt) || !read_register(kRegBusVoltage, bus)) {
        return ReadResult::kBusError;
    }
    out.bus_mv = bus_millivolt(bus);
    out.current_ma = current_milliamp(shunt, shunt_microohm_);
    out.current_clipped = shunt_clipped(shunt);
    return ReadResult::kOk;
}

// All registers are 16 bits wide, most significant byte first (section 6.5.5.3).
bool Driver::read_register(uint8_t reg, uint16_t& value) {
    uint8_t data[2] = {};
    if (!bus_.write_read(address_, reg, data, sizeof(data))) {
        return false;
    }
    value = static_cast<uint16_t>((data[0] << 8) | data[1]);
    return true;
}

bool Driver::write_register(uint8_t reg, uint16_t value) {
    const uint8_t data[3] = {reg, static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value & 0xFF)};
    return bus_.write(address_, data, sizeof(data));
}

}  // namespace ina226
}  // namespace battcore
