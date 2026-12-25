// A register model of the INA226, so that the node runs on a PC. It is written from the datasheet
// on its own and uses floating point, so it does not repeat the arithmetic of the driver.
#pragma once

#include <cmath>
#include <cstdint>
#include <map>

#include "ina226.h"

class FakeIna226 : public battcore::I2cBus {
public:
    explicit FakeIna226(double shunt_ohm) : shunt_ohm_(shunt_ohm) { power_cycle(0); }

    void set_load(double volt, double ampere) {
        volt_ = volt;
        ampere_ = ampere;
    }
    void set_connected(bool connected) { connected_ = connected; }
    void set_die_id(uint16_t id) { registers_[0xFF] = id; }

    // Power-on values from table 7-1.
    void power_cycle(uint32_t now_ms) {
        registers_ = {{0x00, 0x4127}, {0x01, 0}, {0x02, 0}, {0x03, 0},      {0x04, 0},
                      {0x05, 0},      {0x06, 0}, {0x07, 0}, {0xFE, 0x5449}, {0xFF, 0x2260}};
        restarted_ms_ = now_ms;
        now_ms_ = now_ms;
    }

    void tick(uint32_t now_ms) {
        now_ms_ = now_ms;
        if (now_ms - restarted_ms_ < conversion_ms()) {
            return;
        }
        const double shunt = std::round(ampere_ * shunt_ohm_ / 2.5e-6);
        registers_[0x01] = static_cast<uint16_t>(static_cast<int16_t>(std::fmax(-32768, std::fmin(32767, shunt))));
        registers_[0x02] = static_cast<uint16_t>(std::fmax(0, std::fmin(32767, std::round(volt_ / 1.25e-3))));
    }

    bool write(uint8_t address, const uint8_t* data, size_t size) override {
        if (!answers(address) || size != 3 || data[0] > 0x07) {
            return false;
        }
        registers_[data[0]] = static_cast<uint16_t>((data[1] << 8) | data[2]);
        if (data[0] == 0x00) {
            restarted_ms_ = now_ms_;  // writing the configuration restarts the conversion, section 7.1.1
        }
        return true;
    }

    bool write_read(uint8_t address, uint8_t reg, uint8_t* data, size_t size) override {
        const auto found = registers_.find(reg);
        if (!answers(address) || size != 2 || found == registers_.end()) {
            return false;
        }
        data[0] = static_cast<uint8_t>(found->second >> 8);
        data[1] = static_cast<uint8_t>(found->second & 0xFF);
        return true;
    }

private:
    bool answers(uint8_t address) const { return connected_ && address == 0x40; }

    double conversion_ms() const {
        static const double kTimes[] = {0.14, 0.204, 0.332, 0.588, 1.1, 2.116, 4.156, 8.244};
        static const int kAverages[] = {1, 4, 16, 64, 128, 256, 512, 1024};
        const uint16_t config = registers_.at(0x00);
        return kAverages[(config >> 9) & 7] * (kTimes[(config >> 6) & 7] + kTimes[(config >> 3) & 7]);
    }

    double shunt_ohm_;
    double volt_ = 0;
    double ampere_ = 0;
    bool connected_ = true;
    uint32_t restarted_ms_ = 0;
    uint32_t now_ms_ = 0;
    std::map<uint8_t, uint16_t> registers_;
};
