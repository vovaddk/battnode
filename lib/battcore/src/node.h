// The whole node without the hardware: reads the sensor, listens to the autopilot, sends frames.
#pragma once

#include <cstddef>
#include <cstdint>

#include "battery.h"
#include "ina226.h"
#include "mavlink.h"

namespace battcore {

constexpr uint32_t kSamplePeriodMs = 100;
constexpr uint32_t kBatteryPeriodMs = 500;
constexpr uint32_t kHeartbeatPeriodMs = 1000;
constexpr uint32_t kSampleMaxAgeMs = 500;     // an older sample is not sent any more
constexpr uint32_t kLinkTimeoutMs = 5000;     // five missed heartbeats of the autopilot

struct Config {
    uint32_t shunt_microohm;
    uint8_t cells;
    uint8_t system_id = 1;  // the same as MAV_SYSID of the autopilot
    uint8_t i2c_address = ina226::kDefaultAddress;
};

class FrameSink {
public:
    virtual ~FrameSink() = default;
    virtual void send(const uint8_t* data, size_t size) = 0;
};

// In the order of urgency, only the most urgent one is shown.
enum class Health : uint8_t { kOk, kLinkLost, kCurrentClipped, kBatteryLow, kNoBattery, kSensorLost };

class Node {
public:
    Node(I2cBus& bus, FrameSink& sink, const Config& config)
        : sensor_(bus, config.shunt_microohm, config.i2c_address), battery_(config.cells), sink_(sink),
          encoder_(config.system_id), system_id_(config.system_id) {}

    void receive(uint8_t byte, uint32_t now_ms);
    void step(uint32_t now_ms);

    Health health(uint32_t now_ms) const;
    uint32_t sensor_resets() const { return sensor_resets_; }

private:
    // Fires at once on the first call, then once per period.
    struct Timer {
        bool started = false;
        uint32_t last_ms = 0;
        bool due(uint32_t now_ms, uint32_t period_ms);
    };

    void take_sample(uint32_t now_ms);
    void send_battery(uint32_t now_ms);
    bool sample_fresh(uint32_t now_ms) const;
    bool linked(uint32_t now_ms) const;

    ina226::Driver sensor_;
    BatteryState battery_;
    FrameSink& sink_;
    mavlink::Encoder encoder_;
    mavlink::HeartbeatParser parser_;
    uint8_t system_id_;

    bool sensor_ready_ = false;
    bool has_sample_ = false;
    ina226::Sample sample_;
    uint32_t sample_ms_ = 0;
    uint32_t sensor_resets_ = 0;

    bool has_autopilot_ = false;
    uint32_t autopilot_ms_ = 0;

    Timer sample_timer_;
    Timer battery_timer_;
    Timer heartbeat_timer_;
};

// One LED: on = fine, slow blink = no autopilot, fast blink = low battery or current above the
// range, off = no measurement.
bool led_on(Health health, uint32_t now_ms);

}  // namespace battcore
