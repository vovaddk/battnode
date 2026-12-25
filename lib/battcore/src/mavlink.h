// The small part of MAVLink 2 that this node needs, written by hand from
// https://mavlink.io/en/guide/serialization.html and checked against pymavlink in the tests.
#pragma once

#include <cstddef>
#include <cstdint>

namespace battcore {
namespace mavlink {

constexpr uint8_t kMagic = 0xFD;
constexpr size_t kHeaderSize = 10;  // with the magic byte
constexpr size_t kChecksumSize = 2;
constexpr size_t kSignatureSize = 13;
constexpr size_t kMaxFrame = kHeaderSize + 255 + kChecksumSize + kSignatureSize;

constexpr uint32_t kMsgHeartbeat = 0;
constexpr uint8_t kHeartbeatCrcExtra = 50;
constexpr size_t kHeartbeatSize = 9;

constexpr uint32_t kMsgBatteryStatus = 147;
constexpr uint8_t kBatteryStatusCrcExtra = 154;
constexpr size_t kBatteryStatusSize = 54;

constexpr uint8_t kCompAutopilot = 1;
constexpr uint8_t kCompBattery = 180;
constexpr uint8_t kTypeBattery = 36;
constexpr uint8_t kAutopilotInvalid = 8;

enum class SystemStatus : uint8_t { kActive = 4, kCritical = 5 };

enum class ChargeState : uint8_t { kUndefined = 0, kOk = 1, kLow = 2, kCritical = 3, kUnhealthy = 6 };

constexpr uint32_t kFaultOverCurrent = 8;

// CRC-16/MCRF4XX
uint16_t crc_accumulate(uint8_t byte, uint16_t crc);

struct BatteryStatus {
    bool measured = false;  // false: voltage, current and charge are sent as "unknown"
    int32_t voltage_mv = 0;
    int32_t current_ma = 0;
    int32_t consumed_mah = 0;
    ChargeState charge_state = ChargeState::kUndefined;
    uint32_t faults = 0;
};

// Builds frames with one running sequence number. Every function returns the size of the frame.
class Encoder {
public:
    explicit Encoder(uint8_t system_id) : system_id_(system_id) {}

    size_t heartbeat(SystemStatus status, uint8_t (&out)[kMaxFrame]);
    size_t battery_status(const BatteryStatus& status, uint8_t (&out)[kMaxFrame]);

private:
    size_t frame(uint32_t message_id, uint8_t crc_extra, size_t payload_size, uint8_t (&out)[kMaxFrame]);

    uint8_t system_id_;
    uint8_t sequence_ = 0;
};

struct Heartbeat {
    uint8_t system_id = 0;
    uint8_t component_id = 0;
    uint8_t autopilot = 0;
};

// Finds heartbeats in a byte stream. Other messages are skipped by their length.
class HeartbeatParser {
public:
    // Returns true when `byte` completes a valid heartbeat.
    bool push(uint8_t byte, Heartbeat& out);

private:
    bool finish(Heartbeat& out) const;

    uint8_t buffer_[kMaxFrame] = {};
    size_t size_ = 0;
};

}  // namespace mavlink
}  // namespace battcore
