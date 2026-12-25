#include "mavlink.h"

#include <cstring>

namespace battcore {
namespace mavlink {
namespace {

constexpr uint8_t kIncompatSigned = 0x01;

void put16(uint8_t* at, uint16_t value) {
    at[0] = static_cast<uint8_t>(value & 0xFF);
    at[1] = static_cast<uint8_t>(value >> 8);
}

void put32(uint8_t* at, uint32_t value) {
    put16(at, static_cast<uint16_t>(value & 0xFFFF));
    put16(at + 2, static_cast<uint16_t>(value >> 16));
}

int32_t clamp(int32_t value, int32_t low, int32_t high) {
    return value < low ? low : (value > high ? high : value);
}

// The checksum covers everything after the magic byte, then the CRC_EXTRA of the message.
uint16_t frame_crc(const uint8_t* frame, size_t payload_size, uint8_t crc_extra) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 1; i < kHeaderSize + payload_size; ++i) {
        crc = crc_accumulate(frame[i], crc);
    }
    return crc_accumulate(crc_extra, crc);
}

}  // namespace

uint16_t crc_accumulate(uint8_t byte, uint16_t crc) {
    crc = static_cast<uint16_t>(crc ^ byte);
    for (int bit = 0; bit < 8; ++bit) {
        crc = static_cast<uint16_t>((crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1);
    }
    return crc;
}

size_t Encoder::frame(uint32_t message_id, uint8_t crc_extra, size_t payload_size, uint8_t (&out)[kMaxFrame]) {
    // MAVLink 2 cuts zero bytes off the end of the payload, but never the first byte.
    while (payload_size > 1 && out[kHeaderSize + payload_size - 1] == 0) {
        --payload_size;
    }
    out[0] = kMagic;
    out[1] = static_cast<uint8_t>(payload_size);
    out[2] = 0;  // incompat_flags
    out[3] = 0;  // compat_flags
    out[4] = sequence_++;
    out[5] = system_id_;
    out[6] = kCompBattery;
    out[7] = static_cast<uint8_t>(message_id & 0xFF);
    out[8] = static_cast<uint8_t>((message_id >> 8) & 0xFF);
    out[9] = static_cast<uint8_t>((message_id >> 16) & 0xFF);
    put16(out + kHeaderSize + payload_size, frame_crc(out, payload_size, crc_extra));
    return kHeaderSize + payload_size + kChecksumSize;
}

size_t Encoder::heartbeat(SystemStatus status, uint8_t (&out)[kMaxFrame]) {
    uint8_t* p = out + kHeaderSize;
    put32(p, 0);  // custom_mode
    p[4] = kTypeBattery;
    p[5] = kAutopilotInvalid;
    p[6] = 0;  // base_mode
    p[7] = static_cast<uint8_t>(status);
    p[8] = 3;  // mavlink_version
    return frame(kMsgHeartbeat, kHeartbeatCrcExtra, kHeartbeatSize, out);
}

size_t Encoder::battery_status(const BatteryStatus& status, uint8_t (&out)[kMaxFrame]) {
    // Fields are sorted by size on the wire, extensions follow in the order of the XML file.
    uint8_t* p = out + kHeaderSize;
    std::memset(p, 0, kBatteryStatusSize);

    int32_t current_ca = -1;  // -1: not measured
    if (status.measured) {
        current_ca = clamp(status.current_ma / 10, INT16_MIN, INT16_MAX);
        if (current_ca == -1) {
            current_ca = 0;  // a real -10 mA must not read as "not measured"
        }
    }
    put32(p + 0, static_cast<uint32_t>(status.measured ? status.consumed_mah : -1));
    put32(p + 4, static_cast<uint32_t>(-1));  // energy_consumed: not provided
    put16(p + 8, INT16_MAX);                  // temperature: unknown
    // The cells are not measured one by one, so the pack voltage goes into cell 0.
    put16(p + 10, status.measured ? static_cast<uint16_t>(clamp(status.voltage_mv, 0, UINT16_MAX - 1)) : UINT16_MAX);
    for (size_t cell = 1; cell < 10; ++cell) {
        put16(p + 10 + 2 * cell, UINT16_MAX);
    }
    put16(p + 30, static_cast<uint16_t>(current_ca));
    p[32] = 0;                          // id
    p[33] = 0;                          // battery_function: unknown
    p[34] = 0;                          // type: unknown
    p[35] = static_cast<uint8_t>(-1);   // battery_remaining: not provided
    // 36: time_remaining, 0 = not provided
    p[40] = static_cast<uint8_t>(status.charge_state);
    // 41: voltages_ext, 49: mode, both 0 = not provided
    put32(p + 50, status.faults);
    return frame(kMsgBatteryStatus, kBatteryStatusCrcExtra, kBatteryStatusSize, out);
}

bool HeartbeatParser::push(uint8_t byte, Heartbeat& out) {
    if (size_ == 0 && byte != kMagic) {
        return false;
    }
    buffer_[size_++] = byte;
    if (size_ < 3) {
        return false;
    }
    if (size_ == 3 && (buffer_[2] & ~kIncompatSigned) != 0) {
        size_ = 0;  // a flag that must be understood, or not the start of a frame at all
        return false;
    }
    const size_t signature = (buffer_[2] & kIncompatSigned) ? kSignatureSize : 0;
    if (size_ < kHeaderSize + buffer_[1] + kChecksumSize + signature) {
        return false;
    }
    size_ = 0;
    return finish(out);
}

bool HeartbeatParser::finish(Heartbeat& out) const {
    const size_t payload_size = buffer_[1];
    const uint32_t message_id = buffer_[7] | (static_cast<uint32_t>(buffer_[8]) << 8) |
                                (static_cast<uint32_t>(buffer_[9]) << 16);
    if (message_id != kMsgHeartbeat) {
        return false;
    }
    const uint8_t* checksum = buffer_ + kHeaderSize + payload_size;
    if (frame_crc(buffer_, payload_size, kHeartbeatCrcExtra) != (checksum[0] | (checksum[1] << 8))) {
        return false;
    }
    out.system_id = buffer_[5];
    out.component_id = buffer_[6];
    out.autopilot = payload_size > 5 ? buffer_[kHeaderSize + 5] : 0;  // cut off means 0
    return true;
}

}  // namespace mavlink
}  // namespace battcore
