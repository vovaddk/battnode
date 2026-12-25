// Turns single samples into the state of a battery: charge used and low voltage warnings.
#pragma once

#include <cstdint>

#include "ina226.h"
#include "mavlink.h"

namespace battcore {

// 3.5 and 3.3 V per LiPo cell under load. A single dip during a throttle punch is normal,
// so the voltage has to stay below the limit for a while.
constexpr int32_t kLowCellMv = 3500;
constexpr int32_t kCriticalCellMv = 3300;
constexpr int32_t kRecoverCellMv = 100;   // has to rise this far above the limit to clear it
constexpr int32_t kAbsentCellMv = 1000;   // below this there is no pack connected
constexpr uint32_t kHoldMs = 3000;
constexpr uint32_t kMaxGapMs = 1000;      // no charge is counted across a longer gap

// A limit that has to be crossed for kHoldMs without a break, in both directions.
class VoltageLimit {
public:
    explicit VoltageLimit(int32_t limit_mv) : limit_mv_(limit_mv) {}

    void update(int32_t cell_mv, uint32_t now_ms, bool after_gap);
    void reset() { below_ = pending_ = false; }
    bool below() const { return below_; }

private:
    int32_t limit_mv_;
    bool below_ = false;
    bool pending_ = false;
    uint32_t since_ms_ = 0;
};

class BatteryState {
public:
    explicit BatteryState(uint8_t cells) : cells_(cells) {}

    void add(const ina226::Sample& sample, uint32_t now_ms);

    int32_t consumed_mah() const;
    // kUndefined until the first voltage is judged, and while no pack is connected.
    mavlink::ChargeState level() const;
    bool absent() const { return absent_; }

private:
    void judge(int32_t cell_mv, uint32_t now_ms, bool after_gap);

    uint8_t cells_;
    bool has_previous_ = false;
    uint32_t previous_ms_ = 0;
    int32_t previous_ma_ = 0;
    int64_t charge_ma_ms_ = 0;
    VoltageLimit low_{kLowCellMv};
    VoltageLimit critical_{kCriticalCellMv};
    bool absent_ = false;
    bool judged_ = false;
};

}  // namespace battcore
