#include "battery.h"

namespace battcore {

using mavlink::ChargeState;

void VoltageLimit::update(int32_t cell_mv, uint32_t now_ms, bool after_gap) {
    const bool crossing = below_ ? cell_mv >= limit_mv_ + kRecoverCellMv : cell_mv < limit_mv_;
    if (!crossing) {
        pending_ = false;
        return;
    }
    if (!pending_ || after_gap) {  // time without data proves nothing
        pending_ = true;
        since_ms_ = now_ms;
    }
    if (now_ms - since_ms_ >= kHoldMs) {
        below_ = !below_;
        pending_ = false;
    }
}

void BatteryState::add(const ina226::Sample& sample, uint32_t now_ms) {
    // Unsigned subtraction stays correct when millis() wraps around after 49.7 days.
    const uint32_t elapsed = now_ms - previous_ms_;
    const bool after_gap = !has_previous_ || elapsed > kMaxGapMs;
    if (!after_gap) {
        // Trapezoid between the two samples. A pack that is being charged counts backwards.
        charge_ma_ms_ += (static_cast<int64_t>(previous_ma_) + sample.current_ma) * elapsed / 2;
        if (charge_ma_ms_ < 0) {
            charge_ma_ms_ = 0;  // MAVLink reads a negative value as "unknown"
        }
    }
    has_previous_ = true;
    previous_ms_ = now_ms;
    previous_ma_ = sample.current_ma;
    judge(cells_ == 0 ? 0 : sample.bus_mv / cells_, now_ms, after_gap);
}

void BatteryState::judge(int32_t cell_mv, uint32_t now_ms, bool after_gap) {
    absent_ = cell_mv < kAbsentCellMv;
    if (absent_) {
        low_.reset();
        critical_.reset();
        judged_ = false;
        return;
    }
    // Each limit has its own clock. With a common one, a voltage that moves around the critical
    // limit would restart it again and again and never cause a warning.
    low_.update(cell_mv, now_ms, after_gap);
    critical_.update(cell_mv, now_ms, after_gap);
    judged_ = judged_ || cell_mv >= kLowCellMv || low_.below();
}

int32_t BatteryState::consumed_mah() const {
    constexpr int64_t kMsPerHour = 3600 * 1000;
    return static_cast<int32_t>(charge_ma_ms_ / kMsPerHour);
}

ChargeState BatteryState::level() const {
    if (!judged_) {
        return ChargeState::kUndefined;
    }
    if (critical_.below()) {
        return ChargeState::kCritical;
    }
    return low_.below() ? ChargeState::kLow : ChargeState::kOk;
}

}  // namespace battcore
