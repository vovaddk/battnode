#include "node.h"

namespace battcore {

bool Node::Timer::due(uint32_t now_ms, uint32_t period_ms) {
    if (started && now_ms - last_ms < period_ms) {
        return false;
    }
    started = true;
    last_ms = now_ms;
    return true;
}

void Node::receive(uint8_t byte, uint32_t now_ms) {
    mavlink::Heartbeat heartbeat;
    if (!parser_.push(byte, heartbeat)) {
        return;
    }
    // The autopilot also forwards heartbeats of ground stations, cameras and other aircraft.
    // The system id is a setting and not learned here, or the node could join the wrong aircraft.
    if (heartbeat.system_id != system_id_ || heartbeat.component_id != mavlink::kCompAutopilot ||
        heartbeat.autopilot == mavlink::kAutopilotInvalid) {
        return;
    }
    has_autopilot_ = true;
    autopilot_ms_ = now_ms;
}

void Node::step(uint32_t now_ms) {
    if (sample_timer_.due(now_ms, kSamplePeriodMs)) {
        take_sample(now_ms);
    }
    if (heartbeat_timer_.due(now_ms, kHeartbeatPeriodMs)) {
        uint8_t frame[mavlink::kMaxFrame];
        const bool measuring = sample_fresh(now_ms) && !battery_.absent();
        const auto status = measuring ? mavlink::SystemStatus::kActive : mavlink::SystemStatus::kCritical;
        sink_.send(frame, encoder_.heartbeat(status, frame));
    }
    if (battery_timer_.due(now_ms, kBatteryPeriodMs)) {
        send_battery(now_ms);
    }
}

void Node::take_sample(uint32_t now_ms) {
    if (!sensor_ready_) {
        // The first conversion takes 35 ms, so the values are read on the next round.
        sensor_ready_ = sensor_.begin();
        return;
    }
    ina226::Sample sample;
    switch (sensor_.read(sample)) {
        case ina226::ReadResult::kOk:
            sample_ = sample;
            sample_ms_ = now_ms;
            has_sample_ = true;
            battery_.add(sample, now_ms);
            break;
        case ina226::ReadResult::kWasReset:
            ++sensor_resets_;
            sensor_ready_ = sensor_.begin();
            break;
        case ina226::ReadResult::kBusError:
            sensor_ready_ = false;
            break;
    }
}

void Node::send_battery(uint32_t now_ms) {
    mavlink::BatteryStatus status;
    if (sample_fresh(now_ms)) {
        status.measured = true;
        status.voltage_mv = sample_.bus_mv;
        status.current_ma = sample_.current_ma;
        status.consumed_mah = battery_.consumed_mah();
        status.charge_state = battery_.level();
        const bool warned = status.charge_state == mavlink::ChargeState::kLow ||
                            status.charge_state == mavlink::ChargeState::kCritical;
        // MAVLink wants "unhealthy" next to a fault. A low battery is more urgent and keeps its state.
        if ((sample_.current_clipped && !warned) || battery_.absent()) {
            status.charge_state = mavlink::ChargeState::kUnhealthy;
        }
        if (sample_.current_clipped) {
            status.faults = mavlink::kFaultOverCurrent;
        }
    }
    uint8_t frame[mavlink::kMaxFrame];
    sink_.send(frame, encoder_.battery_status(status, frame));
}

bool Node::sample_fresh(uint32_t now_ms) const {
    return has_sample_ && now_ms - sample_ms_ <= kSampleMaxAgeMs;
}

bool Node::linked(uint32_t now_ms) const {
    return has_autopilot_ && now_ms - autopilot_ms_ <= kLinkTimeoutMs;
}

Health Node::health(uint32_t now_ms) const {
    if (!sample_fresh(now_ms)) {
        return Health::kSensorLost;
    }
    if (battery_.absent()) {
        return Health::kNoBattery;  // or the wire to VBUS is loose
    }
    if (battery_.level() == mavlink::ChargeState::kLow || battery_.level() == mavlink::ChargeState::kCritical) {
        return Health::kBatteryLow;
    }
    if (sample_.current_clipped) {
        return Health::kCurrentClipped;
    }
    return linked(now_ms) ? Health::kOk : Health::kLinkLost;
}

bool led_on(Health health, uint32_t now_ms) {
    switch (health) {
        case Health::kOk:
            return true;
        case Health::kBatteryLow:
        case Health::kCurrentClipped:
            return (now_ms / 100) % 2 == 0;
        case Health::kLinkLost:
            return (now_ms / 1000) % 2 == 0;
        case Health::kNoBattery:
        case Health::kSensorLost:
            break;
    }
    return false;
}

}  // namespace battcore
