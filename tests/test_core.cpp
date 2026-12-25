// Unit tests of the core. Expected values come from the datasheet and the MAVLink guide,
// not from the output of the code.
#include <cstdio>
#include <initializer_list>

#include "fake_ina226.h"
#include "node.h"

using namespace battcore;
using mavlink::ChargeState;

static int failures = 0;

#define CHECK_EQ(actual, expected)                                                                \
    do {                                                                                          \
        const long long a_ = static_cast<long long>(actual), e_ = static_cast<long long>(expected); \
        if (a_ != e_) {                                                                           \
            std::printf("%s:%d: %s is %lld, expected %lld\n", __FILE__, __LINE__, #actual, a_, e_);  \
            ++failures;                                                                           \
        }                                                                                         \
    } while (0)

static void datasheet_example() {
    // Section 6.5.1 and table 6-1: 10 A through 2 mOhm, 11.98 V at the load.
    CHECK_EQ(ina226::current_milliamp(0x1F40, 2000), 10000);
    CHECK_EQ(ina226::bus_millivolt(0x2570), 11980);
    // Section 7.1.2: -80 mV is 8300h. Through 2 mOhm that is -40 A.
    CHECK_EQ(ina226::current_milliamp(0x8300, 2000), -40000);
}

static void register_limits() {
    CHECK_EQ(ina226::bus_millivolt(0x7FFF), 40958);             // 40.96 V full scale minus one step
    CHECK_EQ(ina226::current_milliamp(0x7FFF, 100000), 819);    // a 0.1 ohm shunt ends at 0.82 A
    CHECK_EQ(ina226::current_milliamp(0x7FFF, 0), 0);           // no division by zero
    CHECK_EQ(ina226::shunt_clipped(0x7FFF), true);
    CHECK_EQ(ina226::shunt_clipped(0x8000), true);
    CHECK_EQ(ina226::shunt_clipped(0x7FFE), false);
    CHECK_EQ(ina226::kConfig, 0x4527);
}

static void driver_checks_identity() {
    for (const uint16_t good : {uint16_t{0x2260}, uint16_t{0x2261}}) {  // both are listed in table 7-1
        FakeIna226 chip(0.002);
        chip.set_die_id(good);
        CHECK_EQ(ina226::Driver(chip, 2000).begin(), true);
    }
    FakeIna226 other(0.002);
    other.set_die_id(0x2270);  // INA260: same manufacturer, other registers
    CHECK_EQ(ina226::Driver(other, 2000).begin(), false);
    FakeIna226 absent(0.002);
    absent.set_connected(false);
    CHECK_EQ(ina226::Driver(absent, 2000).begin(), false);
    FakeIna226 chip(0.002);
    CHECK_EQ(ina226::Driver(chip, 2000, 0x41).begin(), false);
}

static void crc_check_value() {
    // The published check value of CRC-16/MCRF4XX for "123456789".
    uint16_t crc = 0xFFFF;
    for (const char* c = "123456789"; *c; ++c) {
        crc = mavlink::crc_accumulate(static_cast<uint8_t>(*c), crc);
    }
    CHECK_EQ(crc, 0x6F91);
}

static ina226::Sample sample(int32_t mv, int32_t ma) {
    ina226::Sample s;
    s.bus_mv = mv;
    s.current_ma = ma;
    return s;
}

static void charge_counting() {
    BatteryState battery(4);
    for (uint32_t t = 0; t <= 360000; t += 100) {  // 10 A for 6 minutes
        battery.add(sample(16000, 10000), t);
    }
    CHECK_EQ(battery.consumed_mah(), 1000);
    battery.add(sample(16000, 10000), 360000 + 20000);  // 20 s without data add nothing
    CHECK_EQ(battery.consumed_mah(), 1000);  // counting them would give 1055

    BatteryState charged(4);
    for (uint32_t t = 0; t <= 360000; t += 100) {
        charged.add(sample(16000, -10000), t);
    }
    CHECK_EQ(charged.consumed_mah(), 0);  // never negative

    BatteryState wrapped(4);
    uint32_t t = 0xFFFFFFFFu - 180000;  // millis() wraps around halfway
    for (int i = 0; i <= 3600; ++i, t += 100) {
        wrapped.add(sample(16000, 10000), t);
    }
    CHECK_EQ(wrapped.consumed_mah(), 1000);
}

static uint32_t hold(BatteryState& battery, int32_t cell_mv, uint32_t from, uint32_t for_ms) {
    for (uint32_t t = 0; t < for_ms; t += 100) {
        battery.add(sample(cell_mv * 4, 0), from + t);
    }
    return from + for_ms;
}

static void voltage_levels() {
    BatteryState battery(4);
    CHECK_EQ(battery.level(), ChargeState::kUndefined);
    uint32_t t = hold(battery, 3900, 0, 200);
    CHECK_EQ(battery.level(), ChargeState::kOk);
    t = hold(battery, 3200, t, 2900);  // a punch of the throttle
    CHECK_EQ(battery.level(), ChargeState::kOk);
    t = hold(battery, 3900, t, 1000);
    t = hold(battery, 3450, t, 3100);
    CHECK_EQ(battery.level(), ChargeState::kLow);
    t = hold(battery, 3550, t, 10000);  // above the limit, but not by enough
    CHECK_EQ(battery.level(), ChargeState::kLow);
    t = hold(battery, 3250, t, 3100);
    CHECK_EQ(battery.level(), ChargeState::kCritical);
    t = hold(battery, 3650, t, 3100);
    CHECK_EQ(battery.level(), ChargeState::kOk);
    t = hold(battery, 0, t, 100);  // unplugged
    CHECK_EQ(battery.level(), ChargeState::kUndefined);
    CHECK_EQ(battery.absent(), true);
    hold(battery, 3400, t, 3100);  // the next pack is low from the start
    CHECK_EQ(battery.level(), ChargeState::kLow);
}

static void voltage_around_the_critical_limit() {
    // Every sample is below the low limit, so moving around the critical one must not hide that.
    BatteryState battery(4);
    uint32_t t = hold(battery, 3900, 0, 200);
    for (int i = 0; i < 4; ++i) {
        t = hold(battery, i % 2 ? 3350 : 3250, t, 1000);
    }
    CHECK_EQ(battery.level(), ChargeState::kLow);
}

static void gap_is_not_low_voltage() {
    BatteryState battery(4);
    const uint32_t t = hold(battery, 3900, 0, 200);
    battery.add(sample(3400 * 4, 0), t);
    battery.add(sample(3400 * 4, 0), t + 5000);
    CHECK_EQ(battery.level(), ChargeState::kOk);
}

static void led_patterns() {
    CHECK_EQ(led_on(Health::kOk, 12345), true);
    CHECK_EQ(led_on(Health::kSensorLost, 12345), false);
    CHECK_EQ(led_on(Health::kNoBattery, 12345), false);
    CHECK_EQ(led_on(Health::kCurrentClipped, 150), false);
    CHECK_EQ(led_on(Health::kLinkLost, 500), true);
    CHECK_EQ(led_on(Health::kLinkLost, 1500), false);
    CHECK_EQ(led_on(Health::kBatteryLow, 50), true);
    CHECK_EQ(led_on(Health::kBatteryLow, 150), false);
}

int main() {
    datasheet_example();
    register_limits();
    driver_checks_identity();
    crc_check_value();
    charge_counting();
    voltage_levels();
    voltage_around_the_critical_limit();
    gap_is_not_low_voltage();
    led_patterns();
    if (failures == 0) {
        std::puts("all core tests passed");
    }
    return failures == 0 ? 0 : 1;
}
