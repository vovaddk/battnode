// The hardware side of the node: I2C, UART and one LED. All decisions are made in lib/battcore.
#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "node.h"

namespace {

class WireBus : public battcore::I2cBus {
public:
    bool write(uint8_t address, const uint8_t* data, size_t size) override {
        Wire.beginTransmission(address);
        Wire.write(data, size);
        return Wire.endTransmission() == 0;
    }

    bool write_read(uint8_t address, uint8_t reg, uint8_t* data, size_t size) override {
        Wire.beginTransmission(address);
        Wire.write(reg);
        // Without a stop condition the bus stays ours between the pointer and the data.
        if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, size) != size) {
            return false;
        }
        return Wire.readBytes(data, size) == size;
    }
};

class TelemetryPort : public battcore::FrameSink {
public:
    void send(const uint8_t* data, size_t size) override {
        // A frame is dropped rather than letting the loop wait. The next one follows soon.
        if (Serial2.availableForWrite() >= static_cast<int>(size)) {
            Serial2.write(data, size);
        }
    }
};

WireBus bus;
TelemetryPort port;
battcore::Node node(bus, port, {kShuntMicroohm, kCells, kSystemId});

const char* describe(battcore::Health health) {
    switch (health) {
        case battcore::Health::kOk:
            return "ok";
        case battcore::Health::kBatteryLow:
            return "battery low";
        case battcore::Health::kLinkLost:
            return "no heartbeat from the autopilot";
        case battcore::Health::kSensorLost:
            return "no INA226 found";
        case battcore::Health::kNoBattery:
            return "no battery voltage, check the wire to VBUS";
        case battcore::Health::kCurrentClipped:
            return "current above the range of the shunt";
    }
    return "?";
}

}  // namespace

void setup() {
    pinMode(kPinLed, OUTPUT);
    Serial.begin(115200);
    Serial.println("battnode");
    Wire.begin(kPinSda, kPinScl, kI2cHz);
    Wire.setTimeOut(20);  // milliseconds, a stuck bus must not stop the heartbeat
    Serial2.setTxBufferSize(512);
    Serial2.begin(kUartBaud, SERIAL_8N1, kPinUartRx, kPinUartTx);
}

void loop() {
    const uint32_t now = millis();
    while (Serial2.available() > 0) {
        node.receive(static_cast<uint8_t>(Serial2.read()), now);
    }
    node.step(now);

    static bool reported = false;
    static battcore::Health last = battcore::Health::kOk;
    const battcore::Health health = node.health(now);
    if (!reported || health != last) {
        Serial.printf("%lu ms: %s\n", static_cast<unsigned long>(now), describe(health));
        reported = true;
        last = health;
    }
    digitalWrite(kPinLed, battcore::led_on(health, now) ? HIGH : LOW);
}
