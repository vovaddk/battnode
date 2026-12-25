// The node with a simulated sensor as a shared library, driven from Python by scripts/simnode.py.
#include <cstring>
#include <vector>

#include "fake_ina226.h"
#include "node.h"

#ifdef _WIN32
#define API extern "C" __declspec(dllexport)
#else
#define API extern "C" __attribute__((visibility("default")))
#endif

namespace {

struct Buffer : battcore::FrameSink {
    std::vector<uint8_t> bytes;
    void send(const uint8_t* data, size_t size) override { bytes.insert(bytes.end(), data, data + size); }
};

}  // namespace

struct SimNode {
    SimNode(uint32_t shunt_microohm, uint8_t cells, uint8_t system_id)
        : sensor(shunt_microohm * 1e-6), node(sensor, out, {shunt_microohm, cells, system_id}) {}
    FakeIna226 sensor;
    Buffer out;
    battcore::Node node;
};

API SimNode* sim_create(uint32_t shunt_microohm, uint8_t cells, uint8_t system_id) {
    return new SimNode(shunt_microohm, cells, system_id);
}
API void sim_destroy(SimNode* sim) { delete sim; }
API void sim_load(SimNode* sim, double volt, double ampere) { sim->sensor.set_load(volt, ampere); }
API void sim_connect_sensor(SimNode* sim, int connected) { sim->sensor.set_connected(connected != 0); }
API void sim_power_cycle_sensor(SimNode* sim, uint32_t now_ms) { sim->sensor.power_cycle(now_ms); }

API void sim_receive(SimNode* sim, const uint8_t* data, size_t size, uint32_t now_ms) {
    for (size_t i = 0; i < size; ++i) {
        sim->node.receive(data[i], now_ms);
    }
}

// Returns the number of bytes that the node sent. More than `capacity` means that some were dropped.
API size_t sim_step(SimNode* sim, uint32_t now_ms, uint8_t* out, size_t capacity) {
    sim->out.bytes.clear();
    sim->sensor.tick(now_ms);
    sim->node.step(now_ms);
    const size_t size = sim->out.bytes.size();
    if (size > 0) {
        std::memcpy(out, sim->out.bytes.data(), size < capacity ? size : capacity);
    }
    return size;
}

API int sim_health(SimNode* sim, uint32_t now_ms) { return static_cast<int>(sim->node.health(now_ms)); }
API uint32_t sim_sensor_resets(SimNode* sim) { return sim->node.sensor_resets(); }
