"""The whole node on the PC. pymavlink, the reference implementation, decodes what it sends."""

import random
from collections.abc import Callable

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mav
from simnode import SimNode

MakeNode = Callable[..., SimNode]


def decode(data: bytes) -> list[mav.MAVLink_message]:
    """Strict: any wrong byte, length or checksum raises an exception."""
    messages = mav.MAVLink(None).parse_buffer(data) or []
    assert b"".join(bytes(m.get_msgbuf()) for m in messages) == data
    return messages


def batteries(data: bytes) -> list[mav.MAVLink_battery_status_message]:
    return [m for m in decode(data) if m.get_type() == "BATTERY_STATUS"]


def heartbeat(
    system: int = 1,
    component: int = mav.MAV_COMP_ID_AUTOPILOT1,
    autopilot: int = mav.MAV_AUTOPILOT_ARDUPILOTMEGA,
) -> bytes:
    link = mav.MAVLink(None, srcSystem=system, srcComponent=component)
    return link.heartbeat_encode(mav.MAV_TYPE_QUADROTOR, autopilot, 0, 0, 3).pack(link)


def test_measurements_arrive(make_node: MakeNode) -> None:
    node = make_node(shunt_ohm=0.002, cells=4)
    node.load(15.2, 12.34)
    messages = decode(node.run(10_000))

    last = [m for m in messages if m.get_type() == "BATTERY_STATUS"][-1]
    assert last.voltages[0] == pytest.approx(15200, abs=2)
    assert last.voltages[1:] == [0xFFFF] * 9
    assert last.current_battery == pytest.approx(1234, abs=1)
    # The first sample is taken at 0.11 s and the last frame is sent at 9.51 s.
    assert last.current_consumed == int(12.34 * 9.4 / 3.6)
    assert last.charge_state == mav.MAV_BATTERY_CHARGE_STATE_OK
    assert last.fault_bitmask == 0
    assert (last.temperature, last.energy_consumed, last.battery_remaining) == (32767, -1, -1)

    beat = next(m for m in messages if m.get_type() == "HEARTBEAT")
    assert (beat.type, beat.autopilot) == (mav.MAV_TYPE_BATTERY, mav.MAV_AUTOPILOT_INVALID)
    assert {m.get_srcComponent() for m in messages} == {mav.MAV_COMP_ID_BATTERY}
    assert [m.get_seq() for m in messages] == [i % 256 for i in range(len(messages))]
    assert sum(m.get_type() == "HEARTBEAT" for m in messages) == 10
    assert sum(m.get_type() == "BATTERY_STATUS" for m in messages) == 20


def test_frames_equal_the_reference(make_node: MakeNode) -> None:
    node = make_node()
    node.load(15.2, 12.34)
    for message in decode(node.run(5_000)):
        reference = mav.MAVLink(
            None, srcSystem=message.get_srcSystem(), srcComponent=message.get_srcComponent()
        )
        reference.seq = message.get_seq()
        assert bytes(message.get_msgbuf()) == bytes(
            type(message)(**fields(message)).pack(reference)
        )


def fields(message: mav.MAVLink_message) -> dict[str, object]:
    return {name: getattr(message, name) for name in message.fieldnames}


@pytest.mark.parametrize("ampere", [-0.01, -0.014, -0.019])
def test_small_negative_current_is_not_unknown(make_node: MakeNode, ampere: float) -> None:
    node = make_node(shunt_ohm=0.1)
    node.load(15.2, ampere)
    assert batteries(node.run(1_000))[-1].current_battery == 0


def test_charging_is_negative(make_node: MakeNode) -> None:
    node = make_node()
    node.load(15.2, -5)
    last = batteries(node.run(2_000))[-1]
    assert last.current_battery == -500
    assert last.current_consumed == 0


def test_no_values_without_a_sensor(make_node: MakeNode) -> None:
    node = make_node()
    node.load(15.2, 5)
    node.run(2_000)
    node.connect_sensor(False)
    messages = decode(node.run(3_000))
    states = [m for m in messages if m.get_type() == "BATTERY_STATUS"]
    # The last sample is good for 0.5 s, which covers one more message.
    assert [m.voltages[0] == 0xFFFF for m in states] == [False] + [True] * 5
    assert all((m.current_battery, m.current_consumed) == (-1, -1) for m in states[1:])
    beat = [m for m in messages if m.get_type() == "HEARTBEAT"][-1]
    assert beat.system_status == mav.MAV_STATE_CRITICAL
    assert node.health == "sensor lost"

    node.connect_sensor(True)
    last = batteries(node.run(2_000))[-1]
    assert last.voltages[0] == pytest.approx(15200, abs=2)
    assert last.current_consumed >= 0


@pytest.mark.parametrize("before_sample_ms", [1, 2, 3, 10, 50, 99])
def test_sensor_reset_never_reads_as_zero_volt(make_node: MakeNode, before_sample_ms: int) -> None:
    """Right after a reset the registers hold 0 V until the first conversion is done."""
    node = make_node()
    node.load(15.2, 5)
    # Samples are taken at 1, 101, 201 ms and so on, messages at 1, 501, 1001 ms.
    node.run(2_001 - before_sample_ms, step_ms=1)
    node.power_cycle_sensor()
    after = batteries(node.run(2_000, step_ms=1))
    assert node.sensor_resets == 1
    assert len(after) == 4
    assert all(m.voltages[0] == pytest.approx(15200, abs=2) for m in after)
    assert node.health != "no battery"


def test_no_voltage_is_not_a_healthy_battery(make_node: MakeNode) -> None:
    node = make_node()
    node.receive(heartbeat())
    node.load(0, 0)  # no pack, or the wire to VBUS is loose
    messages = decode(node.run(1_500))
    assert node.health == "no battery"
    assert batteries(b"".join(bytes(m.get_msgbuf()) for m in messages))[-1].charge_state == (
        mav.MAV_BATTERY_CHARGE_STATE_UNHEALTHY
    )
    beat = [m for m in messages if m.get_type() == "HEARTBEAT"][-1]
    assert beat.system_status == mav.MAV_STATE_CRITICAL


def test_low_voltage_warning(make_node: MakeNode) -> None:
    node = make_node(cells=4)
    node.load(15.2, 5)
    node.run(1_000)
    node.load(3.4 * 4, 5)
    states = [m.charge_state for m in batteries(node.run(5_000))]
    assert states[0] == mav.MAV_BATTERY_CHARGE_STATE_OK
    assert states[-1] == mav.MAV_BATTERY_CHARGE_STATE_LOW
    node.load(3.2 * 4, 5)
    assert batteries(node.run(5_000))[-1].charge_state == mav.MAV_BATTERY_CHARGE_STATE_CRITICAL


def test_current_above_the_range_is_a_fault(make_node: MakeNode) -> None:
    node = make_node(shunt_ohm=0.1)
    node.load(15.2, 3)  # the range of this shunt ends at 0.82 A
    last = batteries(node.run(1_000))[-1]
    assert last.charge_state == mav.MAV_BATTERY_CHARGE_STATE_UNHEALTHY
    assert last.fault_bitmask == mav.MAV_BATTERY_FAULT_OVER_CURRENT
    assert last.current_battery == 81


def test_low_battery_with_clipped_current(make_node: MakeNode) -> None:
    node = make_node(shunt_ohm=0.1)
    node.load(3.4 * 4, 3)
    last = batteries(node.run(5_000))[-1]
    assert last.charge_state == mav.MAV_BATTERY_CHARGE_STATE_LOW
    assert last.fault_bitmask == mav.MAV_BATTERY_FAULT_OVER_CURRENT


def test_link_to_the_autopilot(make_node: MakeNode) -> None:
    node = make_node(system=42)
    node.load(15.2, 5)
    assert {m.get_srcSystem() for m in decode(node.run(1_000))} == {42}
    assert node.health == "link lost"
    node.receive(heartbeat(system=42))
    node.run(4_900)
    assert node.health == "ok"
    node.run(200)
    assert node.health == "link lost"


def test_other_heartbeats_are_ignored(make_node: MakeNode) -> None:
    node = make_node()
    node.load(15.2, 5)
    broken = bytearray(heartbeat())
    broken[12] ^= 0x01
    node.receive(heartbeat(255, mav.MAV_COMP_ID_MISSIONPLANNER, mav.MAV_AUTOPILOT_INVALID))
    node.receive(heartbeat(1, mav.MAV_COMP_ID_GIMBAL, mav.MAV_AUTOPILOT_INVALID))
    node.receive(heartbeat(2))  # another aircraft on the same radio network
    node.receive(bytes(broken))
    assert {m.get_srcSystem() for m in decode(node.run(1_000))} == {1}
    assert node.health == "link lost"


def test_clock_wraps_around(make_node: MakeNode) -> None:
    node = make_node(start_ms=2**32 - 3_000)
    node.load(15.2, 5)
    messages = decode(node.run(10_000))
    assert sum(m.get_type() == "HEARTBEAT" for m in messages) == 10
    assert sum(m.get_type() == "BATTERY_STATUS" for m in messages) == 20


def test_heartbeat_between_other_messages(make_node: MakeNode) -> None:
    node = make_node()
    node.load(15.2, 5)
    node.run(1_000)
    link = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    attitude = link.attitude_encode(1, 0.1, 0.2, 0.3, 0, 0, 0).pack(link)
    node.receive(b"boot text\r\n" + attitude + attitude + heartbeat())
    assert node.health == "ok"


def test_signature_belongs_to_the_frame(make_node: MakeNode) -> None:
    node = make_node()
    node.load(15.2, 5)
    node.run(1_000)
    link = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    link.signing.secret_key = bytes(32)
    link.signing.sign_outgoing = True
    signed = bytearray(link.attitude_encode(1, 0.1, 0.2, 0.3, 0, 0, 0).pack(link))
    signed[-13:-10] = b"\xfd\xff\x00"  # looks like the start of a long frame
    node.receive(bytes(signed) + heartbeat())
    assert node.health == "ok"


def test_noise_does_not_stop_the_parser(make_node: MakeNode) -> None:
    node = make_node()
    node.load(15.2, 5)
    node.run(1_000)
    noise = random.Random(1)
    for _ in range(200):
        node.receive(noise.randbytes(1000))
    assert node.health == "link lost"
    # A false start marker can swallow at most one frame of 280 bytes.
    node.receive(heartbeat() * 20)
    assert node.health == "ok"
