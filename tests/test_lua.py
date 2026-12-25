"""The ArduPilot script in Lua 5.3 with stand-ins for the ArduPilot functions.

The stand-ins follow libraries/AP_Scripting/docs/docs.lua of ArduPilot 4.7.3. They show that the
script reads the bytes correctly. scripts/sitl_check.py shows that ArduPilot accepts it.
"""

from collections.abc import Callable

import pytest
from lupa.lua53 import LuaRuntime
from pymavlink.dialects.v20 import ardupilotmega as mav
from simnode import ROOT, SimNode

SCRIPT = (ROOT / "ardupilot" / "battnode.lua").read_bytes()

STAND_INS = b"""
inbox, handed_over = {}, {}
mavlink, param, gcs, battery = {}, {}, {}, {}
function mavlink:init(queue, ids)
    assert(queue > 0 and ids > 0)
    free_ids = ids
end
function mavlink:register_rx_msgid(id)
    assert(free_ids > 0, "no registrations free")
    free_ids, registered = free_ids - 1, id
end
function mavlink:receive_chan() return table.remove(inbox, 1) end
function param:get(name) if name == system_parameter then return 1.0 end end
function gcs:send_text() end
function BattMonitorScript_State()
    local values = {}
    local state = {values = values}
    for _, name in ipairs({"healthy", "voltage", "current_amps", "consumed_mah"}) do
        state[name] = function(_, value) values[name] = value end
    end
    return state
end
function battery:handle_scripting(index, state)
    state.values.index = index
    handed_over[#handed_over + 1] = state.values
    return true
end
"""


def as_c_struct(frame: bytes) -> bytes:
    """mavlink_message_t as ArduPilot passes it: checksum first, payload filled with zeros."""
    length = frame[1]
    payload = frame[10 : 10 + length].ljust(255, b"\0")
    return frame[10 + length : 12 + length] + frame[:10] + payload


def run_script(frames: list[bytes], parameter: bytes = b"MAV_SYSID") -> list[dict[str, object]]:
    lua = LuaRuntime(encoding=None)
    lua.execute(STAND_INS)
    lua.globals()[b"system_parameter"] = parameter
    lua.globals()[b"inbox"] = lua.table_from([as_c_struct(f) for f in frames])
    lua.execute(SCRIPT)
    assert lua.globals()[b"registered"] == mav.MAVLINK_MSG_ID_BATTERY_STATUS
    return [
        {key.decode(): value for key, value in state.items()}
        for state in lua.globals()[b"handed_over"].values()
    ]


def battery_frames(data: bytes) -> list[bytes]:
    messages = mav.MAVLink(None).parse_buffer(data) or []
    return [bytes(m.get_msgbuf()) for m in messages if m.get_type() == "BATTERY_STATUS"]


def test_values_reach_the_battery_monitor(make_node: Callable[..., SimNode]) -> None:
    node = make_node()
    node.load(15.2, 12.34)
    state = run_script(battery_frames(node.run(60_000)))[-1]
    assert state["index"] == 0
    assert state["healthy"] is True
    assert state["voltage"] == pytest.approx(15.2, abs=0.002)
    assert state["current_amps"] == pytest.approx(12.34, abs=0.01)
    # ArduPilot adds up the current itself, so that a restart of the node does not reset it.
    assert "consumed_mah" not in state


def test_no_battery_voltage_is_unhealthy(make_node: Callable[..., SimNode]) -> None:
    node = make_node()
    node.load(0, 0)
    assert run_script(battery_frames(node.run(1_000)))[-1]["healthy"] is False


@pytest.mark.parametrize("volt", [15.2, 13.6])  # 13.6 V is a low battery at the same time
def test_clipped_current_is_unhealthy(make_node: Callable[..., SimNode], volt: float) -> None:
    node = make_node(shunt_ohm=0.1)
    node.load(volt, 20)
    state = run_script(battery_frames(node.run(5_000)))[-1]
    assert state["healthy"] is False
    assert state["voltage"] == pytest.approx(volt, abs=0.002)  # still good for a failsafe


def test_lost_sensor_is_unhealthy(make_node: Callable[..., SimNode]) -> None:
    node = make_node()
    node.connect_sensor(False)
    assert run_script(battery_frames(node.run(1_000))[-1:]) == [{"healthy": False, "index": 0}]


def frame(system: int, component: int, battery_id: int, centiampere: int = 100) -> bytes:
    link = mav.MAVLink(None, srcSystem=system, srcComponent=component)
    cells = [12000] + [0xFFFF] * 9
    message = link.battery_status_encode(battery_id, 0, 0, 0, cells, centiampere, 0, -1, -1)
    return bytes(message.pack(link))


def test_other_senders_are_ignored() -> None:
    assert len(run_script([frame(1, 180, 0)])) == 1
    assert run_script([frame(2, 180, 0), frame(1, 181, 0), frame(1, 180, 1)]) == []


def test_other_messages_are_ignored() -> None:
    """All scripts share one queue, so messages for another script can arrive here."""
    link = mav.MAVLink(None, srcSystem=1, srcComponent=180)
    beat = link.heartbeat_encode(mav.MAV_TYPE_BATTERY, mav.MAV_AUTOPILOT_INVALID, 0, 0, 4)
    assert run_script([bytes(beat.pack(link))]) == []


def test_unknown_current_is_left_out() -> None:
    assert "current_amps" not in run_script([frame(1, 180, 0, centiampere=-1)])[0]


def test_parameter_name_before_4_7() -> None:
    assert len(run_script([frame(1, 180, 0)], b"SYSID_THISMAV")) == 1
