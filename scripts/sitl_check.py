"""Connects the simulated node to the ArduPilot simulator (SITL) and checks what arrives.

    uv run python scripts/sitl_check.py path/to/ArduCopter.elf

Four simulators run at the same time, one for each scenario below. Their serial ports connect to
this script on 127.0.0.1. The simulator also opens UDP port 5501 for a remote control. That is not
needed here, so access can be refused if a firewall asks. Everything runs in real time.
"""

import argparse
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from pymavlink.dialects.v20 import ardupilotmega as mav
from simnode import ROOT, SimNode, build_library

AUTOPILOT = mav.MAV_COMP_ID_AUTOPILOT1
NODE = mav.MAV_COMP_ID_BATTERY
UNHEALTHY = mav.MAV_BATTERY_CHARGE_STATE_UNHEALTHY
FORCE_ARM = 21196

PARAMETERS = {
    "FRAME_CLASS": 1,
    "SCR_ENABLE": 1,
    "BATT_MONITOR": 29,
    "BATT_LOW_VOLT": 14,
    "BATT_LOW_TIMER": 3,
    "BATT_FS_LOW_ACT": 1,  # land
    "DISARM_DELAY": 0,
    "FS_THR_ENABLE": 0,
}


class Bench:
    """One simulator with a node on SERIAL1 and a small ground station on SERIAL0."""

    def __init__(self, simulator: Path, library: Path, folder: Path, *, script: bool) -> None:
        folder.mkdir()
        (folder / "scripts").mkdir()
        if script:
            shutil.copy(ROOT / "ardupilot" / "battnode.lua", folder / "scripts")
        text = "".join(f"{name} {value}\n" for name, value in PARAMETERS.items())
        (folder / "check.parm").write_text(text, encoding="ascii", newline="\n")

        self.node = SimNode(library, shunt_ohm=0.002, cells=4)
        self.node.load(15.2, 12)
        self.node_talks = True
        self.texts: list[str] = []
        self.latest: dict[tuple[int, str], mav.MAVLink_message] = {}
        self.link = mav.MAVLink(None, srcSystem=255, srcComponent=mav.MAV_COMP_ID_MISSIONPLANNER)
        self.link.robust_parsing = True
        self.lock = threading.Lock()
        self.running = True
        self.error: BaseException | None = None

        station, vehicle = (socket.create_server(("127.0.0.1", 0)) for _ in range(2))
        ports = [server.getsockname()[1] for server in (station, vehicle)]
        command = [str(simulator), "--model", "quad", "--defaults", "check.parm", "--wipe"]
        command += ["--home", "0,0,0,0"]
        for index, port in enumerate(ports):
            command += [f"--serial{index}", f"tcpclient:127.0.0.1:{port}"]
        for index in (2, 5, 6, 7, 8):
            command += [f"--serial{index}", "none:0"]
        self.log = (folder / "simulator.log").open("wb")
        self.process = subprocess.Popen(
            command,
            cwd=folder,
            stdin=subprocess.DEVNULL,
            stdout=self.log,
            stderr=subprocess.STDOUT,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        self.station = self.accept(station)
        self.vehicle = self.accept(vehicle)
        self.thread = threading.Thread(target=self.guard)
        self.thread.start()

    @staticmethod
    def accept(server: socket.socket) -> socket.socket:
        server.settimeout(20)
        with server:
            connection, _ = server.accept()
        connection.settimeout(0.002)
        return connection

    def guard(self) -> None:
        try:
            self.pump()
        except BaseException as error:
            self.error = error

    def pump(self) -> None:
        start = time.monotonic()
        next_beat = 0.0
        while self.running:
            now = time.monotonic() - start
            with self.lock:
                self.node.receive(receive(self.vehicle))
                frames = self.node.step(int(now * 1000))
                if frames and self.node_talks:
                    self.vehicle.sendall(frames)
                for message in self.link.parse_buffer(receive(self.station)) or []:
                    self.latest[message.get_srcComponent(), message.get_type()] = message
                    if message.get_type() == "STATUSTEXT":
                        self.texts.append(message.text)
                if now >= next_beat:
                    next_beat = now + 1
                    beat = self.link.heartbeat_encode(
                        mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0
                    )
                    self.station.sendall(beat.pack(self.link))
                    for wanted in (
                        mav.MAVLINK_MSG_ID_BATTERY_STATUS,
                        mav.MAVLINK_MSG_ID_SYS_STATUS,
                    ):
                        self.command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, wanted, 200_000)

    def command(self, command: int, *values: float) -> None:
        padded = [*values, *[0] * (7 - len(values))]
        message = self.link.command_long_encode(1, AUTOPILOT, command, 0, *padded)
        self.station.sendall(message.pack(self.link))

    def battery(self, component: int = AUTOPILOT) -> mav.MAVLink_battery_status_message | None:
        return self.latest.get((component, "BATTERY_STATUS"))

    def healthy(self) -> bool:
        message = self.battery()
        return message is not None and message.charge_state != UNHEALTHY

    def change(self, action: Callable[[], None]) -> None:
        with self.lock:
            action()

    def mute(self, muted: bool) -> None:
        self.node_talks = not muted

    def wait(self, condition: Callable[[], bool], seconds: float) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.error:
                raise RuntimeError("the connection to the simulator broke") from self.error
            with self.lock:
                if condition():
                    return True
            time.sleep(0.05)
        return False

    def close(self) -> None:
        self.running = False
        if hasattr(self, "thread"):
            self.thread.join()
        self.process.kill()
        self.process.wait()
        self.log.close()
        self.node.close()


def receive(connection: socket.socket) -> bytes:
    try:
        return connection.recv(65536)
    except TimeoutError:
        return b""


def reads(message: mav.MAVLink_battery_status_message | None, volt: float, ampere: float) -> bool:
    return (
        message is not None
        and abs(message.voltages[0] - volt * 1000) <= 10
        and abs(message.current_battery - ampere * 100) <= 2
    )


Results = list[tuple[str, bool]]


def ready(bench: Bench) -> bool:
    return bench.wait(lambda: reads(bench.battery(), 15.2, 12) and bench.healthy(), 30)


def measures(bench: Bench) -> Results:
    results = [
        ("ArduPilot measures 15.2 V and 12 A as its own battery", ready(bench)),
        ("the node hears the autopilot", bench.wait(lambda: bench.node.health == "ok", 10)),
        (
            "the message of the node also reaches the ground station",
            bench.wait(lambda: reads(bench.battery(NODE), 15.2, 12), 10),
        ),
    ]
    before, start = bench.battery(), time.monotonic()
    time.sleep(10)
    after, elapsed = bench.battery(), time.monotonic() - start
    used = after.current_consumed - before.current_consumed if before and after else 0
    expected = 12 * elapsed / 3.6
    name = f"ArduPilot adds up the charge: {used} mAh, expected {expected:.0f}"
    return [*results, (name, abs(used - expected) <= 3)]


def faults(bench: Bench) -> Results:
    node = bench.node
    results = [("the battery is healthy at first", ready(bench))]
    for name, fault, repair in (
        (
            "a lost sensor",
            lambda: node.connect_sensor(False),
            lambda: node.connect_sensor(True),
        ),
        ("a loose wire, 0 V,", lambda: node.load(0, 0), lambda: node.load(15.2, 12)),
        ("a current above the range", lambda: node.load(15.2, 60), lambda: node.load(15.2, 12)),
        ("a silent node", lambda: bench.mute(True), lambda: bench.mute(False)),
    ):
        bench.change(fault)
        noticed = bench.wait(lambda: not bench.healthy(), 10)
        bench.change(repair)
        results.append((f"{name} is unhealthy", noticed))
        results.append(("  and healthy again afterwards", bench.wait(bench.healthy, 10)))
    return results


def failsafe(bench: Bench) -> Results:
    results = [("the battery is healthy at first", ready(bench))]

    def armed() -> bool:
        beat = bench.latest.get((AUTOPILOT, "HEARTBEAT"))
        return beat is not None and bool(beat.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)

    # Arming is refused until the simulated copter knows its attitude, so it is tried repeatedly.
    for _ in range(40):
        bench.change(lambda: bench.command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1, FORCE_ARM))
        if bench.wait(armed, 1):
            break
    results.append(("the simulated copter arms", armed()))
    bench.change(lambda: bench.node.load(13.6, 12))
    low = bench.wait(lambda: any("Battery 1 is low" in text for text in bench.texts), 12)
    return [*results, ("the battery failsafe of ArduPilot acts at 13.6 V", low)]


def no_script(bench: Bench) -> Results:
    return [
        (
            "without the script the message is forwarded",
            bench.wait(lambda: reads(bench.battery(NODE), 15.2, 12), 30),
        ),
        (
            "without the script ArduPilot does not use it",
            not bench.wait(lambda: reads(bench.battery(), 15.2, 12), 10),
        ),
    ]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("simulator", type=Path)
    simulator = parser.parse_args().simulator.resolve()
    library = build_library()

    def run(scenario: Callable[[Bench], Results]) -> Results:
        name = scenario.__name__
        bench = Bench(simulator, library, folder / name, script=scenario is not no_script)
        try:
            return scenario(bench)
        finally:
            bench.close()
            print(f"--- {name}, messages of ArduPilot:", *dict.fromkeys(bench.texts), sep="\n")

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as temporary:
        folder = Path(temporary)
        with ThreadPoolExecutor(4) as pool:
            scenarios = (measures, faults, failsafe, no_script)
            results = [row for rows in pool.map(run, scenarios) for row in rows]
    print("---")
    for name, passed in results:
        print("ok    " if passed else "FAILED", name)
    return 0 if all(passed for _, passed in results) else 1


if __name__ == "__main__":
    sys.exit(main())
