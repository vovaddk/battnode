"""Builds the node for the PC and drives it: same C++ core as the firmware, simulated INA226."""

import ctypes
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"
CORE = ROOT / "lib" / "battcore" / "src"
FLAGS = ["-std=c++17", "-O1", "-Wall", "-Wextra", "-Wconversion", "-Werror"]
HEALTH = ("ok", "link lost", "current clipped", "battery low", "no battery", "sensor lost")


def compiler() -> str:
    for name in (os.environ.get("CXX"), "g++", "clang++"):
        if name and shutil.which(name):
            return name
    sys.exit("A C++17 compiler is needed: g++ or clang++ on the PATH, or set CXX.")


def build(output: str, sources: list[Path], *extra: str) -> Path:
    BUILD.mkdir(exist_ok=True)
    target = BUILD / output
    includes = [f"-I{CORE}", f"-I{ROOT / 'sim'}"]
    core = sorted(CORE.glob("*.cpp"))
    # On Windows the C++ runtime goes into the file, so that it runs without the compiler's DLLs.
    static = ["-static"] if os.name == "nt" else []
    command = [compiler(), *FLAGS, *extra, *includes, *sources, *core, *static, "-o", target]
    subprocess.run([str(part) for part in command], check=True)
    return target


def build_library() -> Path:
    name = "battnode_sim.dll" if os.name == "nt" else "libbattnode_sim.so"
    pic = [] if os.name == "nt" else ["-fPIC"]
    return build(name, [ROOT / "sim" / "capi.cpp"], "-shared", *pic)


class SimNode:
    """One simulated node. The caller owns the clock, so tests do not have to wait."""

    def __init__(
        self,
        library: Path,
        *,
        shunt_ohm: float = 0.002,
        cells: int = 4,
        system: int = 1,
        start_ms: int = 0,
    ) -> None:
        lib = ctypes.CDLL(str(library))
        node, u32, size = ctypes.c_void_p, ctypes.c_uint32, ctypes.c_size_t
        lib.sim_create.restype = node
        lib.sim_create.argtypes = [u32, ctypes.c_uint8, ctypes.c_uint8]
        lib.sim_destroy.argtypes = [node]
        lib.sim_load.argtypes = [node, ctypes.c_double, ctypes.c_double]
        lib.sim_connect_sensor.argtypes = [node, ctypes.c_int]
        lib.sim_power_cycle_sensor.argtypes = [node, u32]
        lib.sim_receive.argtypes = [node, ctypes.c_char_p, size, u32]
        lib.sim_step.restype = size
        lib.sim_step.argtypes = [node, u32, ctypes.c_char_p, size]
        lib.sim_health.argtypes = [node, u32]
        lib.sim_sensor_resets.restype = u32
        lib.sim_sensor_resets.argtypes = [node]
        self._lib = lib
        self._node = lib.sim_create(round(shunt_ohm * 1e6), cells, system)
        self._buffer = ctypes.create_string_buffer(1024)
        self.now_ms = start_ms
        self.power_cycle_sensor()

    def close(self) -> None:
        if self._node:
            self._lib.sim_destroy(self._node)
            self._node = None

    def load(self, volt: float, ampere: float) -> None:
        self._lib.sim_load(self._node, volt, ampere)

    def connect_sensor(self, connected: bool) -> None:
        self._lib.sim_connect_sensor(self._node, int(connected))

    def power_cycle_sensor(self) -> None:
        self._lib.sim_power_cycle_sensor(self._node, self.now_ms)

    def receive(self, data: bytes) -> None:
        self._lib.sim_receive(self._node, data, len(data), self.now_ms)

    def step(self, now_ms: int) -> bytes:
        self.now_ms = now_ms % 2**32  # millis() has 32 bits
        size = self._lib.sim_step(self._node, self.now_ms, self._buffer, len(self._buffer))
        if size > len(self._buffer):
            raise RuntimeError("the output buffer is too small")
        return self._buffer.raw[:size]

    def run(self, duration_ms: int, step_ms: int = 10) -> bytes:
        out = bytearray()
        for _ in range(duration_ms // step_ms):
            out += self.step(self.now_ms + step_ms)
        return bytes(out)

    @property
    def health(self) -> str:
        return HEALTH[self._lib.sim_health(self._node, self.now_ms)]

    @property
    def sensor_resets(self) -> int:
        return self._lib.sim_sensor_resets(self._node)
