import os
import subprocess

from simnode import ROOT, build


def test_core() -> None:
    sanitize = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    extra = sanitize if os.environ.get("SANITIZE") else []
    name = "test_core.exe" if os.name == "nt" else "test_core"
    program = build(name, [ROOT / "tests" / "test_core.cpp"], *extra)
    result = subprocess.run([str(program)], capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
