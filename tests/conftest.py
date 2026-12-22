"""Shared helper: start separate, faster simulators for tests."""

import os
import subprocess
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).parent.parent
SITL_DIR = Path(os.environ.get("SITL_DIR", Path.home() / "ardupilot-sitl"))
BINARY = SITL_DIR / "ardupilot/build/sitl/bin/arducopter"


@pytest.fixture
def start_simulator(tmp_path):
    """Call it with an instance number to get the simulator's address.

    Each number uses its own ports, away from a simulator you started yourself.
    """
    if not BINARY.exists():
        pytest.skip("simulator not built")
    processes = []

    def start(instance, speedup=10):
        folder = tmp_path / f"sim{instance}"
        folder.mkdir()
        log_path = folder / "sim.log"
        with open(log_path, "w") as log:
            processes.append(subprocess.Popen(
                [ROOT / "scripts/start_sim.sh",
                 "--instance", str(instance), "--speedup", str(speedup)],
                env={**os.environ, "RUN_DIR": str(folder)}, stdout=log, stderr=log,
            ))
        deadline = time.monotonic() + 15
        while "Waiting for connection" not in log_path.read_text():
            assert time.monotonic() < deadline, log_path.read_text()
            time.sleep(0.1)
        return f"tcp:127.0.0.1:{5760 + 10 * instance}"

    yield start
    for process in processes:
        process.kill()
        process.wait()
