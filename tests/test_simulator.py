"""Tests against the real ArduCopter simulator. Skipped if it is not built."""

import os
import subprocess
import time
from pathlib import Path

import pytest

from skysearch.drone import Drone, DroneError

ROOT = Path(__file__).parent.parent
SITL_DIR = Path(os.environ.get("SITL_DIR", Path.home() / "ardupilot-sitl"))
BINARY = SITL_DIR / "ardupilot/build/sitl/bin/arducopter"

pytestmark = pytest.mark.skipif(not BINARY.exists(), reason="simulator not built")


@pytest.fixture
def simulator(tmp_path):
    """Start a separate simulator, 10 times faster than real time."""
    with open(tmp_path / "sim.log", "w") as log:
        process = subprocess.Popen(
            [ROOT / "scripts/start_sim.sh", "--instance", "5", "--speedup", "10"],
            env={**os.environ, "RUN_DIR": str(tmp_path)},
            stdout=log, stderr=log,
        )
        yield "tcp:127.0.0.1:5810"
        process.kill()
        process.wait()


def connect(address):
    for _ in range(20):
        try:
            return Drone(address)
        except DroneError as error:
            if "Cannot connect" not in str(error):
                raise
            time.sleep(0.25)
    raise AssertionError("The simulator did not start")


def test_return_height_and_speed_are_set_and_kept(simulator):
    with connect(simulator) as drone:
        assert read_parameter(drone, "RTL_ALT_M") == 15  # ArduCopter's default
        drone.set_return(8, 2.5)
        assert read_parameter(drone, "RTL_ALT_M") == 8
        assert read_parameter(drone, "RTL_SPEED_MS") == 2.5
        with pytest.raises(DroneError, match="did not confirm"):
            drone.set_parameter("NO_SUCH_SETTING", 1)


def read_parameter(drone, name):
    reply = drone._ask(
        drone._link.mav.param_request_read_send,
        (*drone._target, name.encode(), -1),
        lambda m: m.get_type() == "PARAM_VALUE" and m.param_id == name,
    )
    return reply.param_value


def test_arms_and_disarms_on_the_ground(simulator):
    with connect(simulator) as drone:
        drone.set_mode("GUIDED")
        drone.wait_until_ready_to_arm()
        drone.arm()
        assert drone.telemetry.armed
        drone.disarm()
        state = drone.telemetry
        assert not state.armed
        assert state.latitude == pytest.approx(-35.363261, abs=1e-4)
        assert state.battery_percent > 90
        assert abs(state.height_m) < 1
