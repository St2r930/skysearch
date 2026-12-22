"""Tests against the real ArduCopter simulator. Skipped if it is not built."""

import pytest

from skysearch.drone import Drone, DroneError


@pytest.fixture
def simulator(start_simulator):
    return start_simulator(5)


def test_return_height_and_speed_are_set_and_kept(simulator):
    with Drone(simulator) as drone:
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
    with Drone(simulator) as drone:
        drone.get_ready()
        drone.arm()
        assert drone.telemetry.armed
        drone.disarm()
        state = drone.telemetry
        assert not state.armed
        assert state.latitude == pytest.approx(-35.363261, abs=1e-4)
        assert state.battery_percent > 90
        assert abs(state.height_m) < 1
