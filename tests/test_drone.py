"""Connection, heartbeat and lost link, tested against the pretend drone."""

import time

import pytest
from fake_drone import FakeDrone

from skysearch import drone as drone_module
from skysearch.drone import Drone, DroneError


@pytest.fixture
def fake():
    drone = FakeDrone()
    yield drone
    drone.close()


def test_reads_mode_and_sends_heartbeats(fake, monkeypatch):
    monkeypatch.setattr(drone_module, "HEARTBEAT_PERIOD_S", 0.05)
    with Drone(fake.address, timeout_s=1) as drone:
        assert drone.telemetry.mode == "GUIDED"
        assert not drone.link_lost
        time.sleep(0.8)
        assert fake.heartbeats_received >= 3


def test_notices_when_the_link_is_lost(fake, monkeypatch):
    monkeypatch.setattr(drone_module, "LINK_LOST_AFTER_S", 0.3)
    with Drone(fake.address, timeout_s=1) as drone:
        fake.close()
        time.sleep(0.6)
        assert drone.link_lost
        with pytest.raises(DroneError):
            drone.disarm()


def test_clear_error_when_nothing_is_listening(fake):
    fake.close()
    with pytest.raises(DroneError, match="Cannot connect"):
        Drone(fake.address)
