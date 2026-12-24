"""Things that go wrong: the drone must come down safely and stay out of the search."""

import threading
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from fake_drone import FakeDrone

from skysearch import demo, watch
from skysearch import flight as flight_module
from skysearch.drone import Drone, DroneError, Listener, Telemetry
from skysearch.flight import Flight
from skysearch.flightlog import FlightLog
from skysearch.planner import make_plan
from skysearch.settings import load_settings

SMALL_FIELD = Path(__file__).parent.parent / "config/small_field.toml"


@pytest.fixture
def watcher():
    settings = load_settings(SMALL_FIELD)
    plan = make_plan(settings)
    return watch.Watcher(plan, settings, FlightLog(plan, settings))


def events(watcher):
    return [event["text"] for event in watcher.log.snapshot()["events"]]


# --- The viewer only looks ---


def test_viewer_sends_no_heartbeat_and_has_no_commands():
    fake = FakeDrone()
    try:
        with Listener(fake.address, timeout_s=1) as viewer:
            time.sleep(1.5)  # a flight program would have sent two by now
            assert viewer.telemetry.mode == "GUIDED"
            assert viewer._link.mav.srcSystem != Drone.system_id == 255
        assert fake.heartbeats_received == 0
        assert fake.arm_commands == 0
    finally:
        fake.close()
    for command in ("arm", "disarm", "set_mode", "set_parameter", "take_off", "go_to"):
        assert hasattr(Drone, command) and not hasattr(Listener, command)


@pytest.mark.parametrize("reason_first", [True, False])
def test_viewer_explains_a_lost_link(watcher, reason_first):
    t = Telemetry(armed=True, mode="GUIDED", height_m=8.0,
                  latitude=-35.3631, longitude=149.1653, target=watcher.plan.waypoints[3])
    home = replace(t, mode="RTL")
    watcher.update(t)
    if reason_first:
        watcher.update(t, "GCS Failsafe")
        watcher.update(home)
    else:
        watcher.update(home)
        watcher.update(home, "GCS Failsafe")
    watcher.update(replace(home, armed=False))
    said = events(watcher)
    assert said[:2] == ["Motors running, taking off", "Searching along line 2"]
    assert said[-3:] == ["Lost link", "Lost link: flying home", "Landed, motors off"]
    assert watcher.modes_after_problem == ["RTL"]
    assert not watcher.searched_after_problem


def test_viewer_notices_a_search_after_the_failure(watcher):
    t = Telemetry(armed=True, mode="GUIDED", target=watcher.plan.waypoints[1])
    watcher.update(t)
    watcher.update(t, "GCS Failsafe")
    watcher.update(replace(t, target=watcher.plan.waypoints[2]))
    assert watcher.searched_after_problem


# --- The flight program after a lost link, with a pretend drone ---


class SilentDrone:
    """Link lost. It comes back after a moment, with the drone in `mode`."""

    link_closed = False

    def __init__(self, mode, silent_s=0.2):
        self.telemetry = Telemetry(armed=True, mode=mode, height_m=8.0,
                                   latitude=-35.363261, longitude=149.165230)
        self.commands = []
        self._back = time.monotonic() + silent_s

    @property
    def link_lost(self):
        return time.monotonic() < self._back

    def set_mode(self, name):
        assert not self.link_lost
        self.commands.append(name)
        self.telemetry = replace(self.telemetry, armed=False)

    def lands_soon(self):
        def land():
            self.telemetry = replace(self.telemetry, armed=False)
        threading.Timer(0.5, land).start()


@pytest.mark.parametrize(("mode", "commands"), [("GUIDED", ["RTL"]), ("RTL", []), ("LAND", [])])
def test_when_the_link_returns_the_flight_home_goes_on(watcher, mode, commands):
    drone = SilentDrone(mode)
    if not commands:
        drone.lands_soon()
    Flight(drone, watcher.plan, watcher.settings)._come_home()
    assert drone.commands == commands  # nothing else, so never a new search


def test_link_that_ended_for_good_is_reported_at_once(watcher):
    drone = SilentDrone("GUIDED", silent_s=60)
    drone.link_closed = True
    started = time.monotonic()
    with pytest.raises(DroneError, match="did NOT see"):
        Flight(drone, watcher.plan, watcher.settings)._come_home()
    assert time.monotonic() - started < 1
    assert drone.commands == []


def test_the_search_ends_if_the_drone_goes_home_by_itself(watcher):
    drone = SilentDrone("RTL", silent_s=0)
    flight = Flight(drone, watcher.plan, watcher.settings)
    with pytest.raises(DroneError, match="stopped the search by itself"):
        flight._wait(lambda: False, 5, "a point")
    assert flight_module.COMING_DOWN == ("RTL", "LAND")


# --- Whole flights in the real simulator ---


def fly_and_fail(failure, watcher, tmp_path, instance):
    options = ["--settings", str(SMALL_FIELD), "--recording", str(tmp_path / "f.json"),
               "--picture", str(tmp_path / "f.svg")]
    code = demo.run(failure, watcher, options, tmp_path / "sim", instance=instance, speedup=5)
    results = demo.check(failure, watcher, code)
    assert all(good for _, good in results), (results, events(watcher))


def need_simulator():
    from conftest import BINARY
    if not BINARY.exists():
        pytest.skip("simulator not built")


def test_lost_link_brings_the_drone_home(watcher, tmp_path, capfd):
    need_simulator()
    failure = demo.LostLink()
    fly_and_fail(failure, watcher, tmp_path, 21)
    times = {e["text"]: e["t"] for e in watcher.log.snapshot()["events"]}
    waited = times["Lost link"] - times[f"{failure.announcement}"]
    assert 3 < waited < 7  # the drone decided this alone, after its 5 seconds
    assert "NOT FINISHED" in capfd.readouterr().out


@pytest.mark.parametrize(("instance", "silent_s"), [(22, 2), (23, 4)])
def test_link_that_comes_back_does_not_restart_the_search(
    watcher, tmp_path, capfd, instance, silent_s
):
    """Real seconds; the drone's clock runs 5 times faster. Our program notices
    a lost link after 3, so the shorter one is seen only by the drone."""
    need_simulator()

    class LinkComesBack(demo.LostLink):
        def cause(self, flight):
            super().cause(flight)
            threading.Timer(silent_s, lambda: super(LinkComesBack, self).after_landing(flight)).start()

    fly_and_fail(LinkComesBack(), watcher, tmp_path, instance)
    said = events(watcher)
    assert "Link is back, the search stays off" in said
    assert said.index("Link is back, the search stays off") < said.index("Landed, motors off")
    printed = capfd.readouterr().out
    assert "NOT FINISHED" in printed and "Landed. Motors are off." in printed
    assert ("The link is back" in printed) == (silent_s > 3)


@pytest.mark.parametrize(
    ("instance", "failure"), [(24, demo.KilledInSearch()), (25, demo.KilledInTakeoff())]
)
def test_killed_flight_program_brings_the_drone_home(
    watcher, tmp_path, capfd, instance, failure
):
    need_simulator()
    fly_and_fail(failure, watcher, tmp_path, instance)
    log = watcher.log.snapshot()
    times = {e["text"]: e["t"] for e in log["events"]}
    killed = times[failure.announcement]
    assert 3 < times["Lost link"] - killed < 7
    at_kill = min(log["samples"], key=lambda s: abs(s["t"] - killed))
    in_takeoff = isinstance(failure, demo.KilledInTakeoff)
    assert (at_kill["height"] < 6) == in_takeoff
    assert ("Searching along line 2" in times) != in_takeoff
    # It went up to the return height at most, then down to the ground.
    assert max(s["height"] for s in log["samples"]) < 9
    assert log["samples"][-1]["height"] < 0.5
    # The killed program had no chance to say anything about it.
    printed = capfd.readouterr().out
    assert "Returning" not in printed and "Landed." not in printed


def test_viewer_says_landing_only_when_the_drone_goes_down(watcher):
    t = Telemetry(armed=True, mode="RTL", latitude=-35.363261, longitude=149.165230)
    for height in (2.0, 5.0, 8.0):
        watcher.update(replace(t, height_m=height))
    assert "Landing" not in events(watcher)
    watcher.update(replace(t, height_m=7.0))
    assert events(watcher)[-1] == "Landing"
