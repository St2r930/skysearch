"""The last option: land on the spot when flying home gets nowhere."""

import time
from dataclasses import replace
from pathlib import Path

import pytest
from fake_drone import FakeDrone
from test_failures import SilentDrone, events, need_simulator
from test_pilot import Wire

from skysearch import demo, watch
from skysearch import flight as flight_module
from skysearch.drone import MOTORS_ADVICE, DroneError, Listener, Telemetry
from skysearch.flight import Flight
from skysearch.flightlog import FlightLog
from skysearch.planner import make_plan, to_position
from skysearch.progress import WayHome
from skysearch.settings import load_settings

SMALL_FIELD = Path(__file__).parent.parent / "config/small_field.toml"


@pytest.fixture
def watcher():
    settings = load_settings(SMALL_FIELD)
    plan = make_plan(settings)
    return watch.Watcher(plan, settings, FlightLog(plan, settings))


def gives_up_after(distance_at, seconds=300, climb_at=lambda t: 0):
    way = WayHome()
    for step in range(seconds * 4):
        t = step / 4
        if way.is_impossible(distance_at(t), climb_at(t), t):
            return t
    return None


# --- When is the way home impossible? ---


def test_no_way_home_when_it_does_not_move():
    assert gives_up_after(lambda t: 20) == 20


def test_blown_away_fast_means_landing_sooner():
    assert gives_up_after(lambda t: 20 + 5 * t) == 2


def test_blown_away_slowly_is_noticed_too():
    assert gives_up_after(lambda t: 20 + 0.1 * t) == 20


def test_slow_flight_home_is_never_ended():
    assert gives_up_after(lambda t: max(0.1, 30 - 0.1 * t) if t < 290 else 0.1) is None


def test_a_gust_and_then_a_slow_way_home_is_not_ended():
    """Measured in 10.25 m/s wind: first pushed back, then 0.1 m/s."""
    def distance(t):
        return 21.6 + 0.5 * t if t < 5 else 24.1 - 0.11 * (t - 5)
    assert gives_up_after(distance, 180) is None


def test_climbing_first_is_progress():
    assert gives_up_after(lambda t: 20 if t < 25 else 20 - (t - 25),
                          40, climb_at=lambda t: max(0, 25 - t)) is None


def test_waiting_above_home_is_normal_but_not_for_ever():
    assert gives_up_after(lambda t: 0.2, 119) is None
    assert gives_up_after(lambda t: 0.2) == 120


# --- What the flight program does, with a pretend drone ---


class HangingDrone(SilentDrone):
    """It says that it flies home, but it stays where it is. Its clock is fast."""

    refuses = ()

    def __init__(self, mode="RTL"):
        self._started = time.monotonic()
        super().__init__(mode, silent_s=0)
        place = to_position((0, 20), (-35.363261, 149.165230))
        self._now = replace(self.telemetry, latitude=place[0], longitude=place[1],
                            clock_s=0.0)

    @property
    def telemetry(self):
        clock = (time.monotonic() - self._started) * 50
        return replace(self._now, clock_s=clock)

    @telemetry.setter
    def telemetry(self, value):
        self._now = value

    def set_mode(self, name):
        self.commands.append(name)
        if name in self.refuses:
            raise DroneError(f"refused {name}")
        self._now = replace(self._now, mode=name)
        if name == "LAND":
            self.lands_soon()


def test_program_orders_the_landing_and_leaves_the_fence_on(watcher):
    drone = HangingDrone()
    flight = Flight(drone, watcher.plan, watcher.settings)
    flight.problem = "Point not reached"
    flight._come_home()
    assert drone.commands == ["LAND"]  # not "fence off"
    assert flight.problem == "Point not reached + Can't fly home"


def test_drone_that_refuses_to_fly_home_lands(watcher):
    drone = HangingDrone("GUIDED")
    drone.refuses = ("RTL",)
    Flight(drone, watcher.plan, watcher.settings)._come_home()
    assert drone.commands == ["RTL"] * 3 + ["LAND"]


def test_program_orders_no_landing_when_the_pilot_has_the_drone(watcher):
    drone = HangingDrone()
    drone._now = replace(drone._now, pilot_took_over=True, pilot_has_control=True)
    with pytest.raises(flight_module.PilotTookOver):
        Flight(drone, watcher.plan, watcher.settings)._come_home()
    assert drone.commands == []


# --- On the ground, but the motors run ---


@pytest.fixture
def viewer():
    fake = FakeDrone()
    listener = Listener(fake.address, timeout_s=1)
    listener.close()
    yield listener
    fake.close()


def fly_heights(viewer, mode, heights, armed=True):
    """Give it one height a quarter of a second. Returns when it warned."""
    viewer._telemetry = Telemetry(armed=armed, mode=mode)
    viewer._lowest = None
    for number, height in enumerate(heights):
        viewer._telemetry = replace(
            viewer._telemetry, **viewer._watch_landing(height, number / 4)
        )
        if viewer.telemetry.motors_warning:
            return number / 4
    return None


def test_warns_five_seconds_after_the_landing(viewer):
    down = [8 - 0.125 * n for n in range(64)]  # 0.5 m/s, on the ground after 16 s
    assert fly_heights(viewer, "LAND", down + [0.0] * 40) == pytest.approx(21, abs=0.5)
    # The ground can be higher or lower than the takeoff point.
    assert fly_heights(viewer, "LAND", [h + 4 for h in down] + [4.0] * 40)


@pytest.mark.parametrize(("mode", "heights"), [
    ("LAND", [30 - 0.125 * n for n in range(240)]),  # still coming down
    ("RTL", [8.0] * 400),  # flying home, or waiting above home
    ("LOITER", [0.5] * 400), ("GUIDED", [8.0] * 400),
])
def test_does_not_say_landed_in_the_air(viewer, mode, heights):
    assert fly_heights(viewer, mode, heights) is None


def test_no_warning_when_the_motors_are_off(viewer):
    assert fly_heights(viewer, "LAND", [0.0] * 100, armed=False) is None


def test_warning_is_in_the_recording_for_the_page(watcher):
    t = Telemetry(armed=True, mode="LAND", height_m=0.0, landed_motors_on=True, clock_s=1.0,
                  latitude=-35.3631, longitude=149.1653)
    watcher.update(t)
    watcher.log.add(t)
    assert MOTORS_ADVICE in events(watcher)
    assert watcher.log.snapshot()["samples"][-1]["motors_warning"] == MOTORS_ADVICE


# --- Whole flights in the real simulator ---


def fly(failure, watcher, tmp_path, instance, wire=None):
    need_simulator()
    options = ["--settings", str(SMALL_FIELD), "--recording", str(tmp_path / "f.json"),
               "--picture", str(tmp_path / "f.svg")]
    code = demo.run(failure, watcher, options, tmp_path / "sim", instance=instance,
                    speedup=5, flight_port=wire and wire.port)
    results = demo.check(failure, watcher, code)
    assert all(good for _, good in results), (results, events(watcher))


@pytest.mark.parametrize(("instance", "make"), [
    (211, demo.NoWayHome), (212, demo.StuckOnWayHome), (213, demo.SlowWayHome),
])
def test_last_landing_in_the_simulator(watcher, tmp_path, instance, make):
    fly(make(), watcher, tmp_path, instance)


class EvenSlower(demo.SlowWayHome):
    speedup = 5
    wind_on_way_home_m_s = 10.25  # 0.1 m/s is left

    def is_time(self, watcher):  # half of the way, or the battery gets low first
        return watcher.point == 5 and 8 < demo._position(watcher)[0] < 15


def test_very_slow_way_home_in_the_simulator(watcher, tmp_path):
    fly(EvenSlower(), watcher, tmp_path, 214)


def test_pilot_in_strong_wind_gets_no_orders_from_us(watcher, tmp_path):
    wire = Wire(5760 + 2150)
    fly(demo.PilotNoWayHome(), watcher, tmp_path, 215, wire)
    assert "COMMAND_LONG" in wire.before
    assert wire.after == []
