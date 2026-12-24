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
from skysearch.drone import Drone, DroneError, Listener, Telemetry, mavlink
from skysearch.flight import Flight
from skysearch.flightlog import FlightLog
from skysearch.planner import gap_to_edge, make_plan, to_position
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

    def remove_fence(self):
        self.commands.append("fence off")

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
    printed = capfd.readouterr().out
    assert "NOT FINISHED" in printed and "The drone is out of reach" in printed


@pytest.mark.parametrize(("instance", "silent_s"), [(22, 2), (23, 4)])
def test_link_that_comes_back_does_not_restart_the_search(
    watcher, tmp_path, capfd, instance, silent_s
):
    """Real seconds; the drone's clock runs 5 times faster. Our program notices
    a lost link after 3, so the shorter one is seen only by the drone."""
    need_simulator()

    class LinkComesBack(demo.LostLink):
        def cause(self, test):
            super().cause(test)
            back = super().after_landing
            threading.Timer(silent_s, lambda: back(test.flight)).start()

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


# --- Low battery ---


@pytest.mark.parametrize("mode", ["GUIDED", "RTL"])
def test_critical_battery_beats_our_own_command_to_fly_home(watcher, mode):
    """The drone decides to land only once, so we must never undo that."""
    drone = SilentDrone(mode, silent_s=0)
    drone.telemetry = replace(drone.telemetry, battery_state="critical")
    flight = Flight(drone, watcher.plan, watcher.settings)
    flight._come_home()
    assert drone.commands == ["LAND"]
    assert flight.problem == "Battery almost empty"


def test_viewer_explains_a_battery_that_gets_worse(watcher):
    t = Telemetry(armed=True, mode="GUIDED", height_m=8.0,
                  latitude=-35.3631, longitude=149.1653)
    home = replace(t, mode="RTL")
    watcher.update(t)
    watcher.update(home, "Battery 1 is low 12.60V used 2706 mAh")
    watcher.update(home, "Battery 1 is critical 12.60V used 3036 mAh")
    watcher.update(replace(t, mode="LAND"))
    watcher.update(replace(t, mode="LAND"), "GCS + Battery Failsafe - Continuing Landing")
    assert events(watcher)[1:] == [
        "Low battery", "Low battery: flying home",
        "Battery almost empty", "Battery almost empty: landing here",
        "Lost link", "Battery almost empty + Lost link: landing here",
    ]
    assert watcher.modes_after_problem == ["RTL", "LAND"]


class LinkThenCritical(demo.CriticalAndLostLink):
    """The other order: already flying home because of the link."""

    problem = "Lost link + Battery almost empty"
    expected_modes = ["RTL", "LAND"]

    def cause(self, test):
        demo.LostLink.cause(self, test)
        demo._wait(lambda: test.watcher.mode == "RTL", 60, None, "the flight home")
        self.make_critical(test)


class LowAndLostLink(demo.LowBattery):
    problem = "Low battery + Lost link"

    def cause(self, test):
        demo.LostLink.cause(self, test)
        super().cause(test)

    def after_landing(self, flight):
        demo.LostLink.after_landing(self, flight)


class LowVoltage(demo.LowBattery):
    volts = 10.5

    def cause(self, test):
        test.control.set_parameter("SIM_BATT_VOLTAGE", self.volts)


class CriticalVoltage(LowVoltage):
    volts = 10.0
    problem = "Battery almost empty"
    expected_modes = ["LAND"]


@pytest.mark.parametrize(("instance", "make"), [
    (26, demo.LowBattery), (27, demo.LowThenCritical), (28, demo.CriticalAndLostLink),
    (29, LinkThenCritical), (30, LowAndLostLink), (31, LowVoltage), (32, CriticalVoltage),
])
def test_battery_problem_in_the_simulator(watcher, tmp_path, capfd, instance, make):
    need_simulator()
    failure = make()
    fly_and_fail(failure, watcher, tmp_path, instance)
    printed = capfd.readouterr().out
    assert "NOT FINISHED" in printed
    if make in (demo.LowBattery, LowVoltage):
        assert "NOT FINISHED (Low battery)" in printed
    if make in (demo.LowThenCritical, CriticalVoltage):
        assert "NOT FINISHED (Battery almost empty)" in printed


class NothingWrong(demo.LostLink):
    announcement = "TEST: nothing is wrong"

    def cause(self, test):
        pass

    def after_landing(self, flight):
        pass


@pytest.mark.parametrize(("instance", "field"), [(33, "small_field"), (34, "large_area")])
def test_normal_flight_does_not_start_the_protection(tmp_path, capfd, instance, field):
    """The large field is the hard one: it uses most of the simulated battery."""
    need_simulator()
    path = SMALL_FIELD.with_name(f"{field}.toml")
    settings = load_settings(path)
    plan = make_plan(settings)
    watcher = watch.Watcher(plan, settings, FlightLog(plan, settings))
    options = ["--settings", str(path), "--recording", str(tmp_path / "f.json"),
               "--picture", str(tmp_path / "f.svg")]
    code = demo.run(NothingWrong(), watcher, options, tmp_path / "sim",
                    instance=instance, speedup=10)
    printed = capfd.readouterr().out
    assert code == 0, printed
    assert f"finished, {plan.line_count} of {plan.line_count} lines" in printed
    assert watcher.problem is None
    left = watcher.log.snapshot()["samples"][-1]["battery"]
    assert settings.low_percent < left < 95


def test_does_not_start_with_an_empty_battery(start_simulator):
    settings = load_settings(SMALL_FIELD)
    address = start_simulator(35)
    with Drone(address) as drone:
        drone.set_battery_limits(settings)
        drone.get_ready()
        drone._command(mavlink.MAV_CMD_BATTERY_RESET, 1, 8)
        time.sleep(1)
        with pytest.raises(DroneError, match="(?i)battery"):
            drone.arm()
        assert not drone.telemetry.armed


def test_viewer_never_gives_low_battery_as_the_reason_to_land(watcher):
    t = Telemetry(armed=True, mode="RTL", height_m=8.0,
                  latitude=-35.3631, longitude=149.1653)
    watcher.update(t, "Battery 1 is low 12.60V used 2706 mAh")
    watcher.update(replace(t, mode="LAND"))  # the new mode comes first this time
    watcher.update(replace(t, mode="LAND"), "Battery 1 is critical 12.60V used 3036 mAh")
    assert events(watcher)[-3:] == [
        "Landing here", "Battery almost empty", "Battery almost empty: landing here"
    ]


# --- Lost or wrong GPS ---


@pytest.mark.parametrize("problem", ["lost", "jumped"])
@pytest.mark.parametrize("mode", ["GUIDED", "RTL"])
def test_bad_position_means_landing_and_never_flying_home(watcher, mode, problem):
    drone = SilentDrone(mode, silent_s=0)
    drone.telemetry = replace(drone.telemetry, position_problem=problem)
    Flight(drone, watcher.plan, watcher.settings)._come_home()
    assert drone.commands == ["LAND"]


def test_gps_that_comes_back_does_not_change_the_decision_to_land(watcher):
    drone = SilentDrone("GUIDED", silent_s=0)
    drone.telemetry = replace(drone.telemetry, position_problem="lost")
    flight = Flight(drone, watcher.plan, watcher.settings)
    with pytest.raises(DroneError, match="GPS lost"):
        flight._wait(lambda: False, 5, "a point")
    drone.telemetry = replace(drone.telemetry, position_problem=None)
    flight._come_home()
    assert drone.commands == ["LAND"]


class GpsLostInTakeoff(demo.GpsLost):
    def is_time(self, watcher):
        path = watcher.log.path
        return bool(path) and path[-1].height_m > 3


@pytest.mark.parametrize(("instance", "make"), [
    (71, demo.GpsLost), (72, demo.GpsJumped), (73, demo.GpsLostOnWayHome),
    (74, demo.GpsComesBack), (75, demo.GpsAndLinkLost), (76, GpsLostInTakeoff),
])
def test_gps_problem_in_the_simulator(watcher, tmp_path, capfd, instance, make):
    need_simulator()
    failure = make()
    fly_and_fail(failure, watcher, tmp_path, instance)
    said = events(watcher)
    assert said[-1] == "Landed, motors off"
    assert "NOT FINISHED" in capfd.readouterr().out
    samples = watcher.log.snapshot()["samples"]
    assert not all(s["trusted"] for s in samples)
    assert all(s["true"] for s in samples[5:])
    if make is not demo.GpsAndLinkLost:
        assert "flying home" not in " ".join(said[said.index(failure.problem):])


@pytest.mark.parametrize(("instance", "field"), [(77, "small_field"), (78, "large_area")])
def test_wind_alone_does_not_start_any_protection(tmp_path, capfd, instance, field):
    need_simulator()
    path = SMALL_FIELD.with_name(f"{field}.toml")
    settings = load_settings(path)
    plan = make_plan(settings)
    watcher = watch.Watcher(plan, settings, FlightLog(plan, settings))
    failure = demo.NormalInWind()
    options = ["--settings", str(path), "--recording", str(tmp_path / "f.json"),
               "--picture", str(tmp_path / "f.svg")]
    code = demo.run(failure, watcher, options, tmp_path / "sim", instance=instance, speedup=8)
    results = demo.check(failure, watcher, code)
    assert all(good for _, good in results), (results, capfd.readouterr().out)
    assert all(s["trusted"] for s in watcher.log.snapshot()["samples"])


# --- The fence ---


def test_landing_with_a_wrong_position_switches_the_fence_off(watcher):
    """Crossing it would change the landing to flying home."""
    drone = SilentDrone("LAND", silent_s=0)
    drone.telemetry = replace(drone.telemetry, position_problem="jumped")
    drone.lands_soon()
    Flight(drone, watcher.plan, watcher.settings)._come_home()
    assert drone.commands == ["fence off"]


@pytest.mark.parametrize(("crossed", "words"), [("side", "Fence crossed"), ("top", "Too high")])
def test_crossing_the_fence_ends_the_search(watcher, crossed, words):
    drone = SilentDrone("GUIDED", silent_s=0)
    drone.telemetry = replace(drone.telemetry, fence_crossed=crossed)
    with pytest.raises(DroneError, match=words):
        Flight(drone, watcher.plan, watcher.settings)._wait(lambda: False, 5, "a point")


class FenceThenCritical(demo.FencePushed):
    """Two problems: with an almost empty battery it must not fly on."""

    def push_out(self, test):
        super().push_out(test)
        test.control.almost_reach(test.watcher.settings.critical_percent)


class GpsBackOutsideTheFence(demo.GpsLost):
    """Wind carries it past the fence. Then GPS is good again, so the drone
    sees a real crossing. It must still not leave the landing."""

    wind_m_s = 5

    def break_it(self, test):
        test.control.set_parameter("SIM_WIND_DIR", 0)  # to the near side
        super().break_it(test)
        demo._wait(lambda: demo.past_fence(test.watcher)[0] > 1, 60, None, "the drift")
        test.control.set_gps(True)


def test_gps_that_comes_back_outside_the_fence_does_not_stop_the_landing(
    watcher, tmp_path, capfd
):
    need_simulator()
    fly_and_fail(GpsBackOutsideTheFence(), watcher, tmp_path, 117)
    assert watcher.gps_came_back


@pytest.mark.parametrize(("instance", "make"), [
    (111, demo.FencePushed), (112, demo.FenceTooHigh), (113, demo.FenceAfterKill),
    (114, demo.StartOutside),
])
def test_fence_in_the_simulator(watcher, tmp_path, capfd, instance, make):
    need_simulator()
    fly_and_fail(make(), watcher, tmp_path, instance)
    times = {e["text"]: e["t"] for e in watcher.log.snapshot()["events"]}
    if make is demo.FenceAfterKill:
        killed = times["TEST: flight program killed now"]
        # Only the fence can have turned it: the lost link was noticed later.
        assert killed < times["Fence crossed: flying home"] < times["Lost link"]


class CriticalJustBeforeTheFence(demo.FencePushed):
    """The drone lands, but braking still carries it over the fence. Flying
    home from there with an almost empty battery would be wrong."""

    before_fence_m = 3.5

    def push_out(self, test):
        watcher = test.watcher
        speed = (watcher.settings.speed_m_s, 0, 0)
        self.push(test, speed, lambda: gap_to_edge(
            demo._position(watcher), watcher.plan.fence) < self.before_fence_m)
        test.control.almost_reach(watcher.settings.critical_percent)
        super().push_out(test)


def test_fence_does_not_undo_a_landing_with_an_almost_empty_battery(watcher, tmp_path):
    need_simulator()
    options = ["--settings", str(SMALL_FIELD), "--recording", str(tmp_path / "f.json"),
               "--picture", str(tmp_path / "f.svg")]
    demo.run(CriticalJustBeforeTheFence(), watcher, options, tmp_path / "sim",
             instance=118, speedup=3)
    assert set(watcher.problem.split(" + ")) == {"Battery almost empty", "Fence crossed"}
    assert watcher.modes_after_problem[-1] == "LAND"
    assert demo._distance_home(watcher) > 20  # it did not fly home


def test_almost_empty_battery_outside_the_fence_means_landing(watcher, tmp_path):
    need_simulator()
    options = ["--settings", str(SMALL_FIELD), "--recording", str(tmp_path / "f.json"),
               "--picture", str(tmp_path / "f.svg")]
    demo.run(FenceThenCritical(), watcher, options, tmp_path / "sim", instance=115, speedup=5)
    assert watcher.problem == "Fence crossed + Battery almost empty"
    assert watcher.modes_after_problem == ["RTL", "LAND"]
    assert demo._distance_home(watcher) > 4


def test_drone_keeps_the_new_fence_and_not_the_old_one(start_simulator):
    plan = make_plan(load_settings(SMALL_FIELD))
    with Drone(start_simulator(116)) as drone:
        for fence in (plan.fence, plan.area):
            corners = [to_position(p, (-35.363261, 149.165230)) for p in fence]
            drone.set_fence(corners, 11)
            assert drone._read_fence() == [
                (round(a * 1e7), round(b * 1e7)) for a, b in corners
            ]
        drone.remove_fence()
        assert drone.get_parameter("FENCE_ENABLE") == 0
