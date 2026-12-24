"""The drone does not reach its point: stop waiting and fly home."""

import socket
import threading
import time
from pathlib import Path

import pytest
from pymavlink.dialects.v20 import ardupilotmega
from test_failures import SilentDrone, events, need_simulator

from skysearch import demo, watch
from skysearch.drone import DroneError, Telemetry
from skysearch.flight import Flight
from skysearch.flightlog import FlightLog
from skysearch.planner import make_plan, to_position
from skysearch.progress import STUCK_AFTER_S, Progress
from skysearch.settings import load_settings

SMALL_FIELD = Path(__file__).parent.parent / "config/small_field.toml"


@pytest.fixture
def watcher():
    settings = load_settings(SMALL_FIELD)
    plan = make_plan(settings)
    return watch.Watcher(plan, settings, FlightLog(plan, settings))


def first_stuck(distances, step_s=0.25):
    progress = Progress()
    for number, distance in enumerate(distances):
        if progress.is_stuck("a point", distance, number * step_s):
            return number * step_s
    return None


def test_hanging_in_the_air_is_noticed_after_ten_seconds():
    assert first_stuck([20] * 100) == STUCK_AFTER_S == 10


def test_shaking_or_being_blown_away_is_not_progress():
    assert first_stuck([20 + (-1) ** n * 0.2 for n in range(100)]) == 10
    assert first_stuck([20 + n * 0.1 for n in range(100)]) == 10


def test_slow_progress_is_still_progress():
    assert first_stuck([40 - n * 0.025 for n in range(1000)]) is None  # 0.1 m/s


def test_short_stop_and_a_new_point_start_the_time_again():
    assert first_stuck([20] * 38 + [19] * 38 + [18] * 38) is None
    progress = Progress()
    assert not progress.is_stuck(1, 20, 0)
    assert not progress.is_stuck(1, 20, 9)
    assert not progress.is_stuck(2, 25, 18)
    assert progress.is_stuck(2, 25, 28)


def test_too_slow_flight_ends_with_the_same_words(watcher):
    flight = Flight(SilentDrone("GUIDED", silent_s=0), watcher.plan, watcher.settings)
    started = time.monotonic()
    with pytest.raises(DroneError, match="Point not reached"):
        flight._wait(lambda: False, 0.2, "Point not reached")
    assert time.monotonic() - started < 1


def hang(watcher, height_m, point=None):
    """The page sees a drone that stays in one place for 9 seconds."""
    place = to_position(watcher.plan.route[point] if point is not None else (0, 0),
                        watcher.settings.takeoff)
    for second in range(10):
        watcher.update(Telemetry(
            armed=True, mode="GUIDED", height_m=height_m, clock_s=100.0 + second,
            latitude=place[0], longitude=place[1],
            target=None if point is None else place,
        ))
    return watcher.problem


@pytest.mark.parametrize("height_m", [1.0, 7.08, 7.4])
def test_page_knows_that_the_takeoff_height_was_not_reached(watcher, height_m):
    assert hang(watcher, height_m) == watch.HEIGHT_NOT_REACHED


@pytest.mark.parametrize(("height_m", "point"), [(8.0, None), (8.0, 1), (6.5, 1)])
def test_page_knows_that_the_drone_does_not_fly_on(watcher, height_m, point):
    assert hang(watcher, height_m, point) == watch.POINT_NOT_REACHED


# --- Whole flights in the real simulator ---


def fly(failure, watcher, tmp_path, instance, flight_port=None):
    need_simulator()
    options = ["--settings", str(SMALL_FIELD), "--recording", str(tmp_path / "f.json"),
               "--picture", str(tmp_path / "f.svg")]
    return demo.run(failure, watcher, options, tmp_path / "sim", instance=instance,
                    speedup=5, flight_port=flight_port)


@pytest.mark.parametrize(("instance", "make"), [
    (201, demo.PointNotReached), (202, demo.TakeoffNotReached),
    (203, demo.NormalInStrongWind),
])
def test_stuck_in_the_simulator(watcher, tmp_path, capfd, instance, make):
    failure = make()
    code = fly(failure, watcher, tmp_path, instance)
    results = demo.check(failure, watcher, code)
    assert all(good for _, good in results), (results, events(watcher))
    if failure.problem:
        assert f"NOT FINISHED ({failure.problem})" in capfd.readouterr().out


class LosesOneTarget:
    """A radio link that swallows one single message: the way to line 2."""

    def __init__(self, drone_port):
        self._drone_port = drone_port
        self._server = socket.create_server(("127.0.0.1", 0))
        self.port = self._server.getsockname()[1]
        self.targets = 0
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        program, _ = self._server.accept()
        drone = socket.create_connection(("127.0.0.1", self._drone_port))
        threading.Thread(target=self._back, args=(drone, program), daemon=True).start()
        parser = ardupilotmega.MAVLink(None)
        parser.robust_parsing = True
        try:
            while data := program.recv(4096):
                for message in parser.parse_buffer(data) or []:
                    if message.get_type() == "SET_POSITION_TARGET_GLOBAL_INT":
                        self.targets += 1
                        if self.targets == 3:
                            continue
                    drone.sendall(message.get_msgbuf())
        except OSError:
            pass
        drone.close()

    def _back(self, drone, program):
        try:
            while data := drone.recv(4096):
                program.sendall(data)
        except OSError:
            pass


class NothingElse(demo.NormalInWind):
    needs_control = False
    wind_m_s = 0


def test_one_lost_message_does_not_leave_the_drone_hanging(watcher, tmp_path, capfd):
    wire = LosesOneTarget(5760 + 2040)
    fly(NothingElse(), watcher, tmp_path, 204, wire.port)
    assert "NOT FINISHED (Point not reached), 1 of 4 lines" in capfd.readouterr().out
    assert wire.targets == 3  # no new target after the failure
    assert demo._distance_home(watcher) < 1
    assert watcher.problem == watch.POINT_NOT_REACHED  # the page knows it too
