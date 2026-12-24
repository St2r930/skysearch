"""Cause a failure on purpose in a simulator of our own, and check the result.

This program is the viewer. It starts a simulator and a flight program as
separate programs, breaks something in the middle of the flight, and watches
what the drone does.
"""

import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

from skysearch import watch
from skysearch.drone import DRONE_NOTICES_AFTER_S, Drone, DroneError, mavlink
from skysearch.planner import to_metres

START_SIMULATOR = Path("scripts/start_sim.sh")
INSTANCE = 20  # its own ports, away from a simulator that you started
LANDED_WITHIN_M = 1.0
TAKEOFF_KILL_M = 1.0  # already in the air, but far from the full height
LANDED_HERE_WITHIN_M = 4.0  # it needs a moment to stop before it goes down
FAR_FROM_HOME_M = 4.0
METRES_PER_DEGREE = 111_319  # of latitude
GPS_JUMP_M = 30
JUMP_CHASE_M = 10  # stopping takes about 6 m; more would mean chasing the jump
JUST_ABOVE_PERCENT = 0.2  # the flight uses this up in about a second


class SimulatorControl(Drone):
    """Changes the simulated battery, GPS and wind. A third connection, not the flight program.

    Like the viewer it sends no heartbeat, so it does not count as our link.
    """

    system_id = 253

    def _send_heartbeat(self):
        pass

    def almost_reach(self, limit_percent):
        """Set the battery just above a limit; the flight does the rest.

        Going below it directly would not work: the drone then thinks that it
        has already dealt with this limit.
        """
        self._command(
            mavlink.MAV_CMD_BATTERY_RESET, 1, limit_percent + JUST_ABOVE_PERCENT
        )

    def set_wind(self, speed_m_s):
        """The same wind at every height, blowing from south to north."""
        self.set_parameter("SIM_WIND_T", 1)  # 1: not weaker near the ground
        self.set_parameter("SIM_WIND_DIR", 180)
        self.set_parameter("SIM_WIND_SPD", speed_m_s)

    def set_gps(self, on):
        self.set_parameter("SIM_GPS1_ENABLE", int(on))

    def move_gps(self, metres_north):
        self.set_parameter("SIM_GPS1_GLTCH_X", metres_north / METRES_PER_DEGREE)


class LostLink:
    """The flight program keeps running, but its radio link is dead."""

    name = "link"
    title = "Lost link"
    moment = "line 2"
    problem = watch.LOST_LINK
    expected_modes = ["RTL"]  # what the drone does after the problem, in order
    needs_control = False  # of the simulated battery, GPS or wind
    wind_m_s = 0
    speedup = 1
    announcement = (
        f"TEST: link cut. The drone should notice in {DRONE_NOTICES_AFTER_S} seconds"
    )

    def is_time(self, watcher):
        return watcher.point == 3  # searching along line 2

    def cause(self, test):
        test.flight.send_signal(signal.SIGUSR1)

    def after_landing(self, flight):
        flight.send_signal(signal.SIGUSR2)  # so that the program can finish

    def extra_checks(self, flight_exit_code):
        return []


class KilledInSearch(LostLink):
    """The flight program is ended by force. It cannot react or say goodbye."""

    name = "kill_search"
    title = "Flight program killed during the search"
    announcement = (
        "TEST: flight program killed. The drone should notice in "
        f"{DRONE_NOTICES_AFTER_S} seconds"
    )

    def cause(self, test):
        test.flight.kill()  # the same as kill -9, and only for this one program

    def after_landing(self, flight):
        pass  # it is gone

    def extra_checks(self, flight_exit_code):
        return [("The flight program was really killed", flight_exit_code == -signal.SIGKILL)]


class KilledInTakeoff(KilledInSearch):
    name = "kill_takeoff"
    title = "Flight program killed during takeoff"
    moment = "the takeoff"

    def is_time(self, watcher):
        path = watcher.log.path
        return watcher.flying and path[-1].height_m >= TAKEOFF_KILL_M


class LowBattery(LostLink):
    """Enough left for the way home, not for the search."""

    name = "battery_low"
    title = "Low battery"
    moment = "the end of line 1"
    problem = watch.LOW_BATTERY
    announcement = "TEST: battery drained to the low limit"
    needs_control = True

    def is_time(self, watcher):
        # Far from home, so that there is a way home to look at.
        return watcher.point == 1 and _distance_home(watcher) > 15

    def cause(self, test):
        test.control.almost_reach(test.watcher.settings.low_percent)

    def after_landing(self, flight):
        pass


class LowThenCritical(LowBattery):
    """The battery gets worse on the way home."""

    name = "battery_critical"
    title = "Low battery, then almost empty on the way home"
    problem = watch.EMPTY_BATTERY
    expected_modes = ["RTL", "LAND"]

    def cause(self, test):
        super().cause(test)
        _wait(lambda: test.watcher.mode == "RTL", 60, None, "the flight home")
        start = _distance_home(test.watcher)
        _wait(lambda: _distance_home(test.watcher) < start - 3, 60, None, "the way home")
        self.make_critical(test)

    def make_critical(self, test):
        say = "TEST: battery drained to the critical limit"
        print(f"\n>>> {say}.\n", flush=True)
        test.watcher.log.event(say)
        test.control.almost_reach(test.watcher.settings.critical_percent)


class CriticalAndLostLink(LowThenCritical):
    """Two problems at once. Landing is safer than flying home."""

    name = "battery_and_link"
    title = "Battery almost empty and lost link at the same time"
    problem = f"{watch.EMPTY_BATTERY} + {watch.LOST_LINK}"
    expected_modes = ["LAND"]
    announcement = "TEST: link cut and battery drained to the critical limit"

    def cause(self, test):
        LostLink.cause(self, test)
        test.control.almost_reach(test.watcher.settings.critical_percent)

    def after_landing(self, flight):
        LostLink.after_landing(self, flight)


class GpsLost(LostLink):
    """No GPS at all during the search."""

    name = "gps_lost"
    title = "GPS lost during the search"
    moment = "the middle of line 1"
    problem = "GPS lost"
    expected_modes = ["LAND"]
    announcement = "TEST: GPS switched off"
    needs_control = True
    wind_m_s = 3
    speedup = 3

    def __init__(self):
        self.started_at = None  # number of the first position after the failure

    def is_time(self, watcher):
        return watcher.point == 1 and _distance_home(watcher) > 8

    def cause(self, test):
        self.started_at = len(test.watcher.log.path)
        self.break_it(test)

    def break_it(self, test):
        test.control.set_gps(False)

    def after_landing(self, flight):
        pass


class GpsJumped(GpsLost):
    """GPS works, but suddenly says that the drone is somewhere else."""

    name = "gps_jumped"
    title = f"GPS position jumps {GPS_JUMP_M} m"
    problem = "GPS position jumped"
    announcement = f"TEST: GPS position moved {GPS_JUMP_M} m to the north"

    def break_it(self, test):
        test.control.move_gps(GPS_JUMP_M)


class GpsLostOnWayHome(GpsLost):
    name = "gps_lost_home"
    title = "GPS lost while flying home"
    moment = "the end of line 1"

    def is_time(self, watcher):
        return watcher.point == 1 and _distance_home(watcher) > 15

    def cause(self, test):
        test.flight.terminate()  # the polite way: the program flies the drone home
        _wait(lambda: test.watcher.mode == "RTL", 60, None, "the flight home")
        start = _distance_home(test.watcher)
        _wait(lambda: _distance_home(test.watcher) < start - 3, 60, None, "the way home")
        super().cause(test)
        test.watcher.log.event("TEST: GPS switched off now")

    announcement = "TEST: search stopped, GPS will go off on the way home"


class GpsComesBack(GpsLost):
    name = "gps_back"
    title = "GPS lost, then back during the landing"

    def break_it(self, test):
        super().break_it(test)
        _wait(lambda: test.watcher.mode == "LAND", 60, None, "the landing")
        height = test.watcher.log.path[-1].height_m
        _wait(lambda: test.watcher.log.path[-1].height_m < height - 2, 60, None, "half way down")
        test.control.set_gps(True)


class GpsAndLinkLost(GpsLost):
    """Nobody can tell the drone to land, so it has to find out by itself.

    ArduCopter notices the lost link after 5 seconds and the lost position
    after 8, so it turns towards home for about 3 seconds before it lands.
    """

    name = "gps_and_link"
    title = "GPS and link lost at the same time"
    problem = "GPS lost + Lost link"
    expected_modes = ["RTL", "LAND"]
    announcement = "TEST: GPS switched off and link cut"

    def break_it(self, test):
        LostLink.cause(self, test)
        super().break_it(test)

    def after_landing(self, flight):
        LostLink.after_landing(self, flight)


# One command can fly more than once.
FAILURES = {
    "link": [LostLink],
    "kill": [KilledInSearch, KilledInTakeoff],
    "battery": [LowBattery, LowThenCritical, CriticalAndLostLink],
    "gps": [GpsLost, GpsJumped, GpsLostOnWayHome, GpsComesBack, GpsAndLinkLost],
}


def run(failure, watcher, flight_options, folder, instance=INSTANCE, speedup=1):
    """Fly, cause the failure, and wait until the drone has landed.

    Returns the exit code of the flight program.
    """
    folder = Path(folder).resolve()
    port = 5760 + 10 * instance
    simulator = flight = listener = control = None
    try:
        simulator = _start_simulator(folder, instance, speedup)
        flight = subprocess.Popen([
            sys.executable, "-c",
            "from skysearch.cli import main; raise SystemExit(main())",
            "fly", "--address", f"tcp:127.0.0.1:{port}", "--no-browser",
            "--allow-failures", *flight_options,
        ])
        listener = watch.connect(
            f"tcp:127.0.0.1:{port + 2}", watcher.log, watcher, timeout_s=60
        )
        if failure.needs_control:
            control = SimulatorControl(f"tcp:127.0.0.1:{port + 3}")
            if failure.wind_m_s:
                control.set_wind(failure.wind_m_s)
        _wait(lambda: failure.is_time(watcher), 300, flight, failure.moment)
        print(f"\n>>> {failure.announcement}.\n", flush=True)
        watcher.log.event(failure.announcement)
        failure.cause(SimpleNamespace(flight=flight, watcher=watcher, control=control))
        _wait(lambda: watcher.landed, 300, None, "the landing")
        failure.after_landing(flight)
        try:
            return flight.wait(timeout=30)
        except subprocess.TimeoutExpired:
            print("The flight program did not end by itself.")
            return None
    finally:
        for connection in (listener, control):
            if connection:
                connection.close()
        for process in (flight, simulator):
            if process and process.poll() is None:
                process.kill()
                process.wait()


def check(failure, watcher, flight_exit_code=None):
    """What did the drone really do? Returns a list of (question, yes or no)."""
    home = _distance_home(watcher)
    results = failure.extra_checks(flight_exit_code) + [
        ("The drone noticed the problem", watcher.problem == failure.problem),
    ]
    right_modes = watcher.modes_after_problem == failure.expected_modes
    if isinstance(failure, GpsLost):
        results += _check_gps(failure, watcher, right_modes)
    elif failure.expected_modes[-1] == "RTL":
        results += [
            ("It flew home", right_modes),
            (f"It landed near the start ({home:.2f} m away)", home < LANDED_WITHIN_M),
        ]
    else:
        stopped = "It stopped flying home and landed" if "RTL" in failure.expected_modes \
            else "It landed and did not try to fly home"
        moved = math.inf
        if watcher.landing_from:
            moved = math.dist(watcher.landing_from, _position(watcher))
        results += [
            (stopped, right_modes),
            (f"It landed where it was ({moved:.1f} m from there, {home:.0f} m from the start)",
             moved < LANDED_HERE_WITHIN_M and home > FAR_FROM_HOME_M),
        ]
    return results + [
        ("It never went back to the search",
         not watcher.searched_after_problem and "GUIDED" not in watcher.modes_after_problem),
    ]


def _check_gps(failure, watcher, right_modes):
    """Uses the true position, because the drone's own one is wrong now."""
    if failure.expected_modes == ["LAND"]:
        results = [("It landed and did not fly home", right_modes)]
    else:
        results = [("It landed by itself, without our program", right_modes)]
    if isinstance(failure, GpsJumped):
        moved = drift(failure, watcher)
        results.append((
            f"It did not chase the wrong position (moved {moved:.0f} m, "
            f"the jump was {GPS_JUMP_M} m)", moved < JUMP_CHASE_M,
        ))
    if isinstance(failure, GpsComesBack):
        results.append(("GPS came back and it kept landing", watcher.gps_came_back))
    return results


def drift(failure, watcher):
    """True distance in metres from where GPS failed to where the drone landed."""
    path = watcher.log.path
    start, end = path[failure.started_at - 1], path[-1]
    takeoff = watcher.settings.takeoff
    return math.dist(
        to_metres(start.true_position, takeoff), to_metres(end.true_position, takeoff)
    )


def _position(watcher):
    last = watcher.log.path[-1]
    return to_metres((last.latitude, last.longitude), watcher.settings.takeoff)


def _distance_home(watcher):
    return math.hypot(*_position(watcher))


def _start_simulator(folder, instance, speedup):
    if not START_SIMULATOR.exists():
        raise DroneError("Run this command inside the project folder")
    folder.mkdir(parents=True, exist_ok=True)
    output = folder / "simulator.txt"
    with open(output, "w") as file:
        process = subprocess.Popen(
            [START_SIMULATOR, "--instance", str(instance), "--speedup", str(speedup)],
            env={**os.environ, "RUN_DIR": str(folder)}, stdout=file, stderr=file,
        )
    deadline = time.monotonic() + 15
    while "Waiting for connection" not in output.read_text(errors="replace"):
        if process.poll() is not None or time.monotonic() > deadline:
            process.kill()
            process.wait()
            raise DroneError(f"The simulator did not start, see {output}")
        time.sleep(0.1)
    return process


def _wait(condition, timeout_s, flight, description):
    deadline = time.monotonic() + timeout_s
    while not condition():
        if flight and flight.poll() is not None:
            raise DroneError(f"The flight program ended before {description}")
        if time.monotonic() > deadline:
            raise DroneError(f"Timed out waiting for {description}")
        time.sleep(0.05)
