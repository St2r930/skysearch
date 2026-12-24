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
from skysearch.planner import gap_to_edge, to_metres, to_position

START_SIMULATOR = Path("scripts/start_sim.sh")
INSTANCE = 20  # its own ports, away from a simulator that you started
LANDED_WITHIN_M = 1.0
TAKEOFF_KILL_M = 1.0  # already in the air, but far from the full height
LANDED_HERE_WITHIN_M = 4.0  # it needs a moment to stop before it goes down
FAR_FROM_HOME_M = 4.0
METRES_PER_DEGREE = 111_319  # of latitude
GPS_JUMP_M = 30
JUMP_CHASE_M = 10  # stopping takes about 6 m; more would mean chasing the jump
OUTSIDE_START_M = 10  # from the fence
KILL_BEFORE_FENCE_M = 4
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

    def push(self, east, north, up):
        """Fly with this speed (m/s). Must be repeated, or the drone stops."""
        only_speed = (
            mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        self._send(
            self._link.mav.set_position_target_local_ned_send,
            0, *self._target, mavlink.MAV_FRAME_LOCAL_NED, only_speed,
            0, 0, 0, north, east, -up, 0, 0, 0, 0, 0,
        )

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
    never_flies = False
    start = None  # where the drone stands, in metres; None: the takeoff point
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


class FencePushed(LostLink):
    """Something sends the drone out of the field.

    The drone has two more protections before the fence: it refuses a target
    outside, and it brakes before the fence. The test first checks the refusal
    and then switches the braking off, or the drone would never cross.
    """

    name = "fence_side"
    title = "Sent out past the side of the fence"
    moment = "the end of line 1"
    problem = watch.CROSSED
    announcement = "TEST: something sends the drone out of the field"
    needs_control = True
    speedup = 3
    refused = None  # did the drone refuse a target outside?

    def is_time(self, watcher):
        return watcher.point == 1 and _distance_home(watcher) > 10

    def cause(self, test):
        self.refused = self._try_target_outside(test)
        test.control.set_parameter("AVOID_ENABLE", 0)
        self.push_out(test)

    def _try_target_outside(self, test):
        settings = test.watcher.settings
        before = test.control.telemetry
        _, y = _position(test.watcher)
        outside = (max(x for x, _ in test.watcher.plan.fence) + 20, y)
        test.control.go_to(*to_position(outside, settings.takeoff), settings.height_m)
        _wait(lambda: test.control.telemetry.clock_s > before.clock_s + 1, 30, None,
              "an answer")
        after = test.control.telemetry
        return before.target is not None and after.target == before.target

    def push_out(self, test):
        speed = test.watcher.settings.speed_m_s
        self.push(test, (speed, 0, 0), lambda: test.watcher.mode != "GUIDED")

    def push(self, test, speeds, until):
        def pushed():
            test.control.push(*speeds)
            return until()
        _wait(pushed, 60, None, "the fence")

    def after_landing(self, flight):
        pass


class FenceTooHigh(FencePushed):
    name = "fence_top"
    title = "Sent too high"
    problem = watch.TOO_HIGH
    announcement = "TEST: something sends the drone up"

    def _try_target_outside(self, test):
        settings = test.watcher.settings
        before = test.control.telemetry
        test.control.go_to(before.latitude, before.longitude, settings.height_m + 50)
        _wait(lambda: test.control.telemetry.clock_s > before.clock_s + 1, 30, None,
              "an answer")
        return test.control.telemetry.target == before.target

    def push_out(self, test):
        self.push(test, (0, 0, 2.5), lambda: test.watcher.mode != "GUIDED")


class FenceAfterKill(FencePushed):
    """The drone crosses the fence before it notices the lost link, so only
    the fence can turn it back."""

    name = "fence_kill"
    title = "Crossing the fence after the flight program was killed"
    problem = f"{watch.CROSSED} + {watch.LOST_LINK}"
    announcement = "TEST: something sends the drone out, then our program is killed"

    def push_out(self, test):
        watcher = test.watcher
        speed = (watcher.settings.speed_m_s, 0, 0)
        self.push(test, speed, lambda: gap_to_edge(
            _position(watcher), watcher.plan.fence) < KILL_BEFORE_FENCE_M)
        test.flight.kill()
        watcher.log.event("TEST: flight program killed now")
        super().push_out(test)

    def extra_checks(self, flight_exit_code):
        return KilledInSearch.extra_checks(self, flight_exit_code)


class NormalInWind(LostLink):
    name = "fence_normal"
    title = "A normal flight in wind"
    moment = "line 1"
    problem = None
    expected_modes = ()
    announcement = "TEST: nothing is broken, the fence must stay quiet"
    needs_control = True
    wind_m_s = 5
    speedup = 3

    def is_time(self, watcher):
        return watcher.point == 1

    def cause(self, test):
        pass

    def after_landing(self, flight):
        pass


class StartOutside(NormalInWind):
    """The program refuses. Then the test asks the drone itself to start."""

    name = "fence_outside"
    title = "Takeoff from outside the fence"
    announcement = "TEST: the drone stands outside the fence"
    wind_m_s = 0
    never_flies = True
    refusal = None  # what the drone answered

    def place(self, plan):
        x, y = min(plan.fence)
        self.start = (x - OUTSIDE_START_M, y)

    def cause(self, test):
        test.control.set_mode("GUIDED")
        try:
            test.control.arm()
        except DroneError as error:
            self.refusal = str(error)


# One command can fly more than once.
FAILURES = {
    "link": [LostLink],
    "kill": [KilledInSearch, KilledInTakeoff],
    "battery": [LowBattery, LowThenCritical, CriticalAndLostLink],
    "gps": [GpsLost, GpsJumped, GpsLostOnWayHome, GpsComesBack, GpsAndLinkLost],
    "fence": [FencePushed, FenceTooHigh, FenceAfterKill, NormalInWind, StartOutside],
}


def run(failure, watcher, flight_options, folder, instance=INSTANCE, speedup=1):
    """Fly, cause the failure, and wait until the drone has landed.

    Returns the exit code of the flight program.
    """
    folder = Path(folder).resolve()
    port = 5760 + 10 * instance
    simulator = flight = listener = control = None
    try:
        if failure.never_flies:
            failure.place(watcher.plan)
        start = failure.start and to_position(failure.start, watcher.settings.takeoff)
        simulator = _start_simulator(folder, instance, speedup, start)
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
        if failure.never_flies:
            watcher.log.event(failure.announcement)
            code = flight.wait(timeout=120)
            failure.cause(SimpleNamespace(watcher=watcher, control=control))
            if not watcher.flying:
                watcher.log.event("The drone refused to start")
                watcher.log.finish()
            return code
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
    if failure.never_flies:
        return [
            ("Our program refused to start", flight_exit_code == 1),
            (f"The drone itself refused: {failure.refusal}",
             "fence" in (failure.refusal or "").lower()),
            ("The motors never started", not watcher.flying),
        ]
    home = _distance_home(watcher)
    if isinstance(failure, NormalInWind):
        closest = -past_fence(watcher)[0]
        return [
            (f"The fence stayed quiet (never closer than {closest:.1f} m)",
             watcher.problem is None),
            ("The whole search was flown", flight_exit_code == 0),
            (f"It landed near the start ({home:.2f} m away)", home < LANDED_WITHIN_M),
        ]
    results = failure.extra_checks(flight_exit_code) + [
        ("The drone noticed the problem", watcher.problem == failure.problem),
    ]
    if isinstance(failure, FencePushed):
        side, top = past_fence(watcher)
        past = top if isinstance(failure, FenceTooHigh) else side
        room = (watcher.settings.above_m if isinstance(failure, FenceTooHigh)
                else watcher.settings.distance_m)
        results += [
            ("It refused a target outside the fence", failure.refused is True),
            (f"It turned back {past:.1f} m past the fence", 0 < past < room),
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


def past_fence(watcher):
    """The furthest it got past the wall (true position) and the ceiling.

    In metres. Negative: it stayed that far inside.
    """
    plan, takeoff = watcher.plan, watcher.settings.takeoff
    path = [t for t in watcher.log.path if t.true_position]
    side = max(-gap_to_edge(to_metres(t.true_position, takeoff), plan.fence) for t in path)
    return side, max(t.height_m for t in path) - plan.ceiling_m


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


def _start_simulator(folder, instance, speedup, start=None):
    if not START_SIMULATOR.exists():
        raise DroneError("Run this command inside the project folder")
    folder.mkdir(parents=True, exist_ok=True)
    output = folder / "simulator.txt"
    environment = {**os.environ, "RUN_DIR": str(folder)}
    if start:
        environment["HOME_POSITION"] = f"{start[0]:.7f},{start[1]:.7f},584,353"
    with open(output, "w") as file:
        process = subprocess.Popen(
            [START_SIMULATOR, "--instance", str(instance), "--speedup", str(speedup)],
            env=environment, stdout=file, stderr=file,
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
