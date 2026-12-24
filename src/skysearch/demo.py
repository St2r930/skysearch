"""Cause a failure on purpose in a simulator of our own, and check the result.

This program is the viewer. It starts a simulator and a flight program as
separate programs, breaks something in the middle of the flight, and watches
what the drone does.
"""

import math
import os
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

from skysearch import watch
from skysearch.drone import DRONE_NOTICES_AFTER_S, OWN_CHOICES, Drone, DroneError, mavlink
from skysearch.planner import gap_to_edge, to_metres, to_position
from skysearch.progress import STUCK_AFTER_S

START_SIMULATOR = Path("scripts/start_sim.sh")
RADIO_PORT = 5501  # where the simulator listens for a pilot's radio
INSTANCE = 20  # its own ports, away from a simulator that you started
LANDED_WITHIN_M = 1.0
TAKEOFF_KILL_M = 1.0  # already in the air, but far from the full height
LANDED_HERE_WITHIN_M = 4.0  # it needs a moment to stop before it goes down
FAR_FROM_HOME_M = 4.0
ON_GROUND_M = 0.3
TAKEN = "RTL or LAND"  # the fence took the drone from the pilot
STOPPED = 130  # exit code after Ctrl+C
METRES_PER_DEGREE = 111_319  # of latitude
GPS_JUMP_M = 30
JUMP_CHASE_M = 10  # stopping takes about 6 m; more would mean chasing the jump
OUTSIDE_START_M = 10  # from the fence
KILL_BEFORE_FENCE_M = 4
BLOWN_AT_MOST_M = 100  # in 12 m/s wind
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

    def set_wind(self, speed_m_s, at_height_m=None):
        """From south to north. The same at every height, or, with `at_height_m`,
        this speed there and weaker below."""
        self.set_parameter("SIM_WIND_T", 1 if at_height_m is None else 0)
        if at_height_m is not None:
            self.set_parameter("SIM_WIND_T_ALT", at_height_m)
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


class Radio:
    """The pilot's radio, simulated: four sticks, a mode switch and a fence switch."""

    # Our own order on the switch: ArduCopter's mode number, pulse length.
    MODES = {"GUIDED": (4, 1165), "LAND": (9, 1295), "RTL": (6, 1425),
             "LOITER": (5, 1555), "ALT_HOLD": (2, 1685)}
    LOW, MIDDLE, HIGH = 1000, 1500, 1900
    FENCE_OPTION = 11  # ArduPilot's own number for "fence on or off"

    def __init__(self, port, control):
        for number, (mode, _) in enumerate(self.MODES.values(), 1):
            control.set_parameter(f"FLTMODE{number}", mode)
        control.set_parameter("RC8_OPTION", self.FENCE_OPTION)
        self._address = ("127.0.0.1", port)
        # Throttle down, or the drone refuses to start its motors.
        self._sticks = [self.MIDDLE, self.MIDDLE, self.LOW, self.MIDDLE]
        self._switch = self.MODES["GUIDED"][1]
        self._fence = self.HIGH
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def switch(self, mode):
        self._switch = self.MODES[mode][1]

    def fence(self, on):
        self._fence = self.HIGH if on else self.LOW

    def go_down(self):
        self._sticks[2] = 1300

    def throttle_down(self):
        self._sticks[2] = self.LOW

    def throttle_to_middle(self):
        """Middle: keep the height. Down would mean: go down."""
        self._sticks[2] = self.MIDDLE

    def lean(self, forward):
        """Push the stick: 0 is the middle, 1 is all the way forward."""
        self._sticks[1] = round(self.MIDDLE - 500 * forward)

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)
        self._socket.close()

    def _run(self):
        while not self._stop.wait(0.02):
            pulses = [*self._sticks, self._switch, self.LOW, self.LOW, self._fence]
            try:
                self._socket.sendto(struct.pack("<8H", *pulses), self._address)
            except OSError:
                pass  # the simulator is not ready yet, or gone


class LostLink:
    """The flight program keeps running, but its radio link is dead."""

    name = "link"
    title = "Lost link"
    moment = "line 2"
    problem = watch.LOST_LINK
    expected_modes = ["RTL"]  # what the drone does after the problem, in order
    needs_control = False  # of the simulated battery, GPS or wind
    wind_m_s = 0
    weaker_near_ground = False
    speedup = 1
    never_flies = False
    has_radio = False  # a simulated pilot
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


class PointNotReached(LostLink):
    """The drone hangs in the air and does not come closer to its next point."""

    name = "stuck_point"
    title = "Stuck on the way to a point"
    moment = "the middle of line 2"
    problem = watch.POINT_NOT_REACHED
    announcement = "TEST: something holds the drone in place"
    needs_control = True
    speedup = 3
    held_at = noticed_after_s = None

    def is_time(self, watcher):
        return watcher.point == 3 and _position(watcher)[0] < 15

    def cause(self, test):
        path = test.watcher.log.path
        started = path[-1].clock_s

        def held():
            test.control.push(0, 0, 0)
            return test.watcher.mode != "GUIDED"

        _wait(held, 60, None, "the flight home")
        self.noticed_after_s = test.watcher.log.path[-1].clock_s - started

    def after_landing(self, flight):
        pass

    def extra_checks(self, flight_exit_code):
        return [(
            f"It stopped waiting after {self.noticed_after_s:.0f} seconds",
            STUCK_AFTER_S - 1 < self.noticed_after_s < STUCK_AFTER_S + 5,
        )]


class TakeoffNotReached(PointNotReached):
    name = "stuck_takeoff"
    title = "Stuck during takeoff"
    moment = "the takeoff"
    problem = watch.HEIGHT_NOT_REACHED

    def is_time(self, watcher):
        return watcher.flying and watcher.log.path[-1].height_m > 1.5  # it still rises


class NoWayHome(LostLink):
    """The wind is stronger than the drone. It is blown over the fence, tries to
    fly home, and only gets further away."""

    name = "land_wind"
    title = "Wind too strong to fly home"
    moment = "the takeoff"
    problem = watch.NO_WAY_HOME
    needs_control = True
    has_radio = True
    wind_m_s = 12
    speedup = 3
    announcement = "TEST: the wind is too strong for this drone"

    def is_time(self, watcher):
        return watcher.flying

    def cause(self, test):
        _wait(lambda: test.watcher.mode == "LAND", 120, None, "the landing")
        self.wait_for_the_ground(test)

    def wait_for_the_ground(self, test):
        watcher = test.watcher
        _wait(lambda: watcher.landed or watcher.motors_warning, 120, None, "the ground")
        if watcher.landed:
            return
        # It leans against the wind and thinks that it still flies. ALT_HOLD
        # does not hold a place, so there it does not lean. Nothing is forced.
        _drone_seconds(test, 8)  # time to see the warning on the page
        watcher.log.event("TEST: the pilot switches to ALT_HOLD, throttle down")
        test.radio.throttle_down()
        test.radio.switch("ALT_HOLD")

    def after_landing(self, flight):
        pass


class StuckOnWayHome(PointNotReached):
    """First it is stuck in the search, and then it can't move home either.

    The simulator can't hold a drone, so its speed for flying home is 1 cm/s.
    """

    name = "land_stuck"
    title = "Stuck, and it can't move home either"
    problem = f"{watch.POINT_NOT_REACHED} + {watch.NO_WAY_HOME}"
    expected_modes = ["RTL", "LAND"]

    def cause(self, test):
        test.control.set_parameter("RTL_SPEED_MS", 0.01)
        super().cause(test)


class SlowWayHome(LostLink):
    """Strong wind against it, but it still gets closer. It must fly home."""

    name = "land_slow"
    title = "Slow flight home against the wind"
    moment = "line 3"
    problem = None
    needs_control = True
    speedup = 3
    wind_on_way_home_m_s = 10
    seconds = metres = None  # for the way home

    @property
    def announcement(self):
        return (f"TEST: search stopped, and now {self.wind_on_way_home_m_s:g} m/s "
                "wind against the drone")

    def is_time(self, watcher):
        return watcher.point == 5 and _position(watcher)[0] > 15

    def cause(self, test):
        test.control.set_wind(self.wind_on_way_home_m_s, test.watcher.settings.height_m)
        test.flight.terminate()  # the polite way: the program flies the drone home
        _wait(lambda: test.watcher.mode == "RTL", 60, None, "the flight home")
        started = test.watcher.log.path[-1].clock_s
        self.metres = _distance_home(test.watcher)
        _wait(lambda: test.watcher.mode == "LAND" or _distance_home(test.watcher) < 3,
              200, None, "the way home")
        self.seconds = test.watcher.log.path[-1].clock_s - started

    def after_landing(self, flight):
        pass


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


class NormalInStrongWind(NormalInWind):
    """10 m/s at the flying height, weaker near the ground, as in nature."""

    name = "stuck_normal"
    title = "A normal flight in strong wind"
    announcement = "TEST: nothing is broken, the drone must not count as stuck"
    wind_m_s = 10
    weaker_near_ground = True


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


class PilotInSearch(LostLink):
    """The pilot flips the mode switch, flies a little and brings it home."""

    name = "pilot_search"
    title = "The pilot takes over during the search"
    problem = None
    expected_modes = ("LOITER", "RTL")  # since the takeover
    announcement = "TEST: the pilot takes over"
    needs_control = True
    has_radio = True
    speedup = 3

    def cause(self, test):
        self.take_over(test)
        test.radio.lean(0.2)
        _drone_seconds(test, 3)
        test.radio.lean(0)
        # Longer than the lost link protection needs, to see that it stays quiet.
        _drone_seconds(test, DRONE_NOTICES_AFTER_S + 5)
        self.finish(test, "RTL")

    def take_over(self, test):
        test.radio.throttle_to_middle()
        _drone_seconds(test, 0.5)
        test.radio.switch("LOITER")
        _wait(lambda: test.watcher.pilot, 30, None, "the takeover")

    def finish(self, test, mode):
        test.watcher.log.event(f"TEST: the pilot switches to {mode}")
        test.radio.switch(mode)

    def after_landing(self, flight):
        pass


class PilotInTakeoff(PilotInSearch):
    name = "pilot_takeoff"
    title = "The pilot takes over during takeoff"
    moment = "the takeoff"
    expected_modes = ("LOITER", "LAND")

    def is_time(self, watcher):
        return watcher.flying and watcher.log.path[-1].height_m > 3

    def cause(self, test):
        self.take_over(test)
        _drone_seconds(test, DRONE_NOTICES_AFTER_S + 5)
        self.finish(test, "LAND")


class PilotOnWayHome(PilotInTakeoff):
    name = "pilot_home"
    title = "The pilot takes over while the drone flies home"
    moment = "the end of line 1"
    announcement = "TEST: search stopped, the pilot will take over on the way home"

    def is_time(self, watcher):
        return watcher.point == 1 and _distance_home(watcher) > 15

    def cause(self, test):
        test.flight.terminate()  # the polite way: the program flies the drone home
        _wait(lambda: test.watcher.mode == "RTL", 60, None, "the flight home")
        start = _distance_home(test.watcher)
        _wait(lambda: _distance_home(test.watcher) < start - 3, 60, None, "the way home")
        super().cause(test)


class PilotSwitchesBack(PilotInSearch):
    name = "pilot_back"
    title = "The pilot switches back to the program's mode"
    expected_modes = ("LOITER", "GUIDED", "LAND")
    moved = math.inf  # metres, while waiting in the program's mode

    def cause(self, test):
        watcher = test.watcher
        self.take_over(test)
        _drone_seconds(test, 5)
        self.finish(test, "GUIDED")
        _wait(lambda: watcher.mode == "GUIDED", 30, None, "the program's mode")
        _drone_seconds(test, 2)
        start = _position(watcher)
        _drone_seconds(test, 10)
        self.moved = math.dist(start, _position(watcher))
        self.finish(test, "LAND")


class PilotThenLowBattery(PilotInSearch):
    """The autopilot takes the drone from the pilot. Our program does nothing."""

    name = "pilot_battery"
    title = "The pilot has control, then the battery gets low"
    problem = watch.LOW_BATTERY

    def cause(self, test):
        self.take_over(test)
        _drone_seconds(test, 5)
        self.break_it(test)

    def break_it(self, test):
        test.watcher.log.event("TEST: battery drained to the low limit")
        test.control.almost_reach(test.watcher.settings.low_percent)


class PilotThenGpsLost(PilotThenLowBattery):
    name = "pilot_gps"
    title = "The pilot has control, then GPS is lost"
    problem = "GPS lost"
    expected_modes = ("LOITER", "LAND")

    def break_it(self, test):
        test.watcher.log.event("TEST: GPS switched off")
        test.control.set_gps(False)


class PilotGpsJumps(PilotInSearch):
    """The pilot follows the warning: ALT_HOLD, and the fence off."""

    name = "pilot_jump"
    title = "GPS jumps, the pilot uses ALT_HOLD and turns the fence off"
    problem = "GPS position jumped"
    expected_modes = ("LOITER", "ALT_HOLD")
    wind_m_s = 0

    def cause(self, test):
        self.take_over(test)
        _drone_seconds(test, 3)
        self.jump(test)
        _drone_seconds(test, 3)  # the pilot reads the warning
        self.follow_the_rule(test)
        self.land_by_hand(test)

    def jump(self, test):
        test.watcher.log.event(f"TEST: GPS position moved {GPS_JUMP_M} m to the north")
        test.control.move_gps(GPS_JUMP_M)
        _wait(lambda: test.watcher.pilot_warning, 30, None, "the warning")

    def follow_the_rule(self, test):
        test.watcher.log.event("TEST: the pilot switches to ALT_HOLD, fence off")
        test.radio.fence(on=False)
        test.radio.switch("ALT_HOLD")

    def land_by_hand(self, test):
        # Much longer than the 10 seconds until the drone believes the jump.
        _drone_seconds(test, 25)
        test.watcher.log.event("TEST: the pilot lands by hand")
        path = test.watcher.log
        test.radio.go_down()
        _wait(lambda: path.path[-1].height_m < ON_GROUND_M, 60, None, "the ground")
        _drone_seconds(test, 2)
        test.radio.throttle_down()  # after a while the drone stops its motors

    def wait_until_taken(self, test, jumped_at):
        """The fence takes the drone: it flies to a wrong home or it lands."""
        _wait(lambda: test.watcher.mode in OWN_CHOICES, 60, None, "the fence")
        self.taken_after_s = test.watcher.log.path[-1].clock_s - jumped_at
        _drone_seconds(test, 3)


class PilotKeepsTheFence(PilotGpsJumps):
    """Only half of the rule. The fence takes the drone, the pilot wins it back."""

    name = "pilot_jump_fence"
    title = "GPS jumps, the pilot uses ALT_HOLD but forgets the fence"
    problem = "GPS position jumped + Fence crossed"
    expected_modes = ("LOITER", "ALT_HOLD", TAKEN, "ALT_HOLD")
    taken_after_s = None  # from the jump until the fence took the drone

    def cause(self, test):
        self.take_over(test)
        _drone_seconds(test, 3)
        jumped_at = test.watcher.log.path[-1].clock_s
        self.jump(test)
        _drone_seconds(test, 3)
        test.watcher.log.event("TEST: the pilot switches to ALT_HOLD, fence still on")
        test.radio.switch("ALT_HOLD")
        self.wait_until_taken(test, jumped_at)
        test.radio.switch("LOITER")  # the switch must move to count again
        _drone_seconds(test, 1)
        self.follow_the_rule(test)
        self.land_by_hand(test)


class PilotIsLate(PilotKeepsTheFence):
    """The pilot does nothing until the fence has taken the drone."""

    name = "pilot_jump_late"
    title = "GPS jumps, the pilot follows the rule too late"
    expected_modes = ("LOITER", TAKEN, "ALT_HOLD")

    def cause(self, test):
        self.take_over(test)
        _drone_seconds(test, 3)
        jumped_at = test.watcher.log.path[-1].clock_s
        self.jump(test)
        self.wait_until_taken(test, jumped_at)
        self.follow_the_rule(test)
        self.land_by_hand(test)


class PilotNoWayHome(PilotInSearch):
    """The pilot flies home, but the wind is too strong. The pilot decides."""

    name = "land_pilot"
    title = "The pilot has control in wind that is too strong"
    expected_modes = ("LOITER", "RTL", "LAND", "ALT_HOLD")
    announcement = "TEST: the wind gets too strong, and the pilot takes over"
    strong_wind_m_s = 11  # just too strong
    moment = "line 1"
    waited_s = 25  # our program alone would order a landing after 20, or 10 m
    got_closer_m = None  # in the last 20 seconds of the wait

    def is_time(self, watcher):
        return watcher.point == 1 and _position(watcher)[0] > 10

    def cause(self, test):
        test.control.set_wind(self.strong_wind_m_s)
        self.take_over(test)
        # With the fence on, crossing it would turn the landing into a flight home.
        test.watcher.log.event("TEST: the pilot turns the fence off")
        test.radio.fence(on=False)
        self.finish(test, "RTL")
        _wait(lambda: test.watcher.mode == "RTL", 30, None, "the flight home")
        _drone_seconds(test, self.waited_s - 20)
        before = _distance_home(test.watcher)
        _drone_seconds(test, 20)
        self.got_closer_m = before - _distance_home(test.watcher)
        self.finish(test, "LAND")
        NoWayHome.wait_for_the_ground(self, test)


class LowBatteryNoPilot(LowBattery):
    """The drone changes the mode itself. Nobody touches the radio."""

    name = "pilot_nobody"
    title = "Low battery, and the pilot does nothing"
    has_radio = True
    speedup = 3

    def extra_checks(self, flight_exit_code):
        return []


def _drone_seconds(test, seconds):
    """Wait on the drone's own clock."""
    path = test.watcher.log.path
    end = path[-1].clock_s + seconds
    _wait(lambda: test.watcher.log.path[-1].clock_s >= end, 60, None, "the drone's clock")


# One command can fly more than once.
FAILURES = {
    "link": [LostLink],
    "kill": [KilledInSearch, KilledInTakeoff],
    "battery": [LowBattery, LowThenCritical, CriticalAndLostLink],
    "gps": [GpsLost, GpsJumped, GpsLostOnWayHome, GpsComesBack, GpsAndLinkLost],
    "fence": [FencePushed, FenceTooHigh, FenceAfterKill, NormalInWind, StartOutside],
    "pilot": [PilotInSearch, PilotInTakeoff, PilotOnWayHome, PilotThenLowBattery,
              PilotThenGpsLost, PilotSwitchesBack, LowBatteryNoPilot],
    "stuck": [PointNotReached, TakeoffNotReached, NormalInStrongWind],
    "land": [NoWayHome, StuckOnWayHome, SlowWayHome, PilotNoWayHome],
    "pilot-gps": [PilotGpsJumps, PilotKeepsTheFence, PilotIsLate],
}


def run(failure, watcher, flight_options, folder, instance=INSTANCE, speedup=1,
        flight_port=None):
    """Fly, cause the failure, and wait until the drone has landed.

    Returns the exit code of the flight program. flight_port: another way for
    it to reach the drone, for tests.
    """
    folder = Path(folder).resolve()
    port = 5760 + 10 * instance
    simulator = flight = listener = control = radio = None
    try:
        if failure.never_flies:
            failure.place(watcher.plan)
        start = failure.start and to_position(failure.start, watcher.settings.takeoff)
        simulator = _start_simulator(folder, instance, speedup, start)
        flight = subprocess.Popen([
            sys.executable, "-c",
            "from skysearch.cli import main; raise SystemExit(main())",
            "fly", "--address", f"tcp:127.0.0.1:{flight_port or port}", "--no-browser",
            "--allow-failures", *flight_options,
        ])
        listener = watch.connect(
            f"tcp:127.0.0.1:{port + 2}", watcher.log, watcher, timeout_s=60
        )
        if failure.needs_control:
            control = SimulatorControl(f"tcp:127.0.0.1:{port + 3}")
            if failure.wind_m_s:
                height = watcher.settings.height_m if failure.weaker_near_ground else None
                control.set_wind(failure.wind_m_s, height)
        if failure.has_radio:
            radio = Radio(RADIO_PORT + 10 * instance, control)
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
        failure.cause(SimpleNamespace(
            flight=flight, watcher=watcher, control=control, radio=radio
        ))
        _wait(lambda: watcher.landed, 300, None, "the landing")
        failure.after_landing(flight)
        try:
            return flight.wait(timeout=30)
        except subprocess.TimeoutExpired:
            print("The flight program did not end by itself.")
            return None
    finally:
        for connection in (listener, radio, control):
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
    if isinstance(failure, PilotInSearch):
        return _check_pilot(failure, watcher, flight_exit_code)
    if isinstance(failure, NoWayHome):
        away = math.dist((0, 0), to_metres(
            watcher.log.path[-1].true_position, watcher.settings.takeoff
        ))
        return [
            ("It noticed that flying home did not work",
             watch.NO_WAY_HOME in (watcher.problem or "")),
            (f"It landed {away:.0f} m from the start (before this protection: more than "
             "600 m)", away < BLOWN_AT_MOST_M),
            ("The page warned that the motors were still running",
             watcher.motors_warning is not None),
            ("The pilot stopped them with ALT_HOLD and throttle down",
             watcher.modes_after_pilot == ["ALT_HOLD"]),
            ("It never went back to the search", not watcher.searched_after_problem),
        ]
    if isinstance(failure, SlowWayHome):
        return [
            ("It did not land by mistake", watch.NO_WAY_HOME not in (watcher.problem or "")),
            (f"It needed {failure.seconds:.0f} seconds for {failure.metres:.0f} m",
             failure.seconds > 2 * failure.metres / watcher.settings.speed_m_s),
            (f"It landed near the start ({home:.2f} m away)", home < LANDED_WITHIN_M),
            ("It never went back to the search", not watcher.searched_after_problem),
        ]
    if isinstance(failure, NormalInWind):
        closest = -past_fence(watcher)[0]
        return [
            ("The fence was on from before the takeoff until the landing",
             all(t.fence_on for t in watcher.log.path if t.armed)),
            (f"The fence stayed quiet (never closer than {closest:.1f} m)",
             watcher.problem is None),
            ("The whole search was flown", flight_exit_code == 0),
            (f"It landed near the start ({home:.2f} m away)", home < LANDED_WITHIN_M),
        ]
    results = failure.extra_checks(flight_exit_code) + [
        ("The problem was noticed", watcher.problem == failure.problem),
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
        ("The page did not call it a pilot takeover", not watcher.modes_after_pilot),
        ("It never went back to the search",
         not watcher.searched_after_problem and "GUIDED" not in watcher.modes_after_problem),
    ]


def _without_choice(modes):
    """The fence may choose either of two modes. After it, the pilot's switch
    passes LOITER for a moment; that is not a choice."""
    result = []
    for mode in modes:
        if mode in OWN_CHOICES:
            result.append(TAKEN)
        elif not (mode == "LOITER" and result and result[-1] == TAKEN):
            result.append(mode)
    return tuple(result)


def _check_pilot(failure, watcher, flight_exit_code):
    modes = tuple(watcher.modes_after_pilot)
    if TAKEN in failure.expected_modes:
        modes = _without_choice(modes)
    results = [
        ("The page showed that the pilot has control",
         any(t.pilot_has_control for t in watcher.log.path)),
        (f"The modes were only {', '.join(failure.expected_modes)}",
         modes == failure.expected_modes),
        ("Our program kept the link and saw the landing", flight_exit_code in (1, STOPPED)),
        ("It never went back to the search", not watcher.searched_after_problem),
    ]
    if isinstance(failure, PilotGpsJumps):
        flown = [t for t in watcher.log.path if t.armed]
        results += [
            ("The page warned the pilot", watcher.pilot_warning is not None),
            ("The fence was on before takeoff", flown[0].fence_on is True),
            ("The pilot turned the fence off", flown[-1].fence_on is False),
            ("The pilot had control until the landing",
             watcher.problem == failure.problem and watcher.pilot),
        ]
        if isinstance(failure, PilotKeepsTheFence):
            results.append((
                f"With the fence on, it took the drone {failure.taken_after_s:.0f} s "
                "after the jump", failure.taken_after_s < 20,
            ))
    elif failure.problem:
        results.append((f"The autopilot acted itself: {watcher.problem}",
                        watcher.problem == failure.problem and not watcher.pilot))
    else:
        results.append(("No protection took the drone from the pilot",
                        watcher.problem is None and watcher.pilot))
    if isinstance(failure, PilotNoWayHome):
        results += [
            (f"Flying home did not work ({-failure.got_closer_m:.0f} m further away in 20 "
             "seconds), and our program ordered nothing", failure.got_closer_m < 0),
            ("The page warned that the motors were still running",
             watcher.motors_warning is not None),
        ]
    if isinstance(failure, PilotSwitchesBack):
        results.append((
            f"Back in the program's mode it stayed in place ({failure.moved:.1f} m)",
            failure.moved < 1,
        ))
    return results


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
            said = output.read_text(errors="replace").strip()[-500:]
            raise DroneError(f"The simulator did not start. It said:\n{said}")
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
