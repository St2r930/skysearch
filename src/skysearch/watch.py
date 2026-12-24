"""A separate viewer: it shows the drone even when the flight program is gone.

It has its own connection and only listens (see Listener). So it cannot
control the drone, and the drone does not mistake it for the flight program.
Everything on the page comes from the drone itself.
"""

import math
import time

from skysearch.drone import FENCE_TOP, GPS_JUMPED, GPS_LOST, DroneError, Listener
from skysearch.planner import to_metres
from skysearch.progress import HEIGHT_WITHIN_M, STUCK_AFTER_S, Progress, WayHome

SAME_POINT_M = 0.5
LANDING_WITHIN_M = 3.0
LOST_LINK = "Lost link"
LOW_BATTERY = "Low battery"
PILOT = "Pilot has control"
POINT_NOT_REACHED = "Point not reached"
HEIGHT_NOT_REACHED = "Takeoff height not reached"
NO_WAY_HOME = "Can't fly home"
CROSSED, TOO_HIGH = "Fence crossed", "Too high"
EMPTY_BATTERY = "Battery almost empty"
GPS_WORDS = {GPS_LOST: "GPS lost", GPS_JUMPED: "GPS position jumped"}
# These end in a landing. Flying home is never the drone's answer to them.
LANDING_REASONS = {EMPTY_BATTERY, NO_WAY_HOME, *GPS_WORDS.values()}


class Watcher:
    """Turns the drone's messages into simple words for the page."""

    def __init__(self, plan, settings, log):
        self.plan = plan
        self.settings = settings
        self.log = log
        self.flying = False
        self.landed = False
        self._problems = []  # what went wrong, if the drone said so
        self.mode = None
        self.modes_after_problem = []
        self.point = None  # number of the route point it is flying to
        self.searched_after_problem = False
        self.landing_from = None  # where "land on the spot" began, in metres
        self.gps_came_back = False
        self._progress = Progress()
        self._way_home = WayHome(earlier=1)
        self.motors_warning = None  # the latest one
        self.pilot = False  # has control now
        self.pilot_warning = None  # the latest one
        self.modes_after_pilot = []  # every mode since the takeover
        self._position_problem = None
        self._landing = False
        self._top_m = 0.0  # the highest point since it turned home

    @property
    def problem(self):
        return " + ".join(self._problems) or None

    def update(self, telemetry, text=None):
        """Called for every piece of news, in the order the drone sent it."""
        if self.landed:
            return
        if not self.flying:
            if not telemetry.armed:
                return
            self.flying = True
            self.log.event("Motors running, taking off")
        elif not telemetry.armed:
            self.landed = True
            self.log.event("Landed, motors off")
            self.log.finish()
            return
        if telemetry.position_problem != self._position_problem:
            self._position_problem = telemetry.position_problem
            if self._position_problem:
                self._add_problem(GPS_WORDS[self._position_problem])
            else:
                self.gps_came_back = True
                self.log.event("GPS is back, the drone keeps landing"
                               if self.mode == "LAND" else "GPS is back")
        if telemetry.fence_crossed:
            self._add_problem(TOO_HIGH if telemetry.fence_crossed == FENCE_TOP else CROSSED)
        if text:
            self._read_text(text)
        if telemetry.pilot_took_over and not self.modes_after_pilot:
            self.modes_after_pilot.append(telemetry.mode)
        elif self.modes_after_pilot and telemetry.mode != self.modes_after_pilot[-1]:
            self.modes_after_pilot.append(telemetry.mode)
        pilot_changed = telemetry.pilot_has_control != self.pilot
        self.pilot = telemetry.pilot_has_control
        if telemetry.pilot_warning and not self.pilot_warning:
            self.pilot_warning = telemetry.pilot_warning
            self.log.event(self.pilot_warning)
        if telemetry.motors_warning and not self.motors_warning:
            self.motors_warning = telemetry.motors_warning
            self.log.event(self.motors_warning)
        if telemetry.mode != self.mode:
            self._new_mode(telemetry)
        elif pilot_changed:
            self._say_mode()
        if telemetry.mode == "GUIDED":
            self._find_point(telemetry)
            self._find_stuck(telemetry)
        elif telemetry.mode == "RTL" and not self._landing:
            self._find_landing(telemetry)
            self._find_no_way_home(telemetry)

    def _read_text(self, text):
        if text.startswith("GCS Failsafe Cleared"):
            self.log.event("Link is back, the search stays off")
        elif text.startswith(("GCS Failsafe", "GCS + Battery Failsafe")):
            self._add_problem(LOST_LINK)
        elif text.startswith("Battery 1 is low"):
            self._add_problem(LOW_BATTERY)
        elif text.startswith("Battery 1 is critical"):
            self._add_problem(EMPTY_BATTERY)

    def _add_problem(self, problem):
        if problem in self._problems:
            return
        if problem == EMPTY_BATTERY and LOW_BATTERY in self._problems:
            self._problems.remove(LOW_BATTERY)
        self._problems.append(problem)
        self.log.event(problem, problem=self.problem)
        # The new mode may arrive before or after the reason for it. Some reasons
        # mean landing, so do not call flying home their result.
        if self.mode == "LAND" or (
            self.mode == "RTL" and problem not in LANDING_REASONS
        ):
            self._say_mode()

    def _new_mode(self, telemetry):
        self.mode = telemetry.mode
        self._way_home = WayHome(earlier=1)
        if self.mode == "LAND" and telemetry.latitude is not None:
            self.landing_from = to_metres(
                (telemetry.latitude, telemetry.longitude), self.settings.takeoff
            )
        self._say_mode()

    def _say_mode(self):
        mode = self.mode
        if self.problem and self.modes_after_problem[-1:] != [mode]:
            self.modes_after_problem.append(mode)
        if self.pilot:
            doing = {"RTL": ": flying home", "LAND": ": landing here"}.get(mode, "")
            self.log.event(PILOT + doing)
            return
        why = f"{self.problem}: " if self.problem else ""
        if mode == "LAND" and self.problem == LOW_BATTERY:
            why = ""  # not the reason for landing; the real one comes in a moment
        if mode == "RTL" and LANDING_REASONS.issuperset(self._problems):
            why = ""  # the same: these never make it fly home
        if mode == "RTL":
            self.log.event(f"{why}flying home" if why else "Flying home")
        elif mode == "LAND":
            self.log.event(f"{why}landing here" if why else "Landing here")

    def _find_point(self, telemetry):
        """The drone says where it is going, so we know which line it is on."""
        if telemetry.target is None:
            return
        target = to_metres(telemetry.target, self.settings.takeoff)
        for number, point in enumerate(self.plan.route):
            if math.dist(target, point) < SAME_POINT_M:
                break
        else:
            return
        if number == self.point:
            return
        self.point = number
        if self.problem or self.modes_after_pilot:
            self.searched_after_problem = True
        line = number // 2 + 1
        what = "Searching along" if number % 2 else "Flying to"
        self.log.event(f"{what} line {line}", line)

    def _find_stuck(self, telemetry):
        """The drone does not know that it is stuck, so look at its position.

        A moment earlier than the flight program, to know why it flies home.
        """
        if self._problems or self.modes_after_pilot:
            return
        if None in (telemetry.latitude, telemetry.height_m, telemetry.clock_s):
            return
        up_or_down = abs(self.settings.height_m - telemetry.height_m)
        words = POINT_NOT_REACHED
        if self.point is None:
            distance = up_or_down
            if distance > HEIGHT_WITHIN_M:
                words = HEIGHT_NOT_REACHED
        else:
            position = to_metres(
                (telemetry.latitude, telemetry.longitude), self.settings.takeoff
            )
            distance = math.dist(position, self.plan.route[self.point]) + up_or_down
        # Also at a point it has reached: a healthy drone flies on at once. If it
        # stays, the message with the next point was lost.
        stuck = self._progress.is_stuck(
            self.point, distance, telemetry.clock_s, STUCK_AFTER_S - 1
        )
        if stuck:
            self._add_problem(words)

    def _find_no_way_home(self, telemetry):
        """The same question as in the flight program, for the page."""
        if self._landing or self.modes_after_pilot or telemetry.position_problem:
            return
        if None in (telemetry.latitude, telemetry.height_m, telemetry.clock_s):
            return
        distance = math.hypot(*to_metres(
            (telemetry.latitude, telemetry.longitude), self.settings.takeoff
        ))
        to_climb = self.settings.height_m - telemetry.height_m
        if self._way_home.is_impossible(distance, to_climb, telemetry.clock_s):
            self._add_problem(NO_WAY_HOME)

    def _find_landing(self, telemetry):
        if telemetry.latitude is None:
            return
        position = to_metres((telemetry.latitude, telemetry.longitude), self.settings.takeoff)
        # It may first climb to the return height, so wait until it goes down.
        self._top_m = max(self._top_m, telemetry.height_m)
        if (
            math.hypot(*position) < LANDING_WITHIN_M
            and telemetry.height_m < self._top_m - 0.5
        ):
            self._landing = True
            self.log.event("Landing")


def connect(address, log, watcher, timeout_s=None):
    """Keep trying: the simulator opens this door only after a flight starts."""
    started = time.monotonic()
    while True:
        try:
            listener = Listener(address)
            break
        except DroneError:
            if timeout_s is not None and time.monotonic() - started > timeout_s:
                raise
            time.sleep(0.5)
    listener.on_position = log.add
    listener.on_change = watcher.update
    return listener
