"""A separate viewer: it shows the drone even when the flight program is gone.

It has its own connection and only listens (see Listener). So it cannot
control the drone, and the drone does not mistake it for the flight program.
Everything on the page comes from the drone itself.
"""

import math
import time

from skysearch.drone import DroneError, Listener
from skysearch.planner import to_metres

SAME_POINT_M = 0.5
LANDING_WITHIN_M = 3.0
LOST_LINK = "Lost link"


class Watcher:
    """Turns the drone's messages into simple words for the page."""

    def __init__(self, plan, settings, log):
        self.plan = plan
        self.settings = settings
        self.log = log
        self.flying = False
        self.landed = False
        self.problem = None  # what went wrong, if the drone said so
        self.mode = None
        self.modes_after_problem = []
        self.point = None  # number of the route point it is flying to
        self.searched_after_problem = False
        self._landing = False
        self._top_m = 0.0  # the highest point since it turned home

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
        if text:
            self._read_text(text)
        if telemetry.mode != self.mode:
            self._new_mode(telemetry.mode)
        if telemetry.mode == "GUIDED":
            self._find_point(telemetry)
        elif telemetry.mode == "RTL" and not self._landing:
            self._find_landing(telemetry)

    def _read_text(self, text):
        if text.startswith("GCS Failsafe Cleared"):
            self.log.event("Link is back, the search stays off")
        elif text.startswith("GCS Failsafe"):
            self.problem = LOST_LINK
            self.log.event("Lost link", problem=LOST_LINK)
            # The new mode may arrive before or after the reason for it.
            if self.mode in ("RTL", "LAND"):
                self._say_mode()

    def _new_mode(self, mode):
        self.mode = mode
        self._say_mode()

    def _say_mode(self):
        mode = self.mode
        if self.problem:
            self.modes_after_problem.append(mode)
        why = f"{self.problem}: " if self.problem else ""
        if mode == "RTL":
            self.log.event(f"{why}flying home" if why else "Flying home")
        elif mode == "LAND":
            self.log.event(f"{why}landing on the spot" if why else "Landing on the spot")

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
        if self.problem:
            self.searched_after_problem = True
        line = number // 2 + 1
        what = "Searching along" if number % 2 else "Flying to"
        self.log.event(f"{what} line {line}", line)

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
