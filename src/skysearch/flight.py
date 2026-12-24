"""Fly the planned survey: take off, visit every point, return and land.

The most important rule: once the motors are running, this program does not
end before it has told the drone to come home and has seen it land.
"""

import math
import signal
import threading
import time
from contextlib import contextmanager

from skysearch.drone import (
    BATTERY_CRITICAL,
    BATTERY_LOW,
    FENCE_SIDE,
    FENCE_TOP,
    GPS_JUMPED,
    GPS_LOST,
    DroneError,
    PilotTookOver,
)
from skysearch.flightlog import FlightLog
from skysearch.planner import is_inside, to_metres, to_position
from skysearch.progress import ARRIVED_WITHIN_M, HEIGHT_WITHIN_M, Progress, WayHome

TAKEOFF_WITHIN_M = 3.0  # the drone must start this close to the planned point
RETURN_TRIES = 3
ON_GROUND_M = 0.5
# The drone chose one of these itself: it is already on its way down or home.
COMING_DOWN = ("RTL", "LAND")


GPS_WORDS = {GPS_LOST: "GPS lost", GPS_JUMPED: "GPS position jumped"}
BATTERY_WORDS = {BATTERY_CRITICAL: "Battery almost empty", BATTERY_LOW: "Low battery"}

POINT_NOT_REACHED = "Point not reached"
HEIGHT_NOT_REACHED = "Takeoff height not reached"
NO_WAY_HOME = "Can't fly home"
PILOT_WORDS = "Pilot has control"
FENCE_WORDS = {FENCE_SIDE: "Fence crossed", FENCE_TOP: "Too high"}


def reason_to_land(state):
    """Why flying home is not safe now, or None."""
    if state.position_problem:
        return GPS_WORDS[state.position_problem]
    if state.battery_state == BATTERY_CRITICAL:
        return BATTERY_WORDS[BATTERY_CRITICAL]
    return None


class StopRequested(Exception):
    """The user pressed Ctrl+C."""


class Flight:
    def __init__(self, drone, plan, settings, log=None):
        self.drone = drone
        self.plan = plan
        self.settings = settings
        self.log = log or FlightLog(plan, settings)
        self.lines_flown = 0
        self.problem = None  # why the survey ended early, if it did
        self.stopped_by_user = False
        self._land_reason = None  # once set, it stays: GPS may come back
        self._landing_said = False
        self._motors_warned = False
        self._fence_removed = False
        self._stop = threading.Event()

    @property
    def path(self):
        return self.log.path

    def run(self):
        self.drone.on_position = self.log.add
        try:
            self._run()
        except BaseException as error:
            if not isinstance(error, KeyboardInterrupt):
                self.log.event(f"Problem: {error}")
            raise
        finally:
            self.log.finish()

    def _run(self):
        self.log.event("Getting ready")
        self._prepare()
        with self._catch_stop_signals():
            try:
                self._search_and_return()
            except PilotTookOver:
                self._leave_to_pilot()

    def _search_and_return(self):
        try:
            say("Safety check again, then starting the motors ...")
            self.log.event("Starting the motors")
            self.drone.check_fence_is_on()
            self.drone.arm()
            self._check_stop()
            self._take_off()
            self._fly_lines()
            say("Survey finished. Returning ...")
            self.log.event("Search finished, flying home")
        except PilotTookOver:
            raise  # no way home, no landing: nothing at all
        except StopRequested:
            self._stop.clear()  # so that another Ctrl+C is noticed
            self.problem = "stopped by you"
            self.stopped_by_user = True
            say("Stopping: the drone returns and lands. Please wait ...")
            self.log.event("Stopped early, flying home")
        except Exception as error:  # Whatever went wrong, bring it home.
            self.problem = str(error)
            if self.drone.link_lost:
                what = "out of reach"  # we cannot know what it does now
            elif self.drone.telemetry.mode == "LAND" or self._must_land():
                what = "landing here"
            else:
                what = "flying home"
            say(f"Problem: {error}. The drone is {what} ...")
            self.log.event(f"{error}: {what}", problem=self.problem)
        self._come_home()

    # --- Parts of the flight ---

    def _prepare(self):
        """Everything that can be done before the motors start."""
        drone, settings = self.drone, self.settings
        drone.set_return(settings.height_m, settings.speed_m_s)
        drone.set_parameter("WP_SPD", settings.speed_m_s)
        drone.set_lost_link_return()
        drone.set_battery_limits(settings)
        drone.set_position_loss_landing()
        fence = [to_position(p, settings.takeoff) for p in self.plan.fence]
        drone.set_fence(fence, self.plan.ceiling_m)
        say("Waiting until the drone is ready ...")
        drone.wait_for_position()
        position = self._position()
        distance = math.hypot(*position)
        if distance > TAKEOFF_WITHIN_M:
            where = "inside" if is_inside(position, self.plan.fence) else "outside"
            raise DroneError(
                f"The drone is {distance:.0f} m from the takeoff point in the "
                f"settings file, {where} the fence. It does not start"
            )
        drone.get_ready()

    def _take_off(self):
        height = self.settings.height_m
        say(f"Taking off to {height:g} m ...")
        self.log.event("Taking off")
        self.drone.take_off(height)
        self._wait(
            lambda: self.drone.telemetry.height_m >= height - HEIGHT_WITHIN_M,
            30 + height * 2, HEIGHT_NOT_REACHED,
            lambda: height - self.drone.telemetry.height_m,
        )

    def _fly_lines(self):
        for number in range(self.plan.line_count):
            say(f"Line {number + 1} of {self.plan.line_count}")
            self.log.event(f"Flying to line {number + 1}", number + 1)
            self._fly_to(2 * number)
            self.log.event(f"Searching along line {number + 1}", number + 1)
            self._fly_to(2 * number + 1)
            self.lines_flown += 1

    def _fly_to(self, index):
        """Fly to one point of the route and wait until the drone is there."""
        target = self.plan.route[index]
        height = self.settings.height_m
        distance = math.dist(self._position(), target)
        self.drone.go_to(*self.plan.waypoints[index], height)

        def sideways():
            return math.dist(self._position(), target)

        def up_or_down():
            return abs(self.drone.telemetry.height_m - height)

        def arrived():
            return sideways() <= ARRIVED_WITHIN_M and up_or_down() <= ARRIVED_WITHIN_M

        limit = 30 + 3 * distance / self.settings.speed_m_s
        self._wait(arrived, limit, POINT_NOT_REACHED, lambda: sideways() + up_or_down())

    def _come_home(self):
        """Return, land, and wait until the motors are off.

        ArduCopter does the flying (RTL mode), so it also works if our
        program stops after this command.
        """
        if (self.drone.telemetry.height_m or 0) < ON_GROUND_M:
            try:
                self.drone.disarm()  # The drone refuses this if it is flying.
                say("The drone is on the ground. Motors are off.")
                self.log.event("On the ground, motors off")
                return
            except DroneError:
                pass  # It is flying after all, so return as usual.
        if self.drone.link_lost:
            self._wait_for_link()
        self._command_return()
        deadline = time.monotonic() + self._return_limit()
        landing = self.drone.telemetry.mode == "LAND"
        way_home = WayHome()
        while self.drone.telemetry.armed:
            height = self.drone.telemetry.height_m
            above_home = math.hypot(*self._position()) < TAKEOFF_WITHIN_M
            if not landing and above_home and height < self.settings.height_m - 0.5:
                landing = True
                self.log.event("Landing")
            self._check_pilot()
            if self.drone.telemetry.mode == "RTL" and not landing:
                self._check_way_home(way_home)
                # Slow is fine. _check_way_home ends a flight that gets nowhere.
                deadline = time.monotonic() + self._return_limit()
            self._land_if_needed()
            on_ground = self._warn_about_motors()
            if self._stop.is_set():
                self._stop.clear()
                if on_ground:
                    raise DroneError("The program ends, but the motors are still running")
                say("Already returning. The program ends after landing.")
            if self.drone.link_lost:
                self._wait_for_link()
                self._command_return()
                way_home = WayHome()  # nobody was watching in the meantime
            if time.monotonic() > deadline and not on_ground:
                raise DroneError("The drone has not landed in time. Check it!")
            time.sleep(0.05)
        say("Landed. Motors are off.")
        self.log.event("Landed, motors off")

    def _check_way_home(self, way_home):
        """The last option: if flying home gets nowhere, land on the spot."""
        state = self.drone.telemetry
        if self._must_land() or self.drone.link_lost or state.clock_s is None:
            return
        distance = math.hypot(*self._position())
        to_climb = self.settings.height_m - state.height_m
        if way_home.is_impossible(distance, to_climb, state.clock_s):
            self._land_reason = NO_WAY_HOME

    def _warn_about_motors(self):
        """Is it on the ground with running motors? Then say so, and only that."""
        warning = self.drone.telemetry.motors_warning
        if warning and not self._motors_warned:
            self._motors_warned = True
            say(f"WARNING: {warning}.")
            self.log.event(warning)
        return warning is not None

    def _leave_to_pilot(self):
        """A person has the drone. From here on this program only listens.

        It sends no commands until the end, whatever happens. Only the
        heartbeat goes on, or the drone would think that the link is lost.
        """
        if self.lines_flown < self.plan.line_count:
            before = f"{self.problem}, then " if self.problem else ""
            self.problem = f"{before}the pilot took over"
        say("The pilot has control. This program sends no more flying commands. "
            "It keeps the link alive until the drone has landed.")
        self.log.event(PILOT_WORDS)
        said, warned, link_was_lost = PILOT_WORDS, False, False
        while (state := self.drone.telemetry).armed:
            if state.pilot_warning and not warned:
                warned = True
                say(f"WARNING FOR THE PILOT: {state.pilot_warning}.")
                self.log.event(state.pilot_warning)
            self._warn_about_motors()
            words = self._who_flies(state)
            if words and words != said:
                said = words
                say(f"{words}.")
                self.log.event(words)
            if self._stop.is_set():
                self._stop.clear()
                say("The pilot has control, so the drone does not return. "
                    "The program ends after the landing.")
            if self.drone.link_closed:
                raise DroneError(
                    "The connection ended, so this program did NOT see the drone "
                    "land. The pilot has control"
                )
            if self.drone.link_lost != link_was_lost:
                link_was_lost = not link_was_lost
                say("No link to the drone." if link_was_lost else "The link is back.")
            time.sleep(0.05)
        say("Landed. Motors are off.")
        self.log.event("Landed, motors off")

    def _who_flies(self, state):
        """None: not known yet. The reason may arrive just after the new mode."""
        if state.pilot_has_control:
            return PILOT_WORDS
        why = (
            GPS_WORDS.get(state.position_problem)
            or BATTERY_WORDS.get(state.battery_state)
            or FENCE_WORDS.get(state.fence_crossed)
        )
        if why is None:
            return None
        return f"{why}: {'landing here' if state.mode == 'LAND' else 'flying home'}"

    def _command_return(self):
        """Ask for the flight home, unless the drone is already coming down."""
        for attempt in range(1, RETURN_TRIES + 1):
            state = self.drone.telemetry
            if not state.armed or state.mode in COMING_DOWN:
                return
            if self._must_land():
                return  # flying home is not safe, see _land_if_needed
            try:
                self.drone.set_mode("RTL")
                return
            except DroneError as error:
                say(f"Return command failed ({attempt} of {RETURN_TRIES}): {error}")
        if self.drone.link_lost:
            return  # it has its own protection for that
        self._land_reason = self._land_reason or NO_WAY_HOME

    def _land_if_needed(self):
        """Land on the spot when flying home is not safe.

        No way home: too much wind, or something holds the drone.
        Bad position: the drone alone would notice too late or not at all.
        Critical battery: the drone lands alone, but it decides that only once.
        If one of our commands crossed its decision, this repeats it.
        """
        state = self.drone.telemetry
        reason = self._must_land()
        if not reason or not state.armed:
            return
        if not self._landing_said and self.problem != reason:
            before = f"{self.problem} + " if self.problem and reason == NO_WAY_HOME else ""
            self.problem = before + reason
            say(f"{reason}. The drone lands where it is.")
            self.log.event(f"{reason}: landing here", problem=reason)
        self._landing_said = True
        if state.mode != "LAND":
            try:
                self.drone.set_mode("LAND")
            except DroneError as error:
                say(f"Landing command failed, trying again: {error}")
        elif not self._fence_removed and reason != NO_WAY_HOME:
            # Braking or wind can carry it over the fence. The drone would
            # then stop landing and fly home, so the fence has done its work.
            try:
                self.drone.remove_fence()
                self._fence_removed = True
            except DroneError as error:
                say(f"Could not switch off the fence, trying again: {error}")

    def _wait_for_link(self):
        """We cannot reach the drone. Its own protection brings it home.

        If the link comes back, the flight home goes on. The search never does.
        """
        say("No link to the drone. It should now come down safely by itself.")
        self.log.event("Lost link: the drone should come down by itself")
        deadline = time.monotonic() + self._return_limit()
        while self.drone.link_lost:
            if self._stop.is_set():
                self._stop.clear()
                say("Still waiting for the link. The program ends after landing.")
            if self.drone.link_closed or time.monotonic() > deadline:
                raise DroneError(
                    "The link did not come back, so this program did NOT see the "
                    "drone land. Check it!"
                )
            time.sleep(0.05)
        say("The link is back. The search stays off.")
        if self.drone.telemetry.armed:
            self.log.event("Link is back, the search stays off")
        else:
            time.sleep(1)  # landed: get all the news, for an honest report

    def _return_limit(self):
        """The longest time that flying home and landing may take."""
        distance = math.hypot(*self._position())
        return 120 + 3 * distance / self.settings.speed_m_s + 5 * self.settings.height_m

    # --- Helpers ---

    def _position(self):
        t = self.drone.telemetry
        if t.latitude is None:
            raise DroneError("The drone's position is not known")
        return to_metres((t.latitude, t.longitude), self.settings.takeoff)

    def _check_stop(self):
        if self._stop.is_set():
            raise StopRequested

    def _check_pilot(self):
        if self.drone.telemetry.pilot_took_over:
            raise PilotTookOver

    def _must_land(self):
        """Why the drone must land where it is, or None. Never taken back."""
        self._land_reason = self._land_reason or reason_to_land(self.drone.telemetry)
        return self._land_reason

    def _wait(self, condition, timeout_s, problem, distance=None):
        """Wait until `condition` is true.

        If the drone stops getting closer (`distance` in metres), or needs too
        long, the search ends with `problem` as the reason.
        """
        deadline = time.monotonic() + timeout_s
        progress = Progress()
        while not condition():
            self._check_pilot()
            self._check_stop()
            if self.drone.link_lost:
                raise DroneError("Link lost")
            if self.drone.telemetry.position_problem:
                raise DroneError(self._must_land())
            state = self.drone.telemetry
            if state.mode in COMING_DOWN or state.fence_crossed:
                time.sleep(0.3)  # the mode and the reason do not arrive together
                self._check_pilot()
                state = self.drone.telemetry
                raise DroneError(
                    FENCE_WORDS.get(state.fence_crossed)
                    or BATTERY_WORDS.get(state.battery_state)
                    or "The drone stopped the search by itself"
                )
            stuck = distance is not None and progress.is_stuck(
                problem, distance(), state.clock_s
            )
            if stuck or time.monotonic() > deadline:
                raise DroneError(problem)
            time.sleep(0.05)
        self._check_pilot()
        self._check_stop()

    @contextmanager
    def _catch_stop_signals(self):
        """Turn Ctrl+C, `kill` and a closed terminal into a polite request.

        Normally they end a program at once. Here they only set a flag, which
        the flight checks many times per second.
        """
        names = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
        old = {name: signal.signal(name, lambda *_: self._stop.set()) for name in names}
        try:
            yield
        finally:
            for name, handler in old.items():
                signal.signal(name, handler)


def say(text):
    """Print, but never let a closed terminal stop the flight."""
    try:
        print(text, flush=True)
    except OSError:
        pass
