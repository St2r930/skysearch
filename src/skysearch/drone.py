"""Connection to the drone: live telemetry, heartbeat, and safe arming."""

import math
import re
import threading
import time
from collections import deque
from dataclasses import dataclass, replace

from pymavlink import mavutil

from skysearch.safety import check_address, check_simulator_answers

mavlink = mavutil.mavlink

HEARTBEAT_PERIOD_S = 1.0
LINK_LOST_AFTER_S = 3.0  # when this program notices
DRONE_NOTICES_AFTER_S = 5  # when the drone notices, on its own clock
OUR_SYSTEM_ID = 255  # the drone's lost-link protection listens for this number
VIEWER_SYSTEM_ID = 254  # any other number, so a viewer never counts as our link
READY_FOR_S = 2.0
PILOT = {"pilot_has_control": True, "pilot_took_over": True}
LOW_VOLTAGE_FOR_S = 10  # shorter dips are normal when the motors work hard
GPS_LOST_AFTER_S = 1.0  # on the drone's clock; one missing message is no problem
GPS_LOST, GPS_JUMPED = "lost", "jumped"
FENCE_CEILING, FENCE_WALL = 1, 4  # ArduCopter's numbers for them
FENCE_SIDE, FENCE_TOP = "side", "top"
# The only modes that the drone chooses by itself, with our settings.
OWN_CHOICES = ("RTL", "LAND")
AUTOPILOT_REASON = re.compile(
    "failsafe|breached|battery 1 is|dead reckoning|ekf variance", re.IGNORECASE
)
LINK_GAP_S = 1.5  # positions normally come 4 times a second
SAME_MOMENT_S = 2.0  # a switch and its new mode are not reported together
SWITCH_STEPS = (1231, 1361, 1491, 1621, 1750)  # ArduCopter's six switch positions
GPS_ADVICE = "GPS can't be trusted. Switch to ALT_HOLD and turn the fence off"
MOTORS_ADVICE = ("The drone is on the ground, but its motors are still running. "
                 "Stay away from it")
DOWN_FOR_S = 5.0  # normally the motors stop 2 seconds after the landing
LOWER_BY_M = 0.1  # a landing drone does this 5 times a second
BATTERY_LOW, BATTERY_CRITICAL = "low", "critical"


class DroneError(Exception):
    """The drone did not do what we asked."""


class PilotTookOver(Exception):
    """A person has the drone now. Not a DroneError: nothing may be repeated."""


@dataclass(frozen=True)
class Telemetry:
    """The latest known state of the drone. None means "not known yet"."""

    mode: str | None = None
    armed: bool = False
    ready_to_arm: bool = False  # the drone's own checks before arming
    position_good: bool = False  # the drone trusts its GPS position
    latitude: float | None = None
    longitude: float | None = None
    height_m: float | None = None  # above the takeoff point
    heading_deg: float | None = None  # 0 is north, 90 is east
    speed_m_s: float | None = None  # over the ground
    clock_s: float | None = None  # the drone's own clock
    satellites: int | None = None
    battery_volts: float | None = None
    battery_percent: int | None = None
    battery_used_mah: int | None = None  # since the drone was switched on
    battery_state: str | None = None  # None, "low" or "critical", says the drone
    position_problem: str | None = None  # in the air: None, "lost" or "jumped"
    landed_motors_on: bool = False  # it is on the ground and does not switch off
    fence_on: bool | None = None  # the drone guards the fence now
    fence_crossed: str | None = None  # None, "side" or "top", says the drone
    pilot_has_control: bool = False  # a person chose the mode it is in now
    pilot_took_over: bool = False  # it happened in this flight; stays true
    # Where a simulated drone really is. Only for showing and checking: a real
    # drone does not have this, so nothing that flies may use it.
    true_position: tuple | None = None  # (latitude, longitude)
    target: tuple | None = None  # (latitude, longitude) it is flying to

    @property
    def motors_warning(self):
        """For everybody near the drone, or None. Only a warning: a command to
        stop the motors would be deadly if the drone was still in the air."""
        return MOTORS_ADVICE if self.armed and self.landed_motors_on else None

    @property
    def pilot_warning(self):
        """What the pilot should do now, or None.

        After a jump the drone soon believes the wrong position. Then its fence
        would take it away from the pilot. ALT_HOLD does not use GPS, and only
        the pilot switches the fence off: our program sends nothing.
        """
        if not (self.armed and self.pilot_took_over and self.position_problem == GPS_JUMPED):
            return None
        done = self.mode == "ALT_HOLD" and self.fence_on is False
        return None if done else GPS_ADVICE


class _Waiter:
    """Waits for the first message that `matches`."""

    def __init__(self, matches):
        self.matches = matches
        self.message = None
        self.arrived = threading.Event()


class Listener:
    """Reads what a drone says. It has no commands and sends no heartbeat.

    The only thing it ever sends is a request for telemetry. A background
    thread reads messages, so telemetry stays fresh.
    """

    system_id = VIEWER_SYSTEM_ID
    _heartbeat_period_s = None  # None: the usual one

    def __init__(self, address, timeout_s=5.0):
        check_address(address)
        self._timeout_s = timeout_s
        self._telemetry = Telemetry()
        self._last_heartbeat = None
        self._target = None  # (system ID, component ID) of the autopilot
        self._waiters = []
        self.on_position = None  # called with Telemetry for every new position
        self.on_change = None  # called with (Telemetry, text or None) for all news
        self.radio_off = False  # for tests: nothing gets out, nothing comes in
        self._gps_bad_since = None  # on the drone's clock
        self._lowest = None  # (height, when) of this landing
        self._gap_at = None  # end of the last pause in the drone's messages
        self._switch = None  # position of the mode switch on the pilot's radio
        self._switch_moved_at = None  # these three are on the drone's clock
        self._mode_changed_at = None  # not by us, and not yet explained
        self._reason_at = None  # when the autopilot last gave a reason
        self._texts = deque(maxlen=5)  # the drone's latest text messages
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._stop = threading.Event()
        try:
            # Never reconnect automatically: another drone could answer.
            self._link = mavutil.mavlink_connection(
                address, source_system=self.system_id, autoreconnect=False, retries=1
            )
        except ConnectionRefusedError as error:
            raise DroneError(
                f"Cannot connect to {address}: no simulator is running there. "
                "Start it first, in another terminal: "
                "./scripts/start_sim.sh"
            ) from error
        except OSError as error:
            raise DroneError(f"Cannot connect to {address}: {error}") from error
        self._link.handle_eof = self._link.handle_disconnect = self._on_closed
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        try:
            self._wait_until(lambda: self._target is not None, 30, "a heartbeat")
            self._after_connecting()
            self._send(
                self._link.mav.request_data_stream_send,
                *self._target, mavlink.MAV_DATA_STREAM_ALL, 4, 1,
            )
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)
        self._link.close()

    # --- What we know about the drone ---

    @property
    def telemetry(self):
        with self._lock:
            return self._telemetry

    @property
    def link_lost(self):
        last = self._last_heartbeat
        return last is None or time.monotonic() - last > LINK_LOST_AFTER_S

    @property
    def link_closed(self):
        """The connection has ended for good. It is never opened again."""
        return not self._thread.is_alive()

    # --- Internals ---

    def _after_connecting(self):
        """For Drone: checks before anything else happens."""

    def _send_heartbeat(self):
        """Nothing here on purpose: only the flight program sends heartbeats."""

    def _send(self, send, *arguments):
        if self.radio_off:
            return
        try:
            with self._send_lock:
                send(*arguments)
        except OSError as error:
            raise DroneError(f"Connection lost: {error}") from error

    def _wait_until(self, condition, timeout_s, description):
        deadline = time.monotonic() + timeout_s
        while not condition():
            if not self._thread.is_alive():
                raise DroneError(f"Connection lost while waiting for {description}")
            if time.monotonic() > deadline:
                raise DroneError(f"Timed out waiting for {description}")
            time.sleep(0.05)

    def _on_closed(self):
        raise ConnectionError("the other side closed the connection")

    def _run(self):
        """Background thread: read messages, and send heartbeats if we do that."""
        next_heartbeat = 0.0
        try:
            while not self._stop.is_set():
                if time.monotonic() >= next_heartbeat:
                    self._send_heartbeat()
                    next_heartbeat = time.monotonic() + (
                        self._heartbeat_period_s or HEARTBEAT_PERIOD_S
                    )
                message = self._link.recv_match(blocking=True, timeout=0.2)
                if message is not None and not self.radio_off:
                    self._handle(message)
        except (OSError, DroneError):
            pass  # The link is gone: telemetry stops and link_lost becomes true.

    def _handle(self, message):
        kind = message.get_type()
        sender = (message.get_srcSystem(), message.get_srcComponent())
        if (
            self._target is None
            and kind == "HEARTBEAT"
            and message.autopilot == mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
        ):
            self._target = sender
        if sender != self._target:
            return  # Not from our drone.

        changes = {}
        if kind == "HEARTBEAT":
            armed = message.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            changes = {
                "mode": mavutil.mode_mapping_acm.get(message.custom_mode, "UNKNOWN"),
                "armed": bool(armed),
            }
            changes |= self._watch_mode(changes["mode"], changes["armed"])
        elif kind == "GLOBAL_POSITION_INT" and (message.lat or message.lon):
            last = self._telemetry.clock_s
            if last is not None and message.time_boot_ms / 1000 - last > LINK_GAP_S:
                self._gap_at = message.time_boot_ms / 1000
            changes = {
                "latitude": message.lat / 1e7,
                "longitude": message.lon / 1e7,
                "height_m": message.relative_alt / 1000,
                "heading_deg": message.hdg / 100,
                "speed_m_s": math.hypot(message.vx, message.vy) / 100,
                "clock_s": message.time_boot_ms / 1000,
            }
            changes |= self._watch_unexplained_mode(changes["clock_s"])
            changes |= self._watch_landing(changes["height_m"], changes["clock_s"])
        elif kind == "RC_CHANNELS":
            changes = self._watch_switch(message.chan5_raw)
        elif kind == "POSITION_TARGET_GLOBAL_INT":
            changes = {"target": (message.lat_int / 1e7, message.lon_int / 1e7)}
        elif kind == "GPS_RAW_INT":
            changes = {"satellites": message.satellites_visible}
            changes |= self._watch_gps_fix(message.fix_type >= mavlink.GPS_FIX_TYPE_3D_FIX)
        elif kind == "SIMSTATE":
            changes = {"true_position": (message.lat / 1e7, message.lng / 1e7)}
        elif kind == "EKF_STATUS_REPORT":
            good = message.flags & mavlink.EKF_POS_HORIZ_ABS
            guessing = message.flags & mavlink.EKF_CONST_POS_MODE
            changes = {"position_good": bool(good and not guessing)}
            if message.flags & mavlink.EKF_GPS_GLITCHING:
                changes |= self._gps_jumped()
        elif kind == "BATTERY_STATUS" and message.id == 0:
            changes = {"battery_used_mah": message.current_consumed}
            if message.charge_state == mavlink.MAV_BATTERY_CHARGE_STATE_CRITICAL:
                changes["battery_state"] = BATTERY_CRITICAL
            elif message.charge_state == mavlink.MAV_BATTERY_CHARGE_STATE_LOW:
                changes["battery_state"] = BATTERY_LOW
        elif kind == "STATUSTEXT":
            self._texts.append(message.text)
            if AUTOPILOT_REASON.search(message.text):
                self._reason_at = self._telemetry.clock_s
            if message.text.startswith("GPS Glitch"):
                changes = self._gps_jumped()
            if message.text.endswith((" fence breached", " fences breached")):
                top = message.text.startswith("Max Alt")
                changes = {"fence_crossed": FENCE_TOP if top else FENCE_SIDE}
            # The same news as above, but it comes at once.
            if message.text.startswith("Battery 1 is critical"):
                changes = {"battery_state": BATTERY_CRITICAL}
            elif message.text.startswith("Battery 1 is low"):
                changes = {"battery_state": BATTERY_LOW}
        elif kind == "SYS_STATUS":
            ready = (
                message.onboard_control_sensors_health
                & mavlink.MAV_SYS_STATUS_PREARM_CHECK
            )
            changes = {
                "battery_volts": message.voltage_battery / 1000,
                "battery_percent": message.battery_remaining,
                "ready_to_arm": bool(ready),
                "fence_on": bool(
                    message.onboard_control_sensors_enabled
                    & mavlink.MAV_SYS_STATUS_GEOFENCE
                ),
            }
        with self._lock:
            if self._telemetry.battery_state == BATTERY_CRITICAL:
                changes.pop("battery_state", None)  # it never gets better in the air
            self._telemetry = replace(self._telemetry, **changes)
            for waiter in self._waiters:
                if waiter.message is None and waiter.matches(message):
                    waiter.message = message
                    waiter.arrived.set()
            telemetry = self._telemetry
        if kind == "HEARTBEAT":
            # Only now: when the link counts as good, the mode is already new.
            self._last_heartbeat = time.monotonic()
        if self.on_position and "latitude" in changes:
            self.on_position(telemetry)
        text = message.text if kind == "STATUSTEXT" else None
        if self.on_change and (changes or text):
            self.on_change(telemetry, text)

    def _is_our_mode(self, mode):
        """Did this program ask for it? A viewer never asks for anything."""
        return False

    def _watch_mode(self, mode, armed):
        """Who changed the mode: we, the drone itself, or a person?

        The drone does not say it. But by itself it only chooses to fly home
        or to land, and a pilot's switch moves at the same moment.
        """
        now = self._telemetry
        if armed and not now.armed:
            self._mode_changed_at = self._switch_moved_at = None
            return {"pilot_has_control": False, "pilot_took_over": False}
        if not armed or mode == now.mode:
            return {}
        self._mode_changed_at = None
        if self._is_our_mode(mode):
            return {"pilot_has_control": False}
        if mode not in OWN_CHOICES or self._is_recent(self._switch_moved_at):
            if mode in OWN_CHOICES:
                self._switch_moved_at = None  # one movement explains one change
            else:
                self._mode_changed_at = now.clock_s  # its switch may come later
            return PILOT
        self._mode_changed_at = now.clock_s
        return {"pilot_has_control": False}

    def _watch_switch(self, pulse):
        if not 900 < pulse < 2200:
            return {}  # no radio
        position = sum(pulse >= step for step in SWITCH_STEPS)
        before, self._switch = self._switch, position
        if before in (None, position) or not self._telemetry.armed:
            return {}
        if self._is_recent(self._mode_changed_at):
            self._mode_changed_at = None
            return PILOT
        self._switch_moved_at = self._telemetry.clock_s
        return {}

    def _watch_unexplained_mode(self, clock_s):
        """For Drone: a person can also change the mode without a radio."""
        return {}

    def _is_recent(self, moment):
        clock = self._telemetry.clock_s
        return None not in (moment, clock) and clock - moment <= SAME_MOMENT_S

    def _watch_landing(self, height_m, clock_s):
        """A landing drone that gets no lower has reached the ground.

        The drone itself may not notice it: in wind it leans against the wind,
        thinks that it still flies, and leaves its motors on.
        """
        now = self._telemetry
        coming_down = now.mode == "LAND" or (now.mode == "RTL" and height_m < 1)
        if now.armed and now.landed_motors_on and height_m < self._lowest[0] + 1:
            return {}  # a small change of the measured height means nothing
        if not (now.armed and coming_down):
            self._lowest = None
            return {"landed_motors_on": False}
        if self._lowest is None or height_m <= self._lowest[0] - LOWER_BY_M:
            self._lowest = (height_m, clock_s)
        return {"landed_motors_on": clock_s - self._lowest[1] >= DOWN_FOR_S}

    def _watch_gps_fix(self, has_fix):
        """GPS that stays away is a problem. GPS that comes back is good news."""
        now = self._telemetry
        if not now.armed or now.position_problem == GPS_JUMPED:
            return {}
        if has_fix:
            self._gps_bad_since = None
            return {"position_problem": None} if now.position_good else {}
        if self._gps_bad_since is None:
            self._gps_bad_since = now.clock_s
        elif now.clock_s - self._gps_bad_since >= GPS_LOST_AFTER_S:
            return {"position_problem": GPS_LOST}
        return {}

    def _gps_jumped(self):
        """GPS disagrees with the drone's own movement sensors.

        This is remembered until the end of the flight. After about 10 seconds
        the drone starts to believe the wrong position and reports that
        everything is fine again.
        """
        now = self._telemetry
        if not now.armed or now.position_problem or self._gps_bad_since is not None:
            return {}
        return {"position_problem": GPS_JUMPED}


class Drone(Listener):
    """A drone that we also command. Sends our heartbeat all the time."""

    system_id = OUR_SYSTEM_ID
    _asked_mode = None  # the mode we asked for, until the drone changes to it

    # --- What we can ask the drone to do ---

    def check_is_simulator(self):
        """Ask the drone, right now, to prove it is simulated.

        Raises SafetyError unless both answers are clear. Old answers are
        never reused.
        """
        parameter = self._ask(
            self._link.mav.param_request_read_send,
            (*self._target, b"SIM_SPEEDUP", -1),
            lambda m: m.get_type() == "PARAM_VALUE" and m.param_id == "SIM_SPEEDUP",
        )
        version = self._ask(
            self._link.mav.command_long_send,
            (*self._target, mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
             mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0),
            lambda m: m.get_type() == "AUTOPILOT_VERSION",
        )
        check_simulator_answers(parameter and parameter.param_value, version)
        # A simulator may run faster than real time. The drone counts seconds
        # on its own clock, so our heartbeat has to keep up with it.
        self._heartbeat_period_s = HEARTBEAT_PERIOD_S / max(1, parameter.param_value)

    def wait_for_position(self):
        """Wait until the drone knows where it stands."""
        self._wait_until(
            lambda: self.telemetry.position_good and self.telemetry.latitude is not None,
            90, "a good position",
        )

    def get_ready(self):
        """Wait until the drone has started up, then prepare it for flying.

        The order matters. While starting, the drone reads the mode switch of
        its radio and would undo our choice of mode.
        """
        self._wait_until_ready()
        self.set_mode("GUIDED")
        self._wait_until_ready()  # the checks are stricter in GUIDED mode

    def _wait_until_ready(self, timeout_s=90):
        """Wait until the drone's own checks pass.

        The drone updates these checks about once per second and they depend
        on the mode, so "ready" must stay true for a moment to count.
        """
        ready_since = None

        def steadily_ready():
            nonlocal ready_since
            state = self.telemetry
            # Before arming, the drone's own checks accept a predicted
            # position. Flying needs a real one, so wait for that as well.
            if not (state.ready_to_arm and state.position_good):
                ready_since = None
                return False
            ready_since = ready_since or time.monotonic()
            return time.monotonic() - ready_since >= READY_FOR_S

        self._wait_until(steadily_ready, timeout_s, "the drone to be ready")

    def set_mode(self, name):
        self._check_pilot()
        modes = mavutil.mode_mapping_acm
        number = next(key for key, value in modes.items() if value == name)
        self._asked_mode = name
        try:
            self._command(
                mavlink.MAV_CMD_DO_SET_MODE,
                mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number,
            )
            self._wait_until(
                lambda: self.telemetry.mode == name or self.telemetry.pilot_took_over,
                self._timeout_s, f"mode {name}",
            )
        finally:
            self._asked_mode = None
        self._check_pilot()

    def _check_pilot(self):
        """Every flying command asks this first. A person always wins."""
        if self.telemetry.pilot_took_over:
            raise PilotTookOver

    def _is_our_mode(self, mode):
        return mode == self._asked_mode

    def _watch_unexplained_mode(self, clock_s):
        """The drone changed to flying home or landing. We did not ask for it
        and no switch moved. Without a reason from the drone it was a person,
        for example with an app. In doubt, a person has the drone."""
        changed = self._mode_changed_at
        if changed is None or clock_s - changed <= SAME_MOMENT_S:
            return {}
        self._mode_changed_at = None
        if self._reason_at is not None and self._reason_at >= changed - SAME_MOMENT_S:
            return {}
        if self._telemetry.mode not in OWN_CHOICES or self._had_link_gap(changed):
            return {}
        return PILOT

    def _had_link_gap(self, changed):
        """After a lost link we may have missed the drone's reason."""
        return self._gap_at is not None and self._gap_at >= changed - SAME_MOMENT_S

    def get_parameter(self, name):
        reply = self._ask(
            self._link.mav.param_request_read_send,
            (*self._target, name.encode(), -1),
            lambda m: m.get_type() == "PARAM_VALUE" and m.param_id == name,
        )
        if reply is None:
            raise DroneError(f"The drone did not tell its setting {name}")
        return reply.param_value

    def set_parameter(self, name, value):
        """Change one ArduCopter setting and check that the drone took it."""
        reply = self._ask(
            self._link.mav.param_set_send,
            (*self._target, name.encode(), value, mavlink.MAV_PARAM_TYPE_REAL32),
            lambda m: m.get_type() == "PARAM_VALUE" and m.param_id == name,
        )
        if reply is None:
            raise DroneError(f"The drone did not confirm the setting {name}")
        if not math.isclose(reply.param_value, value, rel_tol=1e-5, abs_tol=1e-5):
            raise DroneError(
                f"The drone kept {name} at {reply.param_value:g}, not {value:g}"
            )

    def set_return(self, height_m, speed_m_s):
        """Height and speed for flying home.

        ArduCopter's own values are at least 15 m and up to 10 m/s. The drone
        never goes down before returning: if it is higher, it stays higher.
        """
        self.set_parameter("RTL_ALT_M", height_m)
        self.set_parameter("RTL_SPEED_MS", speed_m_s)

    def set_lost_link_return(self):
        """If our heartbeat stops, the drone itself flies home and lands.

        ArduCopter's own value is "do nothing". Without a good position it
        lands on the spot, because it cannot find the way home.
        """
        self.set_parameter("MAV_GCS_SYSID", OUR_SYSTEM_ID)
        self.set_parameter("MAV_GCS_SYSID_HI", 0)  # only this one number counts
        self.set_parameter("FS_GCS_TIMEOUT", DRONE_NOTICES_AFTER_S)
        self.set_parameter("FS_GCS_ENABLE", 1)  # 1: fly home

    def set_battery_limits(self, settings):
        """Low battery: fly home. Critical battery: land on the spot.

        ArduCopter's own value for both is "only warn". The drone acts on each
        limit once, and "critical" is stronger than "low" and a lost link.
        """
        capacity = self.get_parameter("BATT_CAPACITY")
        if not capacity > 0:
            raise DroneError("The drone does not know the size of its battery")
        self.set_parameter("BATT_LOW_TIMER", LOW_VOLTAGE_FOR_S)
        self.set_parameter("BATT_LOW_VOLT", settings.low_volts)
        self.set_parameter("BATT_CRT_VOLT", settings.critical_volts)
        self.set_parameter("BATT_LOW_MAH", capacity * settings.low_percent / 100)
        self.set_parameter("BATT_CRT_MAH", capacity * settings.critical_percent / 100)
        self.set_parameter("BATT_FS_LOW_ACT", 2)  # 2: fly home
        self.set_parameter("BATT_FS_CRT_ACT", 1)  # 1: land

    def set_position_loss_landing(self):
        """Without a trusted position: land, never fly home.

        ArduCopter reacts alone only after 8 seconds without GPS, and not at
        all to a jump. So the flight program watches GPS too and is faster.
        """
        self.set_parameter("FS_EKF_ACTION", 1)  # 1: land
        self.set_parameter("FS_DR_ENABLE", 1)  # 1: land; ArduCopter's own is fly home
        # 16 is ArduCopter's own value. 8: once landing, a new problem (link,
        # battery) does not change that to flying home.
        self.set_parameter("FS_OPTIONS", 16 + 8)

    def set_fence(self, corners, top_m):
        """A wall around `corners` (latitude, longitude) and a ceiling.

        The drone guards them itself, also without our program. If it crosses
        one, it flies home. It refuses to start outside the fence.
        """
        self.set_parameter("FENCE_ENABLE", 0)  # while it changes
        self._upload_fence(corners)
        self.set_parameter("FENCE_ALT_MAX", top_m)
        self.set_parameter("FENCE_TYPE", FENCE_CEILING + FENCE_WALL)
        self.set_parameter("FENCE_ACTION", 1)  # 1: fly home, or land if it can't
        self.set_parameter("FENCE_ENABLE", 1)

    def check_fence_is_on(self):
        """The pilot's radio can have a fence switch, so ask just before takeoff."""
        try:
            self._wait_until(lambda: self.telemetry.fence_on, self._timeout_s, "the fence")
        except DroneError as error:
            raise DroneError(
                "The fence is off, so the drone does not start. "
                "Is the fence switch on the radio on?"
            ) from error

    def remove_fence(self):
        """For landing on the spot: a crossed fence would stop the landing."""
        self.set_parameter("FENCE_ENABLE", 0)

    def _upload_fence(self, corners):
        """The drone asks for the corners one by one and then says "accepted"."""
        points = [(round(a * 1e7), round(b * 1e7)) for a, b in corners]
        send = self._link.mav
        answer = self._ask_fence(send.mission_count_send, len(points))
        for number, point in enumerate(points):
            if answer is None or "REQUEST" not in answer.get_type() or answer.seq != number:
                break
            answer = self._ask_fence(
                send.mission_item_int_send, number, mavlink.MAV_FRAME_GLOBAL,
                mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, 0, 0,
                len(points), 0, 0, 0, *point, 0,
            )
        accepted = (
            answer is not None and answer.get_type() == "MISSION_ACK"
            and answer.type == mavlink.MAV_MISSION_ACCEPTED
        )
        if not accepted or self._read_fence() != points:
            raise DroneError("The drone did not accept the fence")

    def _read_fence(self):
        """The corners that the drone really has, to compare them with ours."""
        send = self._link.mav
        answer = self._ask_fence(send.mission_request_list_send)
        if answer is None or answer.get_type() != "MISSION_COUNT":
            return None
        points = []
        for number in range(answer.count):
            item = self._ask_fence(send.mission_request_int_send, number)
            if item is None or item.get_type() != "MISSION_ITEM_INT" or item.seq != number:
                return None
            points.append((item.x, item.y))
        return points

    def _ask_fence(self, send, *arguments):
        kind = mavlink.MAV_MISSION_TYPE_FENCE
        return self._ask(
            send, (*self._target, *arguments, kind),
            lambda m: m.get_type().startswith("MISSION_")
            and getattr(m, "mission_type", None) == kind,
        )

    def arm(self):
        """Start the motors. The safety check runs again first."""
        if self.telemetry.mode != "GUIDED":
            raise DroneError(f"Not starting the motors in mode {self.telemetry.mode}")
        self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self._wait_until(lambda: self.telemetry.armed, self._timeout_s, "arming")

    def disarm(self):
        self._check_pilot()
        self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        self._wait_until(
            lambda: not self.telemetry.armed, self._timeout_s, "disarming"
        )

    def take_off(self, height_m):
        """Start climbing. Does not wait until the height is reached."""
        self._check_pilot()
        self._command(mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, height_m)

    def go_to(self, latitude, longitude, height_m):
        """Start flying to a point. Does not wait. Works in GUIDED mode only."""
        self._check_pilot()
        use_only_position = (
            mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        self._send(
            self._link.mav.set_position_target_global_int_send,
            0, *self._target, mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            use_only_position,
            round(latitude * 1e7), round(longitude * 1e7), height_m,
            0, 0, 0, 0, 0, 0, 0, 0,
        )

    # --- Internals ---

    def _command(self, command, *params):
        """Send a command and wait for the drone to accept it.

        Every command goes through here, so no arm command can skip the check.
        """
        if command == mavlink.MAV_CMD_COMPONENT_ARM_DISARM and params[0] != 0:
            self.check_is_simulator()
        self._texts.clear()
        padded = [*params, *[0] * (7 - len(params))]
        reply = self._ask(
            self._link.mav.command_long_send,
            (*self._target, command, 0, *padded),
            lambda m: m.get_type() == "COMMAND_ACK" and m.command == command,
        )
        name = mavlink.enums["MAV_CMD"][command].name
        if reply is None:
            raise DroneError(f"No reply to {name}")
        if reply.result != mavlink.MAV_RESULT_ACCEPTED:
            result = mavlink.enums["MAV_RESULT"][reply.result].name
            time.sleep(0.3)  # The drone may explain why just after its reply.
            reason = "; ".join(self._texts) or "no reason given"
            raise DroneError(f"The drone rejected {name}: {result} ({reason})")

    def _ask(self, send, arguments, matches):
        """Send something and return the first matching reply, or None."""
        waiter = _Waiter(matches)
        with self._lock:
            self._waiters.append(waiter)
        try:
            self._send(send, *arguments)
            waiter.arrived.wait(self._timeout_s)
            return waiter.message
        finally:
            with self._lock:
                self._waiters.remove(waiter)

    def _after_connecting(self):
        self.check_is_simulator()

    def _send_heartbeat(self):
        self._send(
            self._link.mav.heartbeat_send,
            mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, mavlink.MAV_STATE_ACTIVE,
        )
