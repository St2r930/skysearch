"""Connection to the drone: live telemetry, heartbeat, and safe arming."""

import math
import threading
import time
from collections import deque
from dataclasses import dataclass, replace

from pymavlink import mavutil

from skysearch.safety import check_address, check_simulator_answers

mavlink = mavutil.mavlink

HEARTBEAT_PERIOD_S = 1.0
LINK_LOST_AFTER_S = 3.0
READY_FOR_S = 2.0


class DroneError(Exception):
    """The drone did not do what we asked."""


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
    clock_s: float | None = None  # the drone's own clock
    satellites: int | None = None
    battery_volts: float | None = None
    battery_percent: int | None = None
    battery_used_mah: int | None = None  # since the drone was switched on


class _Waiter:
    """Waits for the first message that `matches`."""

    def __init__(self, matches):
        self.matches = matches
        self.message = None
        self.arrived = threading.Event()


class Drone:
    """One connected drone.

    A background thread reads messages and sends our heartbeat, so telemetry
    stays fresh while the main program is busy.
    """

    def __init__(self, address, timeout_s=5.0):
        check_address(address)
        self._timeout_s = timeout_s
        self._telemetry = Telemetry()
        self._last_heartbeat = None
        self._target = None  # (system ID, component ID) of the autopilot
        self._waiters = []
        self._recording = None  # a list of Telemetry while recording
        self._texts = deque(maxlen=5)  # the drone's latest text messages
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._stop = threading.Event()
        try:
            # Never reconnect automatically: another drone could answer.
            self._link = mavutil.mavlink_connection(
                address, source_system=255, autoreconnect=False, retries=1
            )
        except OSError as error:
            raise DroneError(f"Cannot connect to {address}: {error}") from error
        self._link.handle_eof = self._link.handle_disconnect = self._on_closed
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        try:
            self._wait_until(lambda: self._target is not None, 30, "a heartbeat")
            self.check_is_simulator()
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

    def start_recording(self):
        """Keep every new position from now on."""
        with self._lock:
            self._recording = []

    def stop_recording(self):
        """Return the recorded path as a list of Telemetry."""
        with self._lock:
            path, self._recording = self._recording, None
            return path or []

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
        modes = mavutil.mode_mapping_acm
        number = next(key for key, value in modes.items() if value == name)
        self._command(
            mavlink.MAV_CMD_DO_SET_MODE,
            mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number,
        )
        self._wait_until(
            lambda: self.telemetry.mode == name, self._timeout_s, f"mode {name}"
        )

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

    def arm(self):
        """Start the motors. The safety check runs again first."""
        if self.telemetry.mode != "GUIDED":
            raise DroneError(f"Not starting the motors in mode {self.telemetry.mode}")
        self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self._wait_until(lambda: self.telemetry.armed, self._timeout_s, "arming")

    def disarm(self):
        self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        self._wait_until(
            lambda: not self.telemetry.armed, self._timeout_s, "disarming"
        )

    def take_off(self, height_m):
        """Start climbing. Does not wait until the height is reached."""
        self._command(mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, height_m)

    def go_to(self, latitude, longitude, height_m):
        """Start flying to a point. Does not wait. Works in GUIDED mode only."""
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

    def _send(self, send, *arguments):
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
        """Background thread: send heartbeats and read messages."""
        next_heartbeat = 0.0
        try:
            while not self._stop.is_set():
                if time.monotonic() >= next_heartbeat:
                    self._send(
                        self._link.mav.heartbeat_send,
                        mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID,
                        0, 0, mavlink.MAV_STATE_ACTIVE,
                    )
                    next_heartbeat = time.monotonic() + HEARTBEAT_PERIOD_S
                message = self._link.recv_match(blocking=True, timeout=0.2)
                if message is not None:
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
            self._last_heartbeat = time.monotonic()
            armed = message.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            changes = {
                "mode": mavutil.mode_mapping_acm.get(message.custom_mode, "UNKNOWN"),
                "armed": bool(armed),
            }
        elif kind == "GLOBAL_POSITION_INT" and (message.lat or message.lon):
            changes = {
                "latitude": message.lat / 1e7,
                "longitude": message.lon / 1e7,
                "height_m": message.relative_alt / 1000,
                "heading_deg": message.hdg / 100,
                "clock_s": message.time_boot_ms / 1000,
            }
        elif kind == "GPS_RAW_INT":
            changes = {"satellites": message.satellites_visible}
        elif kind == "EKF_STATUS_REPORT":
            good = message.flags & mavlink.EKF_POS_HORIZ_ABS
            guessing = message.flags & mavlink.EKF_CONST_POS_MODE
            changes = {"position_good": bool(good and not guessing)}
        elif kind == "BATTERY_STATUS" and message.id == 0:
            changes = {"battery_used_mah": message.current_consumed}
        elif kind == "STATUSTEXT":
            self._texts.append(message.text)
        elif kind == "SYS_STATUS":
            ready = (
                message.onboard_control_sensors_health
                & mavlink.MAV_SYS_STATUS_PREARM_CHECK
            )
            changes = {
                "battery_volts": message.voltage_battery / 1000,
                "battery_percent": message.battery_remaining,
                "ready_to_arm": bool(ready),
            }
        with self._lock:
            self._telemetry = replace(self._telemetry, **changes)
            if self._recording is not None and "latitude" in changes:
                self._recording.append(self._telemetry)
            for waiter in self._waiters:
                if waiter.message is None and waiter.matches(message):
                    waiter.message = message
                    waiter.arrived.set()
