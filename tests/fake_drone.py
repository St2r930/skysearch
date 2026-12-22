"""A pretend drone for tests. It speaks MAVLink over a local TCP port."""

import socket
import threading
import time

from pymavlink import mavutil

mavlink = mavutil.mavlink

SPEEDYBEE_BOARD = 1136 << 16
USB_VENDOR = 0x1209


class FakeDrone:
    """By default it answers like the simulator. Tests change its answers."""

    def __init__(self):
        self.sim_speedup = 1.0  # None: does not answer
        self.param_name = b"SIM_SPEEDUP"
        self.answer_system = 1  # system ID that the setting's answer comes from
        self.answers_version = True
        self.board_version = 0
        self.vendor_id = 0
        self.armed = False
        self.arm_commands = 0
        self.sim_checks = 0
        self.heartbeats_received = 0
        self._server = socket.create_server(("127.0.0.1", 0))
        self.address = f"tcp:127.0.0.1:{self._server.getsockname()[1]}"
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def become_real(self):
        """From now on, answer like a SpeedyBee F405 V4."""
        self.sim_speedup = None
        self.board_version = SPEEDYBEE_BOARD
        self.vendor_id = USB_VENDOR

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)
        self._server.close()

    def _run(self):
        self._server.settimeout(0.1)
        client = None
        while client is None:
            if self._stop.is_set():
                return
            try:
                client, _ = self._server.accept()
            except TimeoutError:
                pass
        client.settimeout(0.02)
        self._mav = mavlink.MAVLink(client.makefile("wb", buffering=0), 1, 1)
        next_heartbeat = 0.0
        with client:
            while not self._stop.is_set():
                try:
                    if time.monotonic() >= next_heartbeat:
                        self._send_heartbeat()
                        next_heartbeat = time.monotonic() + 0.1
                    data = client.recv(4096)
                except TimeoutError:
                    continue
                except OSError:
                    return
                if not data:
                    return
                for message in self._mav.parse_buffer(data) or []:
                    self._reply(message)

    def _send_heartbeat(self):
        flags = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if self.armed:
            flags |= mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        self._mav.heartbeat_send(
            mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            flags, 4, mavlink.MAV_STATE_STANDBY,
        )

    def _reply(self, message):
        kind = message.get_type()
        if kind == "HEARTBEAT":
            self.heartbeats_received += 1
        elif kind == "PARAM_REQUEST_READ":
            self.sim_checks += 1
            if self.sim_speedup is not None:
                self._mav.srcSystem = self.answer_system
                self._mav.param_value_send(
                    self.param_name, self.sim_speedup,
                    mavlink.MAV_PARAM_TYPE_REAL32, 1, 0,
                )
                self._mav.srcSystem = 1
        elif kind == "COMMAND_LONG":
            if message.command == mavlink.MAV_CMD_REQUEST_MESSAGE:
                if self.answers_version:
                    self._mav.autopilot_version_send(
                        0, 0, 0, 0, self.board_version,
                        [0] * 8, [0] * 8, [0] * 8, self.vendor_id, 0, 0,
                    )
            elif message.command == mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                self.armed = message.param1 == 1
                self.arm_commands += self.armed
                self._mav.command_ack_send(
                    message.command, mavlink.MAV_RESULT_ACCEPTED
                )
