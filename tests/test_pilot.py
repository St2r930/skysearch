"""A person takes the drone. From then on our program must not fly it."""

import socket
import threading
import time
from dataclasses import replace
from pathlib import Path

import pytest
from pymavlink.dialects.v20 import ardupilotmega
from test_failures import SilentDrone, events, need_simulator

from skysearch import demo, watch
from skysearch.drone import Drone, PilotTookOver, Telemetry, mavlink
from skysearch.flight import Flight
from skysearch.flightlog import FlightLog
from skysearch.planner import make_plan, to_metres
from skysearch.settings import load_settings

SMALL_FIELD = Path(__file__).parent.parent / "config/small_field.toml"


@pytest.fixture
def watcher():
    settings = load_settings(SMALL_FIELD)
    plan = make_plan(settings)
    return watch.Watcher(plan, settings, FlightLog(plan, settings))


class Wire:
    """Stands between the flight program and the drone and reads along.

    `after` holds the kinds of all messages that our program sent after the
    drone had reported a mode that only a person chooses.
    """

    def __init__(self, drone_port):
        self._drone_port = drone_port
        self._server = socket.create_server(("127.0.0.1", 0))
        self.port = self._server.getsockname()[1]
        self.before, self.after, self.heartbeats = set(), [], []
        self.taken_at = None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        program, _ = self._server.accept()
        drone = socket.create_connection(("127.0.0.1", self._drone_port))
        threading.Thread(target=self._copy, args=(drone, program, self._from_drone),
                         daemon=True).start()
        self._copy(program, drone, self._from_program)

    def _copy(self, source, target, look):
        parser = ardupilotmega.MAVLink(None)
        parser.robust_parsing = True
        try:
            while data := source.recv(4096):
                target.sendall(data)
                for message in parser.parse_buffer(data) or []:
                    look(message)
        except OSError:
            pass
        for end in (source, target):
            end.close()

    def _from_drone(self, message):
        loiter = 5
        if (
            self.taken_at is None and message.get_type() == "HEARTBEAT"
            and message.custom_mode == loiter and message.autopilot == 3
        ):
            self.taken_at = time.monotonic()

    def _from_program(self, message):
        kind = message.get_type()
        if self.taken_at is None:
            self.before.add(kind)
        elif kind == "HEARTBEAT":
            self.heartbeats.append(time.monotonic() - self.taken_at)
        else:
            self.after.append((kind, round(time.monotonic() - self.taken_at, 3)))


def fly(failure, watcher, tmp_path, instance, wire=None, speedup=5):
    need_simulator()
    options = ["--settings", str(SMALL_FIELD), "--recording", str(tmp_path / "f.json"),
               "--picture", str(tmp_path / "f.svg")]
    return demo.run(failure, watcher, options, tmp_path / "sim", instance=instance,
                    speedup=speedup, flight_port=wire and wire.port)


@pytest.mark.parametrize(("instance", "make"), [
    (131, demo.PilotInSearch), (132, demo.PilotInTakeoff), (133, demo.PilotOnWayHome),
    (134, demo.PilotThenLowBattery), (135, demo.PilotThenGpsLost),
    (136, demo.PilotSwitchesBack), (141, demo.PilotGpsJumps), (142, demo.PilotKeepsTheFence),
    (144, demo.PilotIsLate),
])
def test_after_a_takeover_our_program_sends_only_its_heartbeat(
    watcher, tmp_path, capfd, instance, make
):
    failure = make()
    wire = Wire(5760 + 10 * instance)
    code = fly(failure, watcher, tmp_path, instance, wire)
    results = demo.check(failure, watcher, code)
    assert all(good for _, good in results), (results, events(watcher))
    assert "COMMAND_LONG" in wire.before  # so the wire really sees commands
    assert wire.after == []
    assert wire.heartbeats[-1] > 3  # real seconds: it went on until the landing
    printed = capfd.readouterr().out
    assert "The pilot has control" in printed and "Landed. Motors are off." in printed
    assert "The drone itself" not in printed


def test_low_battery_is_not_called_a_takeover(watcher, tmp_path, capfd):
    failure = demo.LowBatteryNoPilot()
    code = fly(failure, watcher, tmp_path, 137)
    results = demo.check(failure, watcher, code)
    assert all(good for _, good in results), (results, events(watcher))
    assert "pilot" not in capfd.readouterr().out.lower()
    assert not any(t.pilot_took_over for t in watcher.log.path)


class PilotWinsAgain(demo.PilotThenLowBattery):
    """The autopilot flies home because of the battery, the pilot says no."""

    expected_modes = ("LOITER", "RTL", "ALT_HOLD", "LAND")

    def cause(self, test):
        super().cause(test)
        demo._wait(lambda: test.watcher.mode == "RTL", 60, None, "the flight home")
        demo._drone_seconds(test, 4)
        self.finish(test, "ALT_HOLD")
        demo._drone_seconds(test, 8)
        self.finish(test, "LAND")


def test_pilot_can_take_the_drone_back_from_the_autopilot(watcher, tmp_path):
    wire = Wire(5760 + 1380)
    fly(PilotWinsAgain(), watcher, tmp_path, 138, wire)
    assert tuple(watcher.modes_after_pilot) == PilotWinsAgain.expected_modes
    assert watcher.pilot
    assert wire.after == []


class ProgramStoppedOrKilled(demo.PilotInSearch):
    """Ctrl+C must not take the drone from the pilot, and neither must a crash."""

    def cause(self, test):
        self.take_over(test)
        test.flight.terminate()
        demo._drone_seconds(test, 10)
        self.after_stop = (test.flight.poll(), test.watcher.mode)
        test.flight.kill()
        demo._drone_seconds(test, 12)
        self.after_kill = test.watcher.mode
        self.finish(test, "RTL")


def test_ending_our_program_does_not_take_the_drone_from_the_pilot(watcher, tmp_path):
    failure = ProgramStoppedOrKilled()
    fly(failure, watcher, tmp_path, 139)
    assert failure.after_stop == (None, "LOITER")  # still running, pilot still flies
    assert failure.after_kill == "LOITER"
    assert watcher.modes_after_pilot == ["LOITER", "RTL"]


class PersonWithAnApp(demo.PilotInSearch):
    """No radio switch moves: the mode is changed by another ground station."""

    def cause(self, test):
        test.control._command(
            mavlink.MAV_CMD_DO_SET_MODE, mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6
        )


def test_flying_home_without_a_reason_counts_as_a_person(watcher, tmp_path, capfd):
    fly(PersonWithAnApp(), watcher, tmp_path, 140)
    printed = capfd.readouterr().out
    assert "The pilot has control" in printed
    assert "the pilot took over)" in printed


def test_does_not_start_when_the_radio_switches_the_fence_off(watcher, start_simulator):
    """The worst moment: after all checks, just before the motors."""
    with Drone(start_simulator(143)) as drone:
        radio = demo.Radio(demo.RADIO_PORT + 1430, drone)
        try:
            flight = Flight(drone, watcher.plan, watcher.settings)
            get_ready = drone.get_ready

            def get_ready_then_switch():
                get_ready()
                drone.check_fence_is_on()  # it was on until now
                radio.fence(on=False)
                drone._wait_until(lambda: not drone.telemetry.fence_on, 10, "the switch")

            drone.get_ready = get_ready_then_switch
            flight.run()
        finally:
            radio.close()
        assert "The fence is off" in flight.problem
        assert not any(t.armed for t in flight.path)


# --- Without a simulator ---


@pytest.mark.parametrize(("change", "warned"), [
    ({}, True), ({"mode": "ALT_HOLD"}, True), ({"fence_on": False}, True),
    ({"mode": "ALT_HOLD", "fence_on": False}, False),  # the pilot has done both
    ({"position_problem": None}, False), ({"pilot_took_over": False}, False),
    ({"pilot_has_control": False, "mode": "RTL"}, True),  # the fence has taken it
])
def test_warning_stays_until_the_pilot_has_done_both_things(change, warned):
    state = Telemetry(armed=True, mode="LOITER", fence_on=True, pilot_took_over=True,
                      pilot_has_control=True, position_problem="jumped")
    assert bool(replace(state, **change).pilot_warning) == warned


@pytest.mark.parametrize("mode", ["LOITER", "GUIDED", "RTL"])
@pytest.mark.parametrize("trouble", [
    {}, {"position_problem": "lost"}, {"battery_state": "critical"},
    {"fence_crossed": "side"},
])
def test_no_trouble_makes_our_program_fight_the_pilot(watcher, mode, trouble):
    drone = SilentDrone(mode, silent_s=0)
    drone.telemetry = replace(
        drone.telemetry, pilot_took_over=True, pilot_has_control=True, **trouble
    )
    flight = Flight(drone, watcher.plan, watcher.settings)
    with pytest.raises(PilotTookOver):
        flight._wait(lambda: False, 5, "a point")
    drone.lands_soon()
    flight._leave_to_pilot()
    assert drone.commands == []
    assert flight.problem == "the pilot took over"
