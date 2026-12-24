"""Whole flights in the real ArduCopter simulator, and the flight report."""

import fcntl
import json
import os
import pty
import re
import select
import subprocess
import sys
import termios
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from skysearch.drone import Drone, Telemetry
from skysearch.flight import Flight
from skysearch.picture import draw_plan
from skysearch.planner import make_plan, to_metres, to_position
from skysearch.report import make_report
from skysearch.settings import load_settings

SMALL_FIELD = Path(__file__).parent.parent / "config/small_field.toml"


@pytest.fixture
def survey():
    settings = load_settings(SMALL_FIELD)
    return settings, make_plan(settings)


def test_full_survey_in_the_simulator(start_simulator, survey):
    settings, plan = survey
    with Drone(start_simulator(6)) as drone:
        flight = Flight(drone, plan, settings)
        flight.run()
        assert not drone.telemetry.armed
        assert drone.telemetry.height_m < 0.5
    assert flight.problem is None
    assert flight.lines_flown == plan.line_count
    assert [event["text"] for event in flight.log.snapshot()["events"]] == [
        "Getting ready", "Starting the motors", "Taking off",
        *[text.format(n) for n in (1, 2, 3, 4)
          for text in ("Flying to line {}", "Searching along line {}")],
        "Search finished, flying home", "Landing", "Landed, motors off",
    ]
    report = make_report(plan, settings, flight)
    assert report.highest_m == pytest.approx(8, abs=1)  # not 15 m on the way home
    assert report.smallest_gap_m > 0.5  # inside the field all the time
    assert report.landing_error_m < 1
    assert report.distance_m == pytest.approx(plan.distance_m, rel=0.1)
    assert report.time_s == pytest.approx(plan.flight_time_s, rel=0.25)
    # The planner assumes the drone faces along each line, so check that too.
    middle = [
        t for t in flight.path
        if t.height_m > 7 and is_middle_of_a_line(t, plan, settings)
    ]
    assert len(middle) > 20
    for t in middle:
        assert min(abs(t.heading_deg - east_west) for east_west in (90, 270)) < 10


def is_middle_of_a_line(t, plan, settings):
    x, y = to_metres((t.latitude, t.longitude), settings.takeoff)
    on_line = any(abs(y - a[1]) < 0.5 for a in plan.route)
    return on_line and 5 < x < 15


@pytest.mark.parametrize(
    ("instance", "how"), [(7, "keyboard"), (8, "terminal closed"), (9, "kill")]
)
def test_stopping_in_the_air_brings_the_drone_home(start_simulator, tmp_path, instance, how):
    """Run the real command in its own terminal and interrupt it in the air."""
    address = start_simulator(instance)
    picture = tmp_path / "flight.svg"
    controller, terminal = pty.openpty()
    log = tmp_path / "output.txt"
    process = subprocess.Popen(
        [sys.executable, "-c", "from skysearch.cli import main; raise SystemExit(main())",
         "fly", "--settings", SMALL_FIELD, "--address", address, "--picture", picture,
         "--recording", tmp_path / "flight.json", "--no-browser"],
        stdin=terminal,
        stdout=open(log, "w") if how != "keyboard" else terminal,
        stderr=subprocess.STDOUT,
        preexec_fn=lambda: (os.setsid(), take_terminal(terminal)),
    )
    os.close(terminal)
    try:
        if how == "keyboard":
            printed = read_until(controller, "Line 2")
            os.write(controller, b"\x03")  # what the Ctrl+C keys send
            printed += read_until(controller, "Please wait")
            os.write(controller, b"\x03")  # an impatient second time
            printed += read_until(controller, "Picture:")
            assert "Already returning" in printed
        else:
            wait_for_text(log, "Line 2")
            if how == "kill":
                process.terminate()
            else:
                os.close(controller)
                controller = None
            process.wait(timeout=40)
            printed = log.read_text()
        assert process.wait(timeout=10) == 130
    finally:
        if process.poll() is None:
            process.kill()
        if controller is not None:
            os.close(controller)
    assert "Landed. Motors are off." in printed
    assert "NOT FINISHED (stopped by you), 1 of 4 lines" in printed
    assert float(re.search(r"Landed: +([\d.]+) m", printed).group(1)) < 1
    assert 'class="flown"' in picture.read_text()
    saved = json.loads((tmp_path / "flight.json").read_text())
    assert saved["finished"] and saved["samples"]
    words = [event["text"] for event in saved["events"]]
    assert words[-3:] == ["Stopped early, flying home", "Landing", "Landed, motors off"]


def take_terminal(terminal):
    fcntl.ioctl(terminal, termios.TIOCSCTTY, 0)


def read_until(controller, text, timeout_s=40):
    printed, deadline = "", time.monotonic() + timeout_s
    while text not in printed:
        assert time.monotonic() < deadline, printed
        if select.select([controller], [], [], 0.5)[0]:
            printed += os.read(controller, 4096).decode()
    return printed


def wait_for_text(path, text, timeout_s=40):
    deadline = time.monotonic() + timeout_s
    while text not in path.read_text():
        assert time.monotonic() < deadline, path.read_text()
        time.sleep(0.05)


# --- The report, with made-up flights ---


def flight_along(points, settings, **changes):
    """A pretend flight through (x, y, height) points, one every second."""
    path = []
    for second, (x, y, height) in enumerate(points):
        latitude, longitude = to_position((x, y), settings.takeoff)
        path.append(Telemetry(
            mode="GUIDED", armed=True, position_good=True, latitude=latitude, longitude=longitude,
            height_m=height, clock_s=100.0 + second, battery_percent=90 - second,
            battery_used_mah=50 + 10 * second,
        ))
    values = {"path": path, "problem": None, "lines_flown": 4, **changes}
    return SimpleNamespace(**values)


def test_report_numbers(survey):
    settings, plan = survey
    flight = flight_along([(0, 0, 0), (0, 0, 8), (20, 0, 9), (0, 3, 0)], settings)
    # After the motors stop, the record must not change the report.
    flight.path.append(replace(flight.path[-1], armed=False, height_m=99, clock_s=999))
    report = make_report(plan, settings, flight)
    assert report.highest_m == 9
    assert report.time_s == 3
    assert report.distance_m == pytest.approx(20 + 20.22, abs=0.05)
    assert report.landing_error_m == pytest.approx(3, abs=0.01)
    assert report.smallest_gap_m == pytest.approx(5, abs=0.05)
    assert "yes, never closer than" in report.text
    assert "3% (30 mAh), 87% left" in report.text


def test_report_says_when_the_drone_left_the_field(survey):
    settings, plan = survey
    flight = flight_along([(0, 0, 8), (0, -9, 8), (0, 0, 0)], settings)
    assert "NO, up to 4.0 m outside" in make_report(plan, settings, flight).text


def test_report_does_not_use_a_position_that_cannot_be_trusted(survey):
    settings, plan = survey
    flight = flight_along([(0, 0, 8), (5, 0, 8), (0, 0, 0)], settings)
    flight.path[1] = replace(flight.path[1], position_problem="lost")
    text = make_report(plan, settings, flight).text
    assert text.count("NOT KNOWN, the position could not be trusted") == 2
    assert "from the takeoff point" not in text


def test_report_does_not_guess_what_happened_without_a_link(survey):
    settings, plan = survey
    flight = flight_along([(0, 0, 8), (5, 0, 8), (0, 0, 0)], settings)
    flight.path[2] = replace(flight.path[2], clock_s=150)
    text = make_report(plan, settings, flight).text
    assert "Stayed inside:   NOT KNOWN, the link was lost" in text


def test_report_without_a_flight(survey):
    settings, plan = survey
    report = make_report(plan, settings, flight_along([], settings))
    assert report.text == "No flight was recorded."
    assert "flown" not in draw_plan(plan, report.path)


def test_refuses_to_start_away_from_the_planned_takeoff(start_simulator, survey):
    settings, plan = survey
    latitude, longitude = settings.takeoff
    moved = replace(settings, takeoff=(latitude + 0.0001, longitude))  # 11 m north
    with Drone(start_simulator(4)) as drone:
        with pytest.raises(Exception, match="11 m from the takeoff point"):
            Flight(drone, plan, moved).run()
        assert not drone.telemetry.armed
