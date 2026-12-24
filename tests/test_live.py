"""The browser page: its data, and that it can only be looked at."""

import json
import urllib.error
import urllib.request
from pathlib import Path

import pytest

from skysearch.cli import main
from skysearch.drone import Telemetry
from skysearch.flightlog import FlightLog
from skysearch.live import LiveView
from skysearch.planner import make_plan
from skysearch.settings import load_settings

SMALL_FIELD = Path(__file__).parent.parent / "config/small_field.toml"


@pytest.fixture
def log():
    settings = load_settings(SMALL_FIELD)
    return FlightLog(make_plan(settings), settings)


@pytest.fixture
def view(log):
    view = LiveView(log.snapshot)
    yield view
    view.close(wait_s=0)


def position(clock, height=8.0):
    return Telemetry(
        armed=True, latitude=-35.363261, longitude=149.165230, height_m=height,
        heading_deg=90.0, speed_m_s=2.5, clock_s=clock, battery_percent=80,
    )


def get(url):
    with urllib.request.urlopen(url, timeout=2) as answer:
        return answer.read().decode()


def test_page_gets_only_new_positions(log, view):
    log.event("Getting ready")
    log.add(position(1.0))
    log.add(position(1.25))
    first = json.loads(get(view.url + "data?start=0"))
    assert len(first["samples"]) == 2
    assert first["line_count"] == 4
    assert first["samples"][0]["x"] == pytest.approx(0)
    log.add(position(1.5))
    log.event("Searching along line 1", 1)
    log.finish()
    log.add(position(1.75))  # too late, the flight is over
    second = json.loads(get(view.url + "data?start=2"))
    assert [s["t"] for s in second["samples"]] == [1.5]
    assert second["events"][-1] == {"t": 1.5, "text": "Searching along line 1", "line": 1, "problem": None}
    assert second["finished"]


def test_strange_requests_do_no_harm(view):
    for start in ("-5", "abc", ""):
        assert json.loads(get(f"{view.url}data?start={start}"))["start"] == 0
    for path in ("../../pyproject.toml", "drone.py", "web/app.js"):
        with pytest.raises(urllib.error.HTTPError, match="404"):
            get(view.url + path)


def test_page_is_view_only_and_only_for_this_computer(view):
    assert view.url.startswith("http://127.0.0.1:")
    for method in ("POST", "PUT", "DELETE"):
        request = urllib.request.Request(view.url + "data", data=b"{}", method=method)
        with pytest.raises(urllib.error.HTTPError, match="501"):
            urllib.request.urlopen(request, timeout=2)


def test_page_needs_nothing_from_the_internet(view):
    for path in ("", "style.css", "app.js"):
        text = get(view.url + path)
        assert "http://" not in text and "https://" not in text


def test_second_page_uses_another_port(log, view):
    other = LiveView(log.snapshot)
    try:
        assert other.url != view.url
        assert "SkySearch" in get(other.url)
    finally:
        other.close(wait_s=0)


def test_replay_without_a_flight_gives_a_clear_error(tmp_path, capsys):
    assert main(["replay", "--recording", str(tmp_path / "none.json")]) == 1
    assert "No saved flight yet" in capsys.readouterr().err


def test_saved_flight_can_be_loaded(log, tmp_path):
    log.add(position(1.0))
    log.finish()
    log.save(tmp_path / "new folder/flight.json")
    saved = json.loads((tmp_path / "new folder/flight.json").read_text())
    assert saved == json.loads(json.dumps(log.snapshot()))
