"""The route must cover the whole area with as few lines as possible."""

import math
import random
import re
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import pytest

from skysearch import planner
from skysearch.cli import main
from skysearch.picture import draw_plan
from skysearch.planner import ground_width, make_plan
from skysearch.settings import SettingsError, SurveySettings, load_settings

EXAMPLE = Path(__file__).parent.parent / "config/survey.toml"
TAKEOFF = (-35.363261, 149.165230)


def settings_for(corners_m, height_m=10.0):
    """Settings for an area given in metres east and north of takeoff."""
    area = tuple(planner._to_position(corner, TAKEOFF) for corner in corners_m)
    return SurveySettings(area, TAKEOFF, height_m, 5.0, 62.0, 0.2)


def random_shape(seed):
    """A star-like shape around a centre. Many of these have dents."""
    rng = random.Random(seed)
    count = rng.randint(3, 9)
    # Evenly spread directions with some noise, so edges never cross.
    angles = [2 * math.pi * (i + rng.uniform(-0.3, 0.3)) / count for i in range(count)]
    return [
        (100 + r * math.cos(a), 60 + r * math.sin(a))
        for a in angles
        for r in [rng.uniform(20, 90)]
    ]


SHAPES = {
    "rectangle": [(0, 0), (150, 0), (150, 40), (0, 40)],
    "triangle": [(0, 0), (120, 10), (30, 90)],
    "L shape": [(0, 0), (100, 0), (100, 30), (30, 30), (30, 100), (0, 100)],
    "U shape": [(0, 0), (90, 0), (90, 80), (60, 80), (60, 25), (30, 25), (30, 80), (0, 80)],
    **{f"random {seed}": random_shape(seed) for seed in range(30)},
}


def is_seen(point, plan):
    """Is the point under the camera on at least one line?"""
    for a, b in zip(plan.route[::2], plan.route[1::2]):
        length = math.dist(a, b)
        along = ((point[0] - a[0]) * (b[0] - a[0]) + (point[1] - a[1]) * (b[1] - a[1])) / length
        across = abs(planner._side(a, b, point)) / length
        if -1e-3 <= along <= length + 1e-3 and across <= plan.strip_width_m / 2:
            return True
    return False


@pytest.mark.parametrize("shape", SHAPES.values(), ids=SHAPES)
def test_every_spot_is_seen(shape):
    plan = make_plan(settings_for(shape))
    xs, ys = zip(*plan.area)
    checked = 0
    for x in range(math.floor(min(xs)), math.ceil(max(xs)) + 1, 2):
        for y in range(math.floor(min(ys)), math.ceil(max(ys)) + 1, 2):
            if planner._is_inside((x, y), plan.area):
                assert is_seen((x, y), plan), f"missed {x}, {y}"
                checked += 1
    assert checked > 50
    for corner in plan.area:
        assert is_seen(corner, plan)


@pytest.mark.parametrize("shape", SHAPES.values(), ids=SHAPES)
def test_no_other_direction_needs_fewer_lines(shape):
    plan = make_plan(settings_for(shape))
    max_spacing = plan.strip_width_m * 0.8
    for degree in range(180):
        lines, _ = planner._survey_lines(plan.area, math.radians(degree), max_spacing)
        assert plan.line_count <= len(lines)


def test_long_area_is_flown_lengthwise():
    plan = make_plan(settings_for(SHAPES["rectangle"]))
    # 40 m wide, lines at most 9.6 m apart: 5 lines, each 150 m long.
    assert plan.line_count == 5
    for a, b in zip(plan.route[::2], plan.route[1::2]):
        assert math.dist(a, b) == pytest.approx(150, abs=0.01)


def test_spacing_comes_from_height_camera_and_overlap():
    assert ground_width(20, 62) == pytest.approx(24.03, abs=0.01)
    plan = make_plan(settings_for(SHAPES["rectangle"], height_m=20))
    assert plan.line_spacing_m <= 24.04 * 0.8


def test_flying_lower_needs_more_lines_and_time():
    high = make_plan(load_settings(EXAMPLE))
    low = make_plan(load_settings(EXAMPLE, height_m=10))
    assert low.height_m == 10
    assert low.line_count > high.line_count
    assert low.flight_time_s > high.flight_time_s


def test_distance_includes_the_way_there_and_back():
    # One line from (50, 5) to (100, 5): there 50.2 m, line 50 m, back 100.1 m.
    plan = make_plan(settings_for([(50, 0), (100, 0), (100, 10), (50, 10)], 20))
    assert plan.line_count == 1
    assert plan.distance_m == pytest.approx(50.25 + 50 + 100.12, abs=0.1)


def test_reports_leaving_the_area():
    inside = make_plan(settings_for(SHAPES["rectangle"]))
    assert inside.outside_m == pytest.approx(0, abs=0.01)
    assert make_plan(settings_for(SHAPES["U shape"])).outside_m > 5


# --- Mistakes in the settings ---


@pytest.mark.parametrize(
    ("corners", "reason"),
    [
        ([(0, 0), (50, 50), (50, 0), (0, 50)], "edges cross"),
        ([(0, 0), (50, 0), (50, 0), (0, 50)], "same place"),
        ([(0, 0), (50, 0), (100, 0.01)], "too small"),
        ([(0, 0), (50, 0), (0, 9000)], "km from takeoff"),
    ],
)
def test_bad_area_is_refused(corners, reason):
    with pytest.raises(SettingsError, match=reason):
        make_plan(settings_for(corners))


@pytest.mark.parametrize(
    ("old", "new", "reason"),
    [
        ("height_m = 20", "height_m = 0", "height_m must be"),
        ("height_m = 20", "height_m = 500", "height_m must be"),
        ("height_m = 20", 'height_m = "high"', "height_m must be"),
        ("height_m = 20", "height_m = nan", "height_m must be"),
        ("height_m = 20", "", "Missing setting: height_m"),
        ("height_m = 20", "height_m = 20\nhieght = 3", "Unknown setting: hieght"),
        ("overlap = 0.2", "overlap = 1", "overlap must be"),
        ("takeoff = [", "takeoff = [200, ", "takeoff must be"),
        ("speed_m_s = 5", "speed_m_s =", "not valid TOML"),
    ],
)
def test_bad_settings_give_a_clear_error(tmp_path, old, new, reason):
    text = EXAMPLE.read_text()
    assert old in text
    path = tmp_path / "bad.toml"
    path.write_text(text.replace(old, new, 1))
    with pytest.raises(SettingsError, match=reason):
        load_settings(path)


# --- Command and picture ---


def test_plan_command_prints_a_summary_and_saves_a_picture(tmp_path, capsys):
    picture = tmp_path / "new folder/plan.svg"
    arguments = ["plan", "--settings", str(EXAMPLE), "--height", "12"]
    assert main([*arguments, "--picture", str(picture)]) == 0
    printed = capsys.readouterr().out
    assert re.search(r"Height: +12 m", printed)
    assert re.search(r"Lines: +\d+", printed)
    assert re.search(r"Total distance: +\d+ m", printed)
    assert re.search(r"Flight time: +about \d+ min", printed)
    ElementTree.fromstring(picture.read_text())  # fails if it is not valid


def test_missing_settings_file_gives_an_error(capsys):
    assert main(["plan", "--settings", "nothing.toml"]) == 1
    assert "Cannot read" in capsys.readouterr().err


def test_picture_shows_every_line():
    plan = make_plan(load_settings(EXAMPLE))
    assert draw_plan(plan).count("url(#arrow)") == plan.line_count
