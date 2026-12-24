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
from skysearch.planner import gap_to_edge, ground_width, make_plan
from skysearch.settings import SettingsError, SurveySettings, load_settings

CONFIG = Path(__file__).parent.parent / "config"
EXAMPLE = CONFIG / "large_area.toml"
SMALL_FIELD = CONFIG / "small_field.toml"
TAKEOFF = (-35.363261, 149.165230)


def settings_for(corners_m, height_m=10.0, keep_inside=False, margin=0.0):
    """Settings for an area given in metres east and north of takeoff."""
    area = tuple(planner.to_position(corner, TAKEOFF) for corner in corners_m)
    return SurveySettings(
        area, TAKEOFF, height_m, 5.0, keep_inside, margin, 62.0, 48.0, 0.2,
        20.0, 10.0, 10.8, 10.2, 3.0, 3.0,
    )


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
            if planner.is_inside((x, y), plan.area):
                assert is_seen((x, y), plan), f"missed {x}, {y}"
                checked += 1
    assert checked > 50
    for corner in plan.area:
        assert is_seen(corner, plan)
    assert plan.unseen == ()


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


# --- Staying inside the area ---


def smallest_gap_to_edge(plan):
    """Check the whole flight, with the way there and back, every 0.2 m."""
    points = [(0, 0), *plan.route, (0, 0)]
    gaps = []
    for a, b in zip(points, points[1:]):
        steps = math.ceil(math.dist(a, b) / 0.2)
        for i in range(steps + 1):
            p = tuple(u + (v - u) * i / steps for u, v in zip(a, b))
            assert planner.is_inside(p, plan.area)
            gaps.append(
                min(planner._distance_to_segment(p, *e) for e in planner._edges(plan.area))
            )
    return min(gaps)


def test_small_field_stays_inside_and_sees_everything():
    settings = load_settings(SMALL_FIELD)
    assert (settings.height_m, settings.speed_m_s) == (8, 2.5)
    plan = make_plan(settings)
    xs, ys = zip(*plan.area)
    assert max(xs) - min(xs) == pytest.approx(30, abs=0.1)
    assert max(ys) - min(ys) == pytest.approx(30, abs=0.1)
    assert smallest_gap_to_edge(plan) >= 2 - 0.01
    assert plan.unseen == ()


@pytest.mark.parametrize("seed", range(20))
@pytest.mark.parametrize("height", [3, 8, 20])
def test_random_areas_without_dents_stay_inside(seed, height):
    rng = random.Random(seed)
    count = rng.randint(3, 8)
    # Points on a stretched circle around takeoff never make a dent.
    corners = [
        (50 * math.cos(a), 25 * math.sin(a))
        for i in range(count)
        for a in [2 * math.pi * (i + rng.uniform(-0.2, 0.2)) / count]
    ]
    if seed % 2:
        corners.reverse()  # both directions around the edge must work
    plan = make_plan(settings_for(corners, height, keep_inside=True, margin=2))
    assert smallest_gap_to_edge(plan) >= 2 - 0.01


def test_reports_ground_that_is_not_seen():
    # 3 m high sees only 1.3 m ahead, but the lines stop 5 m before the edge.
    field = [(-10, -10), (30, -10), (30, 30), (-10, 30)]
    plan = make_plan(settings_for(field, 3, keep_inside=True, margin=5))
    # Seen: 32.67 m along the lines and 30 to 33.6 m across them, of 40 x 40 m.
    assert 100 * (1 - 32.67 * 33.7 / 1600) < plan.unseen_percent
    assert plan.unseen_percent < 100 * (1 - 32.67 * 30 / 1600) + 1
    assert draw_plan(plan).count('class="unseen"') == len(plan.unseen)


@pytest.mark.parametrize(
    ("corners", "margin", "reason"),
    [
        ([(-9, -9), (60, -9), (60, 9), (9, 9), (9, 60), (-9, 60)], 2, "without dents"),
        ([(5, 5), (50, 5), (50, 50), (5, 50)], 0, "takeoff must be inside"),
        ([(-1, -1), (50, -1), (50, 50), (-1, 50)], 2, "at least 2 m"),
        ([(-5, -5), (5, -5), (5, 5), (-5, 5)], 6, "too small|takeoff"),
    ],
)
def test_impossible_keep_inside_is_refused(corners, margin, reason):
    with pytest.raises(SettingsError, match=reason):
        make_plan(settings_for(corners, keep_inside=True, margin=margin))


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
        ("keep_inside = false", "keep_inside = 1", "keep_inside must be"),
        ("takeoff = [", "takeoff = [200, ", "takeoff must be"),
        ("speed_m_s = 5", "speed_m_s =", "not valid TOML"),
        ("low_percent = 20", "low_percent = 0", "low_percent must be"),
        ("low_percent = 20", "", "Missing setting: low_percent"),
        ("critical_percent = 10", "critical_percent = 20", "critical_percent must be below"),
        ("critical_volts = 10.2", "critical_volts = 11", "critical_volts must be below"),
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


def test_plan_command_says_if_ground_is_not_seen(tmp_path, capsys):
    arguments = ["plan", "--picture", str(tmp_path / "plan.svg"), "--settings"]
    assert main([*arguments, str(SMALL_FIELD)]) == 0
    assert "sees the whole area" in capsys.readouterr().out
    assert main([*arguments, str(SMALL_FIELD), "--height", "2"]) == 0
    assert "NOT SEEN" in capsys.readouterr().out


def test_missing_settings_file_gives_an_error(capsys):
    assert main(["plan", "--settings", "nothing.toml"]) == 1
    assert "Cannot read" in capsys.readouterr().err


def test_picture_shows_every_line():
    plan = make_plan(load_settings(EXAMPLE))
    assert draw_plan(plan).count("url(#arrow)") == plan.line_count


@pytest.mark.parametrize("name", ["small_field", "large_area"])
def test_fence_keeps_its_distance_and_never_cuts_the_way_home(name):
    settings = load_settings(CONFIG / f"{name}.toml")
    plan = make_plan(settings)
    places = [*plan.area, *plan.route, (0, 0)]
    gaps = [gap_to_edge(p, plan.fence) for p in places]
    assert settings.distance_m - 0.01 <= min(gaps) < settings.distance_m * 1.05
    for x, y in places:
        for part in range(1, 10):
            home = (x * part / 10, y * part / 10)
            assert gap_to_edge(home, plan.fence) >= settings.distance_m - 0.01
    assert plan.ceiling_m == settings.height_m + 3
