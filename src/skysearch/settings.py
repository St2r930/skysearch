"""Read and check the survey settings file."""

import math
import tomllib
from dataclasses import dataclass


class SettingsError(Exception):
    """The settings file has a mistake."""


# Allowed range for each number: (lowest, highest).
LIMITS = {
    "height_m": (2, 120),
    "speed_m_s": (0.5, 15),
    "field_of_view_deg": (10, 150),
    "overlap": (0, 0.8),
}


@dataclass(frozen=True)
class SurveySettings:
    area: tuple  # corners as (latitude, longitude)
    takeoff: tuple
    height_m: float
    speed_m_s: float
    field_of_view_deg: float
    overlap: float


def load_settings(path, height_m=None):
    """Read the file. `height_m`, if given, replaces the height in the file."""
    try:
        with open(path, "rb") as file:
            data = tomllib.load(file)
    except OSError as error:
        raise SettingsError(f"Cannot read {path}: {error.strerror}") from error
    except (tomllib.TOMLDecodeError, UnicodeDecodeError) as error:
        raise SettingsError(f"{path} is not valid TOML: {error}") from error

    camera = data.pop("camera", {})
    if not isinstance(camera, dict):
        raise SettingsError("camera must be a section: [camera]")
    if height_m is not None:
        data["height_m"] = height_m
    _check_names(data, {"area", "takeoff", "height_m", "speed_m_s"})
    _check_names(camera, {"field_of_view_deg", "overlap"})

    area = data["area"]
    if not isinstance(area, list) or len(area) < 3:
        raise SettingsError("area needs at least 3 corners")
    return SurveySettings(
        area=tuple(_position(corner, "area corner") for corner in area),
        takeoff=_position(data["takeoff"], "takeoff"),
        **{
            name: _number(name, value)
            for name, value in {**data, **camera}.items()
            if name in LIMITS
        },
    )


def _check_names(section, expected):
    """Catch missing settings and typos."""
    if missing := expected - section.keys():
        raise SettingsError(f"Missing setting: {', '.join(sorted(missing))}")
    if unknown := section.keys() - expected:
        raise SettingsError(f"Unknown setting: {', '.join(sorted(unknown))}")


def _is_number(value):
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def _number(name, value):
    low, high = LIMITS[name]
    if not _is_number(value) or not low <= value <= high:
        raise SettingsError(f"{name} must be from {low} to {high}, not {value!r}")
    return float(value)


def _position(value, name):
    if not isinstance(value, list) or len(value) != 2 or not all(map(_is_number, value)):
        raise SettingsError(f"{name} must be [latitude, longitude], not {value!r}")
    latitude, longitude = value
    if abs(latitude) > 85 or abs(longitude) > 180:
        raise SettingsError(f"{name} is not a usable place on Earth: {value!r}")
    return float(latitude), float(longitude)
