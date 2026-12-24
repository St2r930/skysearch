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
    "edge_margin_m": (0, 50),
    "field_of_view_deg": (10, 150),
    "field_of_view_along_deg": (10, 150),
    "overlap": (0, 0.8),
    "low_percent": (1, 90),
    "critical_percent": (1, 90),
    "low_volts": (3, 60),
    "critical_volts": (3, 60),
    "distance_m": (1, 100),
    "above_m": (2.5, 50),  # flying home needs 2 m below the ceiling
}


@dataclass(frozen=True)
class SurveySettings:
    area: tuple  # corners as (latitude, longitude)
    takeoff: tuple
    height_m: float
    speed_m_s: float
    keep_inside: bool
    edge_margin_m: float  # only used with keep_inside
    field_of_view_deg: float  # across the flight direction
    field_of_view_along_deg: float
    overlap: float
    # Battery limits. Low: fly home. Critical: land on the spot.
    low_percent: float
    critical_percent: float
    low_volts: float
    critical_volts: float
    # The fence, which the drone guards itself.
    distance_m: float  # from the field to the fence
    above_m: float  # from the flying height to the ceiling


def load_settings(path, height_m=None, keep_inside=None):
    """Read the file. The other arguments, if given, replace values in it."""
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
    battery = data.pop("battery", {})
    if not isinstance(battery, dict):
        raise SettingsError("battery must be a section: [battery]")
    fence = data.pop("fence", {})
    if not isinstance(fence, dict):
        raise SettingsError("fence must be a section: [fence]")
    if height_m is not None:
        data["height_m"] = height_m
    if keep_inside is not None:
        data["keep_inside"] = keep_inside
    _check_names(data, {"area", "takeoff", "height_m", "speed_m_s",
                        "keep_inside", "edge_margin_m"})
    _check_names(camera, {"field_of_view_deg", "field_of_view_along_deg", "overlap"})
    _check_names(battery, {"low_percent", "critical_percent", "low_volts", "critical_volts"})
    _check_names(fence, {"distance_m", "above_m"})

    area = data["area"]
    if not isinstance(area, list) or len(area) < 3:
        raise SettingsError("area needs at least 3 corners")
    if not isinstance(data["keep_inside"], bool):
        raise SettingsError("keep_inside must be true or false")
    numbers = {
        name: _number(name, value)
        for name, value in {**data, **camera, **battery, **fence}.items()
        if name in LIMITS
    }
    for kind in ("percent", "volts"):
        if numbers[f"critical_{kind}"] >= numbers[f"low_{kind}"]:
            raise SettingsError(f"critical_{kind} must be below low_{kind}")
    return SurveySettings(
        keep_inside=data["keep_inside"],
        area=tuple(_position(corner, "area corner") for corner in area),
        takeoff=_position(data["takeoff"], "takeoff"),
        **numbers,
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
