"""Turn an area into a lawnmower route.

All maths here is in metres on a flat local map: x is east and y is north of
the takeoff point. That is accurate enough for areas up to a few kilometres.
"""

import math
from dataclasses import dataclass

from skysearch.settings import SettingsError

EARTH_RADIUS_M = 6_371_000
MAX_DISTANCE_M = 3_000  # further away is almost certainly a typing mistake

# ArduCopter 4.7 default speeds, used only to estimate the flight time.
ACCELERATION = 2.5
CLIMB_SPEED = 2.5
DESCENT_SPEED = 1.5
LANDING_SPEED = 0.5  # for the last LANDING_HEIGHT_M metres
LANDING_HEIGHT_M = 10
RETURN_PAUSE_S = 5
FENCE_ROUNDING = 16  # corners of the "circle" around each corner of the field
PAUSE_PER_WAYPOINT_S = 2  # rough guess: settling down at each point


@dataclass(frozen=True)
class Plan:
    waypoints: tuple  # (latitude, longitude), in flying order
    route: tuple  # the same points in metres
    area: tuple  # corners in metres
    height_m: float
    strip_width_m: float  # ground width that the camera sees
    line_spacing_m: float
    line_count: int
    distance_m: float  # including the way there and back
    flight_time_s: float
    outside_m: float  # how far the lines go beyond the area's edge
    unseen: tuple  # centres of small squares of ground the camera never sees
    unseen_percent: float
    unseen_square_m: float  # side of those small squares
    view_along_m: float  # ground length that the camera sees
    fence: tuple  # corners in metres
    ceiling_m: float  # the highest allowed height


def ground_width(height_m, field_of_view_deg):
    """Width of the ground strip that the camera sees from this height."""
    return 2 * height_m * math.tan(math.radians(field_of_view_deg) / 2)


def make_plan(settings):
    area = [to_metres(corner, settings.takeoff) for corner in settings.area]
    _check_area(area)
    strip = ground_width(settings.height_m, settings.field_of_view_deg)
    view_along = ground_width(settings.height_m, settings.field_of_view_along_deg)
    max_spacing = strip * (1 - settings.overlap)
    inner = _inner_area(area, settings.edge_margin_m) if settings.keep_inside else None

    # The best direction is always along a line between two corners: that is
    # where the area is narrowest. Fewest lines wins, then the shortest route.
    routes = []
    for i, a in enumerate(area):
        for b in area[i + 1:]:
            angle = math.atan2(b[1] - a[1], b[0] - a[0])
            lines, spacing = _survey_lines(area, angle, max_spacing, inner)
            routes += [(route, spacing) for route in _flying_orders(lines)]
    route, spacing = min(
        routes, key=lambda r: (len(r[0]), round(_round_trip(r[0]), 3))
    )

    unseen, unseen_percent, square = _find_unseen(area, route, strip, view_along)
    return Plan(
        waypoints=tuple(to_position(p, settings.takeoff) for p in route),
        route=tuple(route),
        area=tuple(area),
        height_m=settings.height_m,
        strip_width_m=strip,
        line_spacing_m=spacing,
        line_count=len(route) // 2,
        distance_m=_round_trip(route),
        flight_time_s=_flight_time(route, settings.height_m, settings.speed_m_s),
        outside_m=_distance_outside(route, area),
        unseen=tuple(unseen),
        unseen_percent=unseen_percent,
        unseen_square_m=square,
        view_along_m=view_along,
        fence=_make_fence([*area, *route, (0, 0)], settings.distance_m),
        ceiling_m=settings.height_m + settings.above_m,
    )


def _make_fence(points, distance):
    """A wall around all points, at least `distance` away from each.

    It has no dents, so the straight way home never crosses it.
    """
    step = 2 * math.pi / FENCE_ROUNDING
    radius = distance / math.cos(step / 2)  # so that its flat sides are far enough
    around = sorted({
        (x + radius * math.cos((i + 0.5) * step), y + radius * math.sin((i + 0.5) * step))
        for x, y in points for i in range(FENCE_ROUNDING)
    })

    def half(points):
        chain = []
        for p in points:
            while len(chain) > 1 and _side(chain[-2], chain[-1], p) <= 1e-6:
                chain.pop()
            chain.append(p)
        return chain[:-1]

    return tuple(half(around) + half(around[::-1]))


def _survey_lines(area, angle, max_spacing, inner=None):
    """Cut the area into equal strips and put one flight line in each.

    With `inner`, lines are shortened (and moved, if needed) to stay in it.
    """
    turned = [_rotate(p, -angle) for p in area]  # now the lines are horizontal
    bottom = min(y for _, y in turned)
    width = max(y for _, y in turned) - bottom
    count = max(1, math.ceil(width / max_spacing - 1e-9))
    spacing = width / count
    lines = []
    for i in range(count):
        low = bottom + i * spacing
        middle = low + spacing / 2
        if inner is None:
            left, right = _extent(turned, low, low + spacing)
        else:
            turned_inner = [_rotate(p, -angle) for p in inner]
            middle = _move_into(middle, [y for _, y in turned_inner])
            left, right = _extent(turned_inner, middle, middle)
        lines.append((_rotate((left, middle), angle), _rotate((right, middle), angle)))
    return lines, spacing


def _move_into(value, values):
    """The nearest value that is safely between the smallest and largest."""
    low, high = min(values), max(values)
    gap = min(0.1, (high - low) / 2)
    return max(low + gap, min(high - gap, value))


def _inner_area(area, margin):
    """The part of the area that is at least `margin` from every edge.

    Only for areas without dents. Then every straight line between two points
    inside also stays inside, including the way home from any point.
    """
    if sum(a[0] * b[1] - b[0] * a[1] for a, b in _edges(area)) < 0:
        area = area[::-1]  # make the corners run counter-clockwise
    corners = zip(area, [*area[1:], *area[:1]], [*area[2:], *area[:2]])
    if any(_side(a, b, c) < -1e-6 * math.dist(a, b) for a, b, c in corners):
        raise SettingsError(
            "keep_inside needs an area without dents. "
            "Split the area into simpler parts, or set keep_inside = false."
        )
    inner = area
    for a, b in _edges(area):
        # Cut off everything closer than `margin` to this edge.
        def depth(p, a=a, b=b):
            return _side(a, b, p) / math.dist(a, b) - margin

        kept = []
        for p, q in _edges(inner):
            dp, dq = depth(p), depth(q)
            if dp >= 0:
                kept.append(p)
            if dp * dq < 0:
                t = dp / (dp - dq)
                kept.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
        inner = kept
        if not inner:
            raise SettingsError("The area is too small for this edge_margin_m")
        if depth((0, 0)) < 0:
            raise SettingsError(
                "With keep_inside, takeoff must be inside the area and at least "
                f"{margin:g} m from its edge."
            )
    return inner


def _find_unseen(area, route, strip, view_along):
    """Divide the area into small squares and find those no line sees.

    Returns their centres, their share of the area, and the square size.
    """
    xs, ys = zip(*area)
    square = max(0.5, math.sqrt((max(xs) - min(xs)) * (max(ys) - min(ys)) / 10_000))
    lines = list(zip(route[::2], route[1::2]))
    total, unseen = 0, []
    for column in range(math.ceil((max(xs) - min(xs)) / square)):
        for row in range(math.ceil((max(ys) - min(ys)) / square)):
            p = (min(xs) + (column + 0.5) * square, min(ys) + (row + 0.5) * square)
            if is_inside(p, area):
                total += 1
                if not any(_sees(a, b, p, strip, view_along) for a, b in lines):
                    unseen.append(p)
    return unseen, 100 * len(unseen) / total, square


def _sees(a, b, p, strip, view_along):
    """Does the camera see p while flying from a to b?"""
    length = math.dist(a, b)
    along = ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / length
    across = abs(_side(a, b, p)) / length
    return (
        across <= strip / 2 + 1e-6
        and -view_along / 2 - 1e-6 <= along <= length + view_along / 2 + 1e-6
    )


def _extent(area, low, high):
    """Leftmost and rightmost x of the area between two heights y.

    Looking at the whole strip, not just its middle, keeps slanted edges
    from being missed.
    """
    xs = [x for x, y in area if low - 1e-6 <= y <= high + 1e-6]
    for (x1, y1), (x2, y2) in _edges(area):
        for level in (low, high):
            if min(y1, y2) < level < max(y1, y2):
                xs.append(x1 + (x2 - x1) * (level - y1) / (y2 - y1))
    return min(xs), max(xs)


def _flying_orders(lines):
    """The four ways to fly the lines: from either side, starting left or right."""
    for ordered in (lines, lines[::-1]):
        for first in (0, 1):
            route = []
            for i, line in enumerate(ordered):
                route += line if (i + first) % 2 == 0 else line[::-1]
            yield route


def _round_trip(route):
    points = [(0, 0), *route, (0, 0)]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def _flight_time(route, height_m, speed):
    points = [(0, 0), *route, (0, 0)]
    travel = sum(
        _leg_time(math.dist(a, b), speed) for a, b in zip(points, points[1:])
    )
    slow_part = min(height_m, LANDING_HEIGHT_M)
    return (
        height_m / CLIMB_SPEED
        + travel
        + len(route) * PAUSE_PER_WAYPOINT_S
        + RETURN_PAUSE_S
        + (height_m - slow_part) / DESCENT_SPEED
        + slow_part / LANDING_SPEED
    )


def _leg_time(distance, speed):
    """Speed up, fly, slow down to a stop."""
    if distance < speed**2 / ACCELERATION:  # too short to reach full speed
        return 2 * math.sqrt(distance / ACCELERATION)
    return distance / speed + speed / ACCELERATION


# --- Geometry helpers ---


def to_metres(position, origin):
    north = math.radians(position[0] - origin[0]) * EARTH_RADIUS_M
    east_degrees = (position[1] - origin[1] + 180) % 360 - 180
    east = math.radians(east_degrees) * EARTH_RADIUS_M
    return east * math.cos(math.radians(origin[0])), north


def to_position(point, origin):
    x, y = point
    latitude = origin[0] + math.degrees(y / EARTH_RADIUS_M)
    shrink = math.cos(math.radians(origin[0]))
    longitude = origin[1] + math.degrees(x / (EARTH_RADIUS_M * shrink))
    return latitude, (longitude + 180) % 360 - 180


def _rotate(point, angle):
    x, y = point
    c, s = math.cos(angle), math.sin(angle)
    return x * c - y * s, x * s + y * c


def _edges(area):
    return zip(area, [*area[1:], area[0]])


def _side(a, b, p):
    """Positive if p is left of the line from a to b, negative if right."""
    return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])


def _distance_to_segment(p, a, b):
    length_squared = math.dist(a, b) ** 2
    along = (p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])
    t = max(0, min(1, along / length_squared))
    return math.dist(p, (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))


def is_inside(p, area):
    inside = False
    for (x1, y1), (x2, y2) in _edges(area):
        if (y1 > p[1]) != (y2 > p[1]):
            if p[0] < x1 + (x2 - x1) * (p[1] - y1) / (y2 - y1):
                inside = not inside
    return inside


def gap_to_edge(p, area):
    """Distance to the nearest edge: positive inside the area, negative outside."""
    gap = min(_distance_to_segment(p, *edge) for edge in _edges(area))
    return gap if is_inside(p, area) else -gap


def _distance_outside(route, area):
    """Check the route about every metre: how far outside does it get?"""
    furthest = 0.0
    for a, b in zip(route, route[1:]):
        steps = max(1, math.ceil(math.dist(a, b)))
        for i in range(steps + 1):
            p = tuple(u + (v - u) * i / steps for u, v in zip(a, b))
            furthest = max(furthest, -gap_to_edge(p, area))
    return furthest


def _check_area(area):
    if any(math.hypot(*corner) > MAX_DISTANCE_M for corner in area):
        raise SettingsError(
            f"An area corner is more than {MAX_DISTANCE_M / 1000:g} km from takeoff. "
            "Check the coordinates."
        )
    edges = list(_edges(area))
    if any(math.dist(a, b) < 0.5 for a, b in edges):
        raise SettingsError("Two neighbouring area corners are in the same place")
    for i, (a, b) in enumerate(edges):
        for j in range(i + 2, len(edges)):
            if i == 0 and j == len(edges) - 1:
                continue  # these two edges share a corner
            c, d = edges[j]
            touching = min(
                _distance_to_segment(a, c, d), _distance_to_segment(b, c, d),
                _distance_to_segment(c, a, b), _distance_to_segment(d, a, b),
            ) < 0.01
            crossing = (
                _side(a, b, c) * _side(a, b, d) < 0
                and _side(c, d, a) * _side(c, d, b) < 0
            )
            if touching or crossing:
                raise SettingsError(
                    "The area's edges cross. List the corners in order around the edge."
                )
    size = abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in edges)) / 2
    if size < 10:
        raise SettingsError("The area is too small: less than 10 square metres")
