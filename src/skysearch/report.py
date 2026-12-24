"""Compare the real flight with the plan."""

import math
from dataclasses import dataclass
from itertools import pairwise

from skysearch.planner import gap_to_edge, to_metres

LINK_GAP_S = 3  # a longer pause between two positions means a lost link
GPS_NOISE_M = 0.2  # smaller movements are not counted as distance


@dataclass(frozen=True)
class Report:
    text: str
    caption: str
    path: tuple  # the real path in metres from the planned takeoff point
    distance_m: float
    time_s: float
    highest_m: float
    smallest_gap_m: float  # to the area's edge; negative means outside
    landing_error_m: float


def make_report(plan, settings, flight):
    # Before the motors start and after they stop, nothing moves.
    records = [t for t in flight.path if t.armed]
    if len(records) < 2:
        text = "No flight was recorded."
        return Report(text, text, (), 0, 0, 0, 0, 0)
    first, last = records[0], records[-1]
    path = tuple(to_metres((t.latitude, t.longitude), settings.takeoff) for t in records)
    distance = _distance(path)
    time_s = last.clock_s - first.clock_s
    highest = max(t.height_m for t in records)
    gap = min(gap_to_edge(p, plan.area) for p in path)
    landing_error = math.dist(path[0], path[-1])

    if flight.problem:
        result = f"NOT FINISHED ({flight.problem})"
    else:
        result = "finished"
    landed = f"{landing_error:.2f} m from the takeoff point"
    if any(t.position_problem for t in records) or not flight.path[-1].position_good:
        # The drone's own position is wrong, so nothing can be said from it.
        inside = landed = "NOT KNOWN, the position could not be trusted"
    elif any(b.clock_s - a.clock_s > LINK_GAP_S for a, b in pairwise(records)):
        inside = "NOT KNOWN, the link was lost for a while"
    elif gap >= 0:
        inside = f"yes, never closer than {gap:.1f} m to the edge"
    else:
        inside = f"NO, up to {-gap:.1f} m outside"
    text = "\n".join([
        "FLIGHT REPORT",
        f"Survey:          {result}, {flight.lines_flown} of {plan.line_count} lines",
        f"Time:            planned {_clock(plan.flight_time_s)}, real {_clock(time_s)}",
        f"Distance:        planned {plan.distance_m:.0f} m, real {distance:.0f} m",
        f"Battery used:    {_battery(first, last)}",
        f"Highest point:   {highest:.1f} m (planned {plan.height_m:g} m)",
        f"Stayed inside:   {inside}",
        f"Landed:          {landed}",
    ])
    caption = f"{highest:.1f} m highest · {distance:.0f} m · {time_s / 60:.1f} min"
    if flight.problem:
        caption += " · not finished"
    return Report(text, caption, path, distance, time_s, highest, gap, landing_error)


def _distance(path):
    total, previous = 0.0, path[0]
    for point in path:
        step = math.dist(previous, point)
        if step >= GPS_NOISE_M:
            total += step
            previous = point
    return total


def _battery(first, last):
    if None in (first.battery_percent, last.battery_percent):
        return "not known"
    text = f"{first.battery_percent - last.battery_percent}%"
    if None not in (first.battery_used_mah, last.battery_used_mah):
        text += f" ({last.battery_used_mah - first.battery_used_mah} mAh)"
    return f"{text}, {last.battery_percent}% left"


def _clock(seconds):
    minutes, seconds = divmod(round(seconds), 60)
    return f"{minutes} min {seconds:02d} s"
