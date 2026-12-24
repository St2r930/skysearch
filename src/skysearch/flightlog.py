"""Everything that happened in one flight, for the browser page and the report."""

import json
import threading
import uuid
from pathlib import Path

from skysearch.planner import ground_width, to_metres
from skysearch.settings import SettingsError


class FlightLog:
    """Written by the flight, read by the web server at the same time."""

    def __init__(self, plan, settings):
        self._plan = plan
        self._settings = settings
        self._lock = threading.Lock()
        self._path = []
        self._events = []
        self._finished = False
        self._id = uuid.uuid4().hex

    @property
    def path(self):
        with self._lock:
            return list(self._path)

    def add(self, telemetry):
        """Keep one position. Called for every position the drone sends."""
        with self._lock:
            if not self._finished:
                self._path.append(telemetry)

    def event(self, text, line=None, problem=None):
        """Say in simple words what the drone is doing from now on.

        problem: what went wrong. The page keeps showing it.
        """
        with self._lock:
            clock = self._path[-1].clock_s if self._path else 0
            self._events.append({
                "t": clock, "text": text, "line": line, "problem": problem,
            })

    def finish(self):
        with self._lock:
            self._finished = True

    def snapshot(self, start=0):
        """Data for the page. `start` skips positions that it already has."""
        plan, settings = self._plan, self._settings
        with self._lock:
            path = self._path[start:]
            events = list(self._events)
            finished = self._finished
        return {
            "id": self._id,
            "finished": finished,
            "area": plan.area,
            "fence": plan.fence,
            "ceiling_m": plan.ceiling_m,
            "route": plan.route,
            "line_count": plan.line_count,
            "height_m": plan.height_m,
            # Ground seen for every metre of height: across and along the flight.
            "view_across": ground_width(1, settings.field_of_view_deg),
            "view_along": ground_width(1, settings.field_of_view_along_deg),
            "cell_m": plan.unseen_square_m,
            "events": events,
            "start": start,
            "samples": [self._sample(t) for t in path],
        }

    def _sample(self, t):
        x, y = to_metres((t.latitude, t.longitude), self._settings.takeoff)
        return {
            "t": t.clock_s, "x": round(x, 3), "y": round(y, 3),
            "height": t.height_m, "heading": t.heading_deg, "speed": t.speed_m_s,
            "battery": t.battery_percent, "armed": t.armed,
            "pilot": t.pilot_has_control,
            "pilot_warning": t.pilot_warning,
            "motors_warning": t.motors_warning,
            "fence_on": t.fence_on,
            "trusted": t.position_problem is None,
            "true": self._true_position(t),
        }

    def _true_position(self, t):
        """Only the simulator knows this. None: not known."""
        if t.true_position is None:
            return None
        return [round(v, 3) for v in to_metres(t.true_position, self._settings.takeoff)]

    def save(self, path):
        path = Path(path)
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(self.snapshot()), encoding="utf-8")
        except OSError as error:
            raise SettingsError(f"Cannot save the flight: {error}") from error
