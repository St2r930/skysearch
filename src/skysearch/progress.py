"""Is the drone still getting closer to where it should go?"""

# On the drone's clock. In three healthy simulator flights, one of them in
# 10 m/s wind, the longest times were 3.75 s in the takeoff and 1.75 s after it.
STUCK_AFTER_S = 10.0
ARRIVED_WITHIN_M = 1.0  # of a point
HEIGHT_WITHIN_M = 0.5  # of the takeoff height
CLOSER_BY_M = 0.5  # smaller changes may be only wind or GPS noise


class Progress:
    def __init__(self):
        self._goal = None
        self._best_m = None  # the closest it has been
        self._since = None  # when that was

    def is_stuck(self, goal, distance_m, clock_s, limit_s=STUCK_AFTER_S):
        """Ask again and again. `goal` is anything that names the target."""
        if goal != self._goal or self._since is None:
            self._goal, self._best_m, self._since = goal, distance_m, clock_s
        elif distance_m <= self._best_m - CLOSER_BY_M:
            self._best_m, self._since = distance_m, clock_s
        return clock_s - self._since >= limit_s
