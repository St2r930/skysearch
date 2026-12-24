"""Is the drone still getting closer to where it should go?"""

from collections import deque

# On the drone's clock. In three healthy simulator flights, one of them in
# 10 m/s wind, the longest times were 3.75 s in the takeoff and 1.75 s after it.
STUCK_AFTER_S = 10.0
ARRIVED_WITHIN_M = 1.0  # of a point
HEIGHT_WITHIN_M = 0.5  # of the takeoff height
ABOVE_HOME_M = 3.0
# Flying home may be slow. In 10.25 m/s wind the simulated drone was first pushed
# back and then came home at 0.1 m/s. So compare with a moment ago, not with the
# closest place, and give it more time.
COMPARE_WITH_S = 10.0  # ago
NO_WAY_HOME_AFTER_S = 20.0
BLOWN_AWAY_M = 10.0  # braking needs up to 6.5 m, so this is not braking
START_LANDING_AFTER_S = 120.0  # above home; in very strong wind it took 50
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


class WayHome:
    """Is the drone really coming home, or only trying to?

    Slow is fine, as long as it gets closer.
    """

    def __init__(self, earlier=0):
        # A viewer looks a little earlier, to know the reason before the landing.
        self._earlier = earlier  # seconds, and also metres
        self._above_home = Progress()
        self._closest_m = None
        self._recent = deque()  # (when, how far) for the last 10 seconds
        self._closer_at = None  # when it was last getting closer

    def is_impossible(self, distance_m, still_to_climb_m, clock_s):
        """Ask again and again while the drone flies home."""
        if self._closest_m is None or distance_m < self._closest_m:
            self._closest_m = distance_m
        if distance_m < ABOVE_HOME_M:
            limit = START_LANDING_AFTER_S - self._earlier
            return self._above_home.is_stuck("landing", 0, clock_s, limit)
        if distance_m - self._closest_m >= BLOWN_AWAY_M - self._earlier:
            return True
        # Before it flies home it climbs, and that is progress too.
        left = distance_m + max(0, still_to_climb_m)
        self._recent.append((clock_s, left))
        while self._recent[0][0] < clock_s - COMPARE_WITH_S:
            self._recent.popleft()
        if self._closer_at is None or left <= self._recent[0][1] - CLOSER_BY_M:
            self._closer_at = clock_s
        return clock_s - self._closer_at >= NO_WAY_HOME_AFTER_S - self._earlier
