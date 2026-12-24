# Route planner

```sh
uv run skysearch plan                                     # 30 x 30 m field
uv run skysearch plan --settings config/large_area.toml   # larger example
uv run skysearch plan --height 6                          # try another height
```

This prints the number of lines, the distance and the estimated flight time,
and saves a picture to `output/plan.svg`.

![Planned route over a small field](images/small_field.svg)

- **Line spacing** comes from the height and the camera's field of view, with
  20% overlap. The camera angles are placeholders until the camera is known.
- **Direction:** the lines run the way that needs the fewest of them, so the
  drone turns as little as possible.
- **Staying inside:** with `keep_inside = true` the whole planned route,
  including the way there and back, stays inside the area with a margin. If the
  camera then misses ground near the edges, the summary says how much and the
  picture shows it in red. This works only for areas without dents.
- **Past the edge:** with `keep_inside = false` lines go slightly outside the
  area so that slanted edges are covered, and cross any dents. The summary says
  how far outside the route goes.

- **Assumptions:** flat ground, a camera pointing straight down with its wide
  side across the flight direction, and no wind. The time is an
  estimate; in the simulator the small field took 1 min 42 s instead of
  1 min 50 s.

The larger example area:

![Planned route over the larger example area](images/large_area.svg)
