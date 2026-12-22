# SkySearch

A project to build a search drone that surveys an area and looks for people
with its camera.

**Status: early, simulator only.** The program plans a survey route, flies it
with a simulated drone, returns and lands. It cannot detect people yet and has
never flown a real drone.

![Planned and flown route in the simulator](docs/images/flight.svg)

## Fly in the simulator

Build the simulator once ([how to](docs/simulator.md)). Then, in one terminal:

```sh
./scripts/start_sim.sh
```

and in a second one:

```sh
uv run skysearch fly
```

The drone takes off, flies every line, returns and lands. The program then
prints a report (time, distance, battery, highest point, whether it stayed
inside the area, landing accuracy) and saves the picture above.

**Ctrl+C** during the flight makes the drone return and land; the program ends
after the landing. Closing the terminal or a normal `kill` does the same.

**Not handled yet:** if the program is killed by force or the computer stops,
the simulated drone stays in the air. Low battery, a lost link, a fence and
pilot takeover are the next step.

## Route planner

```sh
uv run skysearch plan                                     # 30 x 30 m field
uv run skysearch plan --settings config/large_area.toml   # larger example
uv run skysearch plan --height 6                          # try another height
```

This prints the number of lines, the distance and the estimated flight time,
and saves a picture to `output/plan.svg`.

- **Line spacing** comes from the height and the camera's field of view, with
  20% overlap. The camera angles are placeholders until the camera is known.
- **Direction:** the lines run the way that needs the fewest of them, so the
  drone turns as little as possible.
![Planned route over a small field](docs/images/small_field.svg)

- **Staying inside:** with `keep_inside = true` the whole planned route,
  including the way there and back, stays inside the area with a margin. If the
  camera then misses ground near the edges, the summary says how much and the
  picture shows it in red. This works only for areas without dents.
- **Past the edge:** with `keep_inside = false` lines go slightly outside the
  area so that slanted edges are covered, and cross any dents. The summary says
  how far outside the route goes.

![Planned route over the larger example area](docs/images/large_area.svg)

- **Assumptions:** flat ground, a camera pointing straight down with its wide
  side across the flight direction, and no wind. The time is an
  estimate; in the simulator the small field took 1 min 42 s instead of
  1 min 50 s.

## Safety lock

For now the program refuses to start the motors of anything except the
simulator. The rule is "no clear yes means no":

- Only `tcp:127.0.0.1:PORT` is allowed. USB, serial and other network
  addresses are refused before anything is opened.
- The drone must have the simulator-only setting `SIM_SPEEDUP`, and must not
  report a real board ID or USB hardware. No answer or an unclear answer
  counts as "no".
- The check runs when connecting and again before every arm command.

There is no option to turn it off. It protects against mistakes in this
program only: other software can still arm a real drone.

## Plan

1. Simulated survey flight with live telemetry in the browser
2. Person detection on a Mac, then on a Raspberry Pi Zero 2 W
3. Both together in the simulator
4. The real drone

## Setup

You need [uv](https://docs.astral.sh/uv/), which installs the right Python
version and packages.

```sh
uv sync
uv run pytest
```

To build and start the simulated drone, see [docs/simulator.md](docs/simulator.md).
