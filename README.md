# SkySearch

A project to build a search drone that surveys an area and looks for people
with its camera.

**Status: early.** The program connects to a simulated drone, shows its
position and battery level, and can start and stop its motors on the ground.
It can also plan a survey route. It cannot fly or detect anything yet.

![Planned route over an example area](docs/images/plan.svg)

## Route planner

```sh
uv run skysearch plan               # uses config/survey.toml
uv run skysearch plan --height 12   # try another height
```

This prints the number of lines, the distance and the estimated flight time,
and saves a picture to `output/plan.svg`.

- **Line spacing** comes from the height and the camera's field of view, with
  20% overlap. The field of view is a placeholder until the camera is known.
- **Direction:** the lines run the way that needs the fewest of them, so the
  drone turns as little as possible.
- **Past the edge:** lines go slightly outside the area so that slanted edges
  are covered. In areas with deep dents they also cross the dent. The summary
  says how far outside the route goes.
- **Assumptions:** flat ground, a camera pointing straight down with its wide
  side across the flight direction, and no wind. The time is an estimate that
  has not been compared with a flight yet.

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
