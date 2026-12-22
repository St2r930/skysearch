# SkySearch

A project to build a search drone that surveys an area and looks for people
with its camera.

**Status: early.** The program connects to a simulated drone, shows its
position and battery level, and can start and stop its motors on the ground.
It cannot fly or detect anything yet.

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
