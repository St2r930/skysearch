# SkySearch

A project to build a search drone that surveys an area and looks for people
with its camera.

**Status: early setup.** The simulated drone starts and sends its position and
battery level. The project cannot fly or detect anything yet.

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
