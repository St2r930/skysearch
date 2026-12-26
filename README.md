# SkySearch

[![Tests](https://github.com/St2r930/skysearch/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/St2r930/skysearch/actions/workflows/tests.yml)
*The badge covers only the tests that need no simulator.*

A project to build a search drone that surveys an area and looks for people
with its camera.

**Status: early, simulator only.** The program plans a survey route, flies it
with a simulated drone, returns and lands. It cannot detect people yet and has
never flown a real drone. I am also [building the real drone](#building-the-real-drone).

![Live map during a simulated flight](docs/images/live_map.png)

## Building the real drone

> **Real drone, but not flown by SkySearch.** These pictures show the drone that
> I built and flew myself. The search program has only flown in the simulator.

<table>
  <tr>
    <td width="50%"><img src="docs/images/build/soldering.gif" width="100%" alt="Close-up of a soldering iron next to the flight controller"><br><b>1. Soldering</b> the wires next to the flight controller</td>
    <td width="50%"><img src="docs/images/build/joints.jpg" width="100%" alt="The flight controller with a row of solder joints on its right side"><br><b>2. The solder joints</b> along the edge of the board</td>
  </tr>
  <tr>
    <td><img src="docs/images/build/workbench.jpg" width="100%" alt="The drone frame with motors and flight controller on a workbench"><br><b>3. On the workbench:</b> frame, motors and electronics, no propellers yet</td>
    <td><img src="docs/images/build/motor_test.gif" width="100%" alt="One motor starts to spin on the workbench"><br><b>4. Motor test</b> without propellers: one motor starts to spin</td>
  </tr>
  <tr>
    <td colspan="2" align="center"><img src="docs/images/build/flight.gif" width="70%" alt="The real drone takes off from a tree stump and flies"><br><b>5. In the air,</b> flown by me. The background is blurred for privacy</td>
  </tr>
</table>

## What it can do

- **Plans the route:** straight lines over the field, spaced to fit the camera's
  view ([how](docs/planner.md)).
- **Flies by itself:** it takes off, flies every line, returns and lands.
- **Shows the flight live** on a map in the browser, with a replay afterwards.
- **Reacts to failures,** such as a lost link, a low battery or lost GPS.
- **Lets the pilot take over** with the radio at any moment.

## When something goes wrong

![Simulator: the link is cut, the drone flies home and lands](docs/images/lost_link.gif)

*The radio link is cut, so the drone flies home and lands. 6 times faster than real time.*

| Problem | What the drone does |
| --- | --- |
| Radio link lost | Flies home and lands |
| Our program crashed or was killed | Flies home and lands |
| Low battery | Flies home and lands |
| Battery almost empty | Lands where it is |
| GPS lost, or its position jumps | Lands where it is |
| Crosses the fence around the field | Flies home and lands |
| Stuck on the way to a point | Flies home and lands |
| Can't fly home, for example in strong wind | Lands where it is |
| The pilot takes over | Does what the pilot wants |

**Tested only in the simulator, and there are known limits,** for example no
start above 5 m/s wind. All details, tests and limits: [docs/safety.md](docs/safety.md).

## Try it

You need [uv](https://docs.astral.sh/uv/), which installs the right Python
version and packages. Get the project and plan a route:

```sh
git clone https://github.com/St2r930/skysearch.git
cd skysearch
uv sync
uv run skysearch plan
```

To fly, [build the simulator](docs/simulator.md) once. That takes 5 minutes or more
and 2 GB, and is tested only on an Apple Silicon Mac. Then start it in one terminal:

```sh
./scripts/start_sim.sh
```

and fly in a second one. The live map opens in the browser, and
the flight takes about 3 minutes:

```sh
uv run skysearch fly
```

Or cut the radio link on purpose and watch what happens. This needs only one terminal:

```sh
uv run skysearch demo link
```

## Plan

1. Simulated survey flight with live telemetry in the browser
2. Person detection on a Mac, then on a Raspberry Pi Zero 2 W
3. Both together in the simulator
4. The real drone

**Safety lock:** for now the program refuses to start the motors of anything
except the simulator ([details](docs/safety.md#safety-lock)).

[Known limits and ideas](docs/limits.md) · [MIT License](LICENSE)
