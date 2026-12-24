# SkySearch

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
inside the area, landing accuracy) and saves a picture of the planned and the
real path to `output/flight.svg`:

![Planned and flown route in the simulator](docs/images/flight.svg)

### Live map and replay

The live map opens in the browser when the flight starts. It shows the field,
the planned lines, the drone and its path, the ground the camera has already
seen, and what the drone is doing. When the flight is over, a replay button
appears. To watch the last flight again later:

```sh
uv run skysearch replay
```

- The page is view only. It cannot send anything to the drone.
- Only this computer can open it, and it needs no internet connection.
- "Seen" is calculated from the position, height, direction and camera angles.
  There is no real camera yet, and the drone's tilt is ignored.
- `skysearch fly --no-browser` flies without opening the page.

**Ctrl+C** during the flight makes the drone return and land; the program ends
after the landing. Closing the terminal or a normal `kill` does the same.

### When something goes wrong

Every protection was tested in the simulator only, never with a real drone. If
two problems happen together, the drone does the safer thing: landing on the spot
wins over flying home. After a failure it never goes back to the search.

| What went wrong | What the drone does | Tested | Known limits |
| --- | --- | --- | --- |
| Radio link lost | Flies home and lands | Yes, `demo link` | In too much wind nobody tells it to land early |
| Our program crashed or was killed | Flies home and lands | Yes, `demo kill` | The same |
| Low battery | Flies home and lands | Yes, `demo battery` | The battery limits fit only the simulated battery |
| Battery almost empty | Lands where it is | Yes, `demo battery` | Can land outside the field |
| GPS lost | Lands where it is | Yes, `demo gps` | Drifts with the wind while it lands |
| GPS position jumps | Lands where it is | Yes, `demo gps` | A jump of 3 m was not noticed. If the link is lost too, it flies to a wrong home |
| Fence crossed | Flies home and lands | Yes, `demo fence` | Needs GPS. The drone goes up to 6.5 m past it before it turns |
| Point not reached | Flies home and lands | Yes, `demo stuck` | Notices it after 10 seconds |
| Can't fly home | Lands where it is | Yes, `demo land` | Needs our program and the link. The wind carries the drone while it lands |
| On the ground, but the motors still run | Nothing. The page warns, a person must act | Yes, `demo land` | Our program never forces the motors off |
| The pilot takes over | What the pilot wants. Our program sends only its heartbeat | Yes, `demo pilot` | The drone's own protections can still take over, see the pilot's rules below |
| GPS jumps while the pilot flies | The page tells the pilot what to do | Yes, `demo pilot-gps` | The pilot has about 10 seconds |

> **Wind limit, for the simulator only: do not start above 5 m/s.** Up to there
> every test flight ended normally, on both example fields. Only steady wind was
> tested, without gusts. A real drone needs its own limit, measured with that drone.

| Steady wind | What happened in the simulator |
| --- | --- |
| Up to 5 m/s | The whole search, flight home, landing, motors off |
| 6 to 7 m/s | The same, but the motors can stay on after the landing |
| 10 m/s | The small field worked. On the large field the battery was almost empty before the drone was home, so it landed 148 m away |
| 10.25 m/s | It came home against the wind at only 0.1 m/s |
| From 10.5 to 11 m/s | It could not fly home against the wind |
| 12 m/s and more | It was blown away already during the search |

The same protections in detail:

**Lost link:** the program sends the drone a heartbeat every second. If the
drone hears none for 5 seconds, it flies home and lands by itself. If the link
comes back, the flight home goes on; the search never restarts. To cause this
in a separate simulator and watch it on the map:

```sh
uv run skysearch demo link
```

![Simulator: the link is cut, the drone flies home and lands](docs/images/lost_link.gif)

*Simulator, 6 times faster than real time.*

To look at any flight from a separate, view-only program, start this in
another terminal and fly with `skysearch fly --no-browser`:

```sh
uv run skysearch watch
```

It keeps working without the flight program. It sends no heartbeat, so the
drone does not mistake it for the flight program.

**Flight program killed:** if our program ends by force (`kill -9`), crashes or
the computer stops, the drone hears no heartbeat and does the same. This
command flies twice and kills only the flight program, first during the search
and then during takeoff. The viewer and the simulator keep running:

```sh
uv run skysearch demo kill
```

**Low battery:** the drone watches its battery itself, so this also works
without our program. At the low limit it stops the search and flies home. At
the critical limit it lands where it is, even if it is already on the way home
or the link is lost too. It never goes back to the search. This command flies
three times: low battery, low and then critical on the way home, and critical
together with a lost link:

```sh
uv run skysearch demo battery
```

> **The battery limits are only for the simulator:** 20% or 10.8 V for low, 10%
> or 10.2 V for critical. They fit the simulated battery and are not safe values
> for a real drone. The real drone needs its own limits, measured with its real
> battery. They are in the `[battery]` part of the settings file.

**GPS lost or wrong:** without a position the drone can't find the way home, so
it lands where it is. The flight program watches for two things: no GPS for one
second, and a position that suddenly jumps. It lands in both cases, also on the
way home, and keeps landing if GPS comes back. If the link is lost too, the
drone has to find out by itself. That takes about 8 seconds, so it drifts
further. This command flies all five cases in light wind:

```sh
uv run skysearch demo gps
```

The map warns when the position can't be trusted. It shows where the drone
thinks it is, and separately its true position, which only the simulator knows.

How far the drone really moved between the failure and the landing. One flight
each, from 8 m height in steady simulated wind. About 6 m of it is braking:

| Wind | GPS lost | GPS and link lost |
| --- | --- | --- |
| 0 m/s | 10 m | 15 m |
| 3 m/s | 23 m | 55 m |
| 5 m/s | 35 m | 90 m |

Two limits remain. A jump of 5 m was noticed, but one of 3 m was not: the drone
finished the search 3 m to the side. And if the position jumps while the link is
lost, nobody tells the drone to land. It flies home by the wrong position: after
a jump of 30 m it landed 30 m from the takeoff point.

**The fence:** an invisible wall around the field, with a ceiling. The program
sends it to the drone before takeoff and the drone guards it itself, so it also
works without our program. If the drone crosses the fence, it flies home and
lands. It refuses a target outside the fence, and it refuses to start there. The
map shows the fence as a red dashed line. This command flies all cases, and also
a normal flight in wind, which must not start the fence:

```sh
uv run skysearch demo fence
```

A moving drone cannot stop at once, so it goes a little past the fence. Measured
in the simulator, with and without 5 m/s wind:

| Speed | Past the fence | Distance from the field to the fence |
| --- | --- | --- |
| 2.5 m/s (small field) | 2.7 m | 3 m |
| 5 m/s (large field) | 6.5 m | 7 m |
| 2.5 m/s upwards | 2.2 m | 3 m above the flying height |

The distance is one turning distance, rounded up. So keep twice that distance
free around the field. A faster drone needs more. The distances are in the
`[fence]` part of the settings file.

> **The fence needs GPS.** If GPS is lost or wrong, the drone does not know where
> it is, so the fence can't hold it. Then the drone lands, and wind can carry it
> past the fence.

One limit remains. If the battery is almost empty just before the fence, the
drone lands, but braking can carry it across. Then the drone's fence changes the
landing to flying home. Our program corrects this in less than a second and
switches the fence off. Without our program, nobody corrects it.

**Point not reached:** if the drone comes no closer to its next point for 10
seconds, it is stuck. The program stops waiting, ends the search and flies home.
The same counts for the takeoff height. One lost radio message is enough for
this: then the drone never hears about its next point. This command flies three
times: stuck on a line, stuck during takeoff, and a normal flight in 10 m/s wind,
which must not count as stuck:

```sh
uv run skysearch demo stuck
```

Why 10 seconds: I measured three healthy flights in the simulator, one of them in
10 m/s wind. The longest time without coming closer was 3.75 seconds during the
takeoff and 1.75 seconds after it.

**Landing on the spot, the last option:** flying home does not always work. The
wind can be stronger than the drone, or something holds it. So the program
watches the flight home. It orders a landing if the drone

- was not getting closer for 20 seconds, or
- was blown 10 m further away, or
- does not accept the command to fly home.

Slow is fine as long as the drone gets closer: in 10.25 m/s wind it needed almost
4 minutes for 22 m and still came home. The battery was then almost at its low limit. This command flies four times: too much
wind, stuck and not able to move home, a slow flight home against the wind, and
the same strong wind while the pilot has control:

```sh
uv run skysearch demo land
```

How far from the start it landed, in wind that was too strong from the beginning:

| Wind | Without this protection | With it |
| --- | --- | --- |
| 12 m/s | more than 600 m | 64 m |
| 15 m/s | more than 1200 m | 124 m |
| 18 m/s | more than 2700 m | 186 m |

About half of the distance or more comes from the landing itself: it takes about
20 seconds, and the wind carries the drone all the time.

> **The motors can stay on after a landing in wind.** The drone leans against the
> wind and thinks that it still flies. The page then warns: "The drone is on the
> ground, but its motors are still running. Stay away from it". Our program never
> forces the motors off, because that would be deadly for a drone in the air. The
> pilot stops them: ALT_HOLD, and the throttle stick all the way down. In the
> simulator the motors stopped about 12 seconds later, also in 18 m/s wind.

**Pilot takeover:** a person with a radio always wins. When the pilot changes the
flight mode, our program stops sending flying commands at once and never starts
again in this flight, also if the pilot switches back to the program's mode. It
only keeps sending its heartbeat until the landing, so that the drone does not
think the link is lost. Ctrl+C does not take the drone from the pilot either.
The map says "Pilot has control". This command flies seven cases with a
simulated radio:

```sh
uv run skysearch demo pilot
```

The drone does not say who changed the mode. If the switch on the radio moved at
the same moment, it was the pilot. If the drone gave a reason, such as a low
battery, it was the drone itself. If neither is true, the program lets go anyway.

The drone's own protections stay on while the pilot flies. Measured with the
pilot in LOITER, a mode that holds the position with GPS:

| What goes wrong | What the drone does by itself |
| --- | --- |
| Low battery | Flies home |
| Battery almost empty | Lands where it is |
| GPS lost | Lands after about 8 seconds; in ALT_HOLD, which needs no GPS, the pilot keeps control |
| GPS position jumps 30 m | Believes it after 10 seconds and thinks that it crossed the fence. Then it flies to a wrong home or lands, see below |
| Fence | Brakes before it; if it still crosses, flies home |
| Our program ends or the link is lost | Nothing, the pilot keeps control |

The pilot can always take the drone back by moving the switch to another mode.

> **For a real pilot:** put the throttle stick in the middle before you flip the
> switch. It must be down for the start, and in LOITER down means: go down.

**If GPS jumps while the pilot has control,** the map shows this warning: "GPS
can't be trusted. Switch to ALT_HOLD and turn the fence off". Our program does
nothing else: after a takeover it only sends its heartbeat. The pilot turns the
fence off with a switch on the radio, ArduPilot's own option for it
(`RCx_OPTION` = 11). This command flies three cases:

```sh
uv run skysearch demo pilot-gps
```

| What the pilot does | Result in the simulator |
| --- | --- |
| ALT_HOLD and fence off, 3 seconds after the warning | Keeps control until landing by hand |
| Only ALT_HOLD, the fence stays on | 10 seconds after the jump the fence takes the drone: it flies to a wrong home or lands |
| Nothing until the fence has taken the drone, then ALT_HOLD and fence off | Gets control back and keeps it |

> **The pilot's rule when GPS jumps:** fence off **and** ALT_HOLD, both, within 10
> seconds. If the drone was already taken, do the same; if the switch is already
> on ALT_HOLD, move it to another mode and back. Then steer by eye: ALT_HOLD keeps
> the height but not the place. In 3 m/s wind the drone drifted about 100 m in
> less than a minute with the sticks in the middle.

> **The pilot's rule in too much wind:** turn the fence off, then switch to LAND.
> With the fence on, the drone drifted over it while landing, stopped the landing
> and tried to fly home. It landed 212 m away. With the fence off, LAND worked at once.

The fence is always on before takeoff: the program asks the drone just before the
motors start, and does not start if the fence is off. The fence switch on the
radio must be on for the start, because it only works when it is moved. The map
shows "Fence off" if the pilot turns it off.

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
