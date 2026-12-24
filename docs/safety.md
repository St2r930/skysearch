# Safety

What the drone does when something goes wrong, how it was tested, and what the
known limits are. Every `demo` command starts its own simulator, causes the
failure, and shows the flight on the map.

- [Overview](#overview) and [wind limit](#wind-limit)
- [Lost link](#lost-link) and [flight program killed](#flight-program-killed)
- [Low battery](#low-battery)
- [GPS lost or wrong](#gps-lost-or-wrong)
- [The fence](#the-fence)
- [Point not reached](#point-not-reached)
- [Landing on the spot, the last option](#landing-on-the-spot-the-last-option)
- [Pilot takeover](#pilot-takeover) and the pilot's rules
- [Safety lock](#safety-lock): motors start only in the simulator

## Overview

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

## Wind limit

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

## Lost link

The program sends the drone a heartbeat every second. If the
drone hears none for 5 seconds, it flies home and lands by itself. If the link
comes back, the flight home goes on; the search never restarts. To cause this
in a separate simulator and watch it on the map:

```sh
uv run skysearch demo link
```

![Simulator: the link is cut, the drone flies home and lands](images/lost_link.gif)

*Simulator, 6 times faster than real time.*

To look at any flight from a separate, view-only program, start this in
another terminal and fly with `skysearch fly --no-browser`:

```sh
uv run skysearch watch
```

It keeps working without the flight program. It sends no heartbeat, so the
drone does not mistake it for the flight program.

## Flight program killed

If our program ends by force (`kill -9`), crashes or
the computer stops, the drone hears no heartbeat and does the same. This
command flies twice and kills only the flight program, first during the search
and then during takeoff. The viewer and the simulator keep running:

```sh
uv run skysearch demo kill
```

## Low battery

The drone watches its battery itself, so this also works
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

## GPS lost or wrong

Without a position the drone can't find the way home, so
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

## The fence

An invisible wall around the field, with a ceiling. The program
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

## Point not reached

If the drone comes no closer to its next point for 10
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

## Landing on the spot, the last option

Flying home does not always work. The
wind can be stronger than the drone, or something holds it. So the program
watches the flight home. It orders a landing if the drone

- was not getting closer for 20 seconds, or
- was blown 10 m further away, or
- does not accept the command to fly home.

Slow is fine as long as the drone gets closer: in 10.25 m/s wind it needed almost
4 minutes for 22 m and still came home. The battery was then almost at its low
limit. This command flies four times: too much wind, stuck and not able to move
home, a slow flight home against the wind, and too much wind while the pilot has
control:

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

## Pilot takeover

A person with a radio always wins. When the pilot changes the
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

### If GPS jumps while the pilot has control

The map shows this warning: "GPS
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

### Too much wind while the pilot has control

> **The pilot's rule in too much wind:** turn the fence off, then switch to LAND.
> With the fence on, the drone drifted over it while landing, stopped the landing
> and tried to fly home. It landed 212 m away. With the fence off, LAND worked at once.

### The fence switch

The fence is always on before takeoff: the program asks the drone just before the
motors start, and does not start if the fence is off. The fence switch on the
radio must be on for the start, because it only works when it is moved. The map
shows "Fence off" if the pilot turns it off.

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
