# Simulator

We use ArduPilot SITL ("software in the loop"): the real ArduCopter program
running on the computer with a simulated drone. The version is 4.7.3, the same
as on the real drone.

It lives in `~/ardupilot-sitl`, outside this project. The ArduPilot build can
break if its folder path contains spaces.

## Build (once)

Tested on an Apple Silicon Mac with Apple's command line tools and `uv`.
It needs about 2 GB of disk space. Download and build took 5 minutes on a fast
Mac. At the end it says `'copter' finished successfully`. Other computers are not
tested; without an Apple chip, leave out `arch -arm64`.

```sh
mkdir -p ~/ardupilot-sitl && cd ~/ardupilot-sitl
git clone --branch Copter-4.7.3 --depth 1 --recurse-submodules \
    --shallow-submodules -j 8 https://github.com/ArduPilot/ardupilot.git

uv venv --managed-python --python 3.13 venv
uv pip install --python venv/bin/python empy==3.3.4 pexpect setuptools dronecan
source venv/bin/activate

cd ardupilot
arch -arm64 ./waf configure --board sitl
arch -arm64 ./waf copter
```

`arch -arm64` makes a native build even if the terminal runs in Intel mode.

## Run

In one terminal, start the drone:

```sh
./scripts/start_sim.sh
```

In a second terminal, watch its position and battery (stop with Ctrl+C):

```sh
uv run skysearch status
```

Fly the whole survey, return and land. A live map opens in the browser:

```sh
uv run skysearch fly
```

The drone takes off, flies every line, returns and lands. The program then
prints a report (time, distance, battery, highest point, whether it stayed
inside the area, landing accuracy) and saves a picture of the planned and the
real path to `output/flight.svg`:

![Planned and flown route in the simulator](images/flight.svg)

Or start and stop the simulated motors on the ground:

```sh
uv run skysearch ground-test
```

The drone needs some time after starting to find its position. Stop the
simulator with Ctrl+C.

## Live map and replay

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

## Good to know

- Every start is a fresh drone. Logs go to `~/ardupilot-sitl/run`.
- The simulator accepts connections from the local network, not only from this
  computer. It is only a simulated drone, but prefer a network you trust.
- ArduPilot's lost-link failsafe (`FS_GCS_ENABLE`) is off by default.
  `skysearch fly` turns it on before every flight.
- `uv run pytest` runs all tests. Some of them fly in the simulator. Without it
  they are skipped.
- GitHub runs the other tests after every upload. It has no simulator, so a green
  badge does not cover the flights.
- To keep ArduPilot in another folder, set `SITL_DIR` to the folder that contains
  `ardupilot`.
