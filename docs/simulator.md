# Simulator

We use ArduPilot SITL ("software in the loop"): the real ArduCopter program
running on the computer with a simulated drone. The version is 4.7.3, the same
as on the real drone.

It lives in `~/ardupilot-sitl`, outside this project. The ArduPilot build can
break if its folder path contains spaces.

## Build (once)

Tested on an Apple Silicon Mac with Apple's command line tools and `uv`.
It needs about 2 GB of disk space.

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

In a second terminal, print its position and battery:

```sh
uv run scripts/check_sim.py
```

The drone needs about 15 seconds to find its position. Stop the simulator with
Ctrl+C. It may print `Connection refused` once if the simulator is still
starting; the check then tries again.

## Good to know

- Every start is a fresh drone. Logs go to `~/ardupilot-sitl/run`.
- The simulator accepts connections from the local network, not only from this
  computer. It is only a simulated drone, but prefer a network you trust.
- ArduPilot's lost-link failsafe (`FS_GCS_ENABLE`) is off by default.
