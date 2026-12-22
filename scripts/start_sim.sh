#!/bin/sh
# Start the simulated drone. Stop it with Ctrl+C.
# Every start is a fresh drone: saved settings are wiped.
# Extra options go to the simulator, for example: --speedup 5
set -e

SITL_DIR="${SITL_DIR:-$HOME/ardupilot-sitl}"
SOURCE="$SITL_DIR/ardupilot"
BINARY="$SOURCE/build/sitl/bin/arducopter"

# Start point: latitude, longitude, height above sea level (m), heading (deg).
# This is ArduPilot's usual test airfield near Canberra, Australia.
HOME_POSITION="${HOME_POSITION:--35.363261,149.165230,584,353}"

if [ ! -x "$BINARY" ]; then
    echo "Simulator not found: $BINARY" >&2
    echo "See docs/simulator.md for how to build it." >&2
    exit 1
fi

# The simulator writes logs and settings to the current folder,
# so run it outside this project.
RUN_DIR="${RUN_DIR:-$SITL_DIR/run}"
mkdir -p "$RUN_DIR"
cd "$RUN_DIR"

echo "Waiting for a program to connect (normally tcp:127.0.0.1:5760) ..."
exec "$BINARY" --model quad --wipe --home "$HOME_POSITION" \
    --defaults "$SOURCE/Tools/autotest/default_params/copter.parm" "$@"
