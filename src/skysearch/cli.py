"""Command line: `skysearch status` and `skysearch ground-test`."""

import argparse
import sys
import time

from skysearch.drone import Drone, DroneError
from skysearch.safety import SafetyError

DEFAULT_ADDRESS = "tcp:127.0.0.1:5760"


def show(telemetry):
    t = telemetry
    if t.latitude is None or t.battery_volts is None:
        print(f"mode {t.mode}  waiting for position and battery ...")
        return
    print(
        f"mode {t.mode}  {'ARMED' if t.armed else 'disarmed'}  "
        f"lat {t.latitude:.7f}  lon {t.longitude:.7f}  height {t.height_m:.2f} m  "
        f"satellites {t.satellites}  "
        f"battery {t.battery_volts:.2f} V {t.battery_percent}%"
    )


def status(drone):
    """Print telemetry until Ctrl+C."""
    while not drone.link_lost:
        show(drone.telemetry)
        time.sleep(1)
    raise DroneError("Link lost: no heartbeat from the drone")


def ground_test(drone):
    """Start and stop the simulated motors without taking off."""
    drone.set_mode("GUIDED")
    print("Waiting until the drone is ready ...")
    drone.wait_until_ready_to_arm()
    print("Safety check again, then arming ...")
    drone.arm()
    show(drone.telemetry)
    drone.disarm()
    show(drone.telemetry)
    print("Ground test passed.")


def main(arguments=None):
    parser = argparse.ArgumentParser(prog="skysearch")
    parser.add_argument("command", choices=["status", "ground-test"])
    parser.add_argument("--address", default=DEFAULT_ADDRESS)
    options = parser.parse_args(arguments)
    try:
        with Drone(options.address) as drone:
            print("Safety check passed: this is a simulator.")
            {"status": status, "ground-test": ground_test}[options.command](drone)
    except SafetyError as error:
        print(f"REFUSED: {error}\nThe motors were not started.", file=sys.stderr)
        return 2
    except DroneError as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Stopped.")
    return 0
