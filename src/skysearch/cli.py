"""Command line: `skysearch plan`, `skysearch status`, `skysearch ground-test`."""

import argparse
import sys
import time
from pathlib import Path

from skysearch.drone import Drone, DroneError
from skysearch.picture import draw_plan
from skysearch.planner import make_plan
from skysearch.safety import SafetyError
from skysearch.settings import SettingsError, load_settings

DEFAULT_ADDRESS = "tcp:127.0.0.1:5760"
DEFAULT_SETTINGS = "config/survey.toml"


def plan(options):
    """Plan the route, print a summary and save a picture. Needs no drone."""
    result = make_plan(load_settings(options.settings, options.height))
    minutes, seconds = divmod(round(result.flight_time_s), 60)
    print(f"Height:          {result.height_m:g} m")
    print(f"Camera sees:     {result.strip_width_m:.1f} m wide")
    print(f"Lines:           {result.line_count}, {result.line_spacing_m:.1f} m apart")
    print(f"Total distance:  {result.distance_m:.0f} m, with the way there and back")
    print(f"Flight time:     about {minutes} min {seconds:02d} s (estimate)")
    print(f"Outside area:    the lines go up to {result.outside_m:.1f} m past the edge")
    picture = Path(options.picture)
    try:
        picture.parent.mkdir(parents=True, exist_ok=True)
        picture.write_text(draw_plan(result), encoding="utf-8")
    except OSError as error:
        raise SettingsError(f"Cannot save the picture: {error}") from error
    print(f"Picture:         {picture}")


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


def with_drone(action):
    """Connect to the simulator, then run `action`."""

    def run(options):
        with Drone(options.address) as drone:
            print("Safety check passed: this is a simulator.")
            action(drone)

    return run


def make_parser():
    parser = argparse.ArgumentParser(prog="skysearch")
    commands = parser.add_subparsers(dest="command", required=True)

    command = commands.add_parser("plan", help="plan the route and draw it")
    command.add_argument("--settings", default=DEFAULT_SETTINGS)
    command.add_argument("--height", type=float, help="use this height in metres")
    command.add_argument("--picture", default="output/plan.svg")
    command.set_defaults(run=plan)

    for name, action, text in [
        ("status", status, "show live telemetry"),
        ("ground-test", ground_test, "start and stop the motors on the ground"),
    ]:
        command = commands.add_parser(name, help=text)
        command.add_argument("--address", default=DEFAULT_ADDRESS)
        command.set_defaults(run=with_drone(action))
    return parser


def main(arguments=None):
    options = make_parser().parse_args(arguments)
    try:
        options.run(options)
    except SafetyError as error:
        print(f"REFUSED: {error}\nThe motors were not started.", file=sys.stderr)
        return 2
    except (DroneError, SettingsError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Stopped.")
    return 0
