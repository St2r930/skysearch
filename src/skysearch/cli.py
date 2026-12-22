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
DEFAULT_SETTINGS = "config/small_field.toml"


def read_settings(options):
    return load_settings(options.settings, options.height, options.keep_inside)


def plan(options):
    """Plan the route, print a summary and save a picture. Needs no drone."""
    result = make_plan(read_settings(options))
    minutes, seconds = divmod(round(result.flight_time_s), 60)
    print(f"Height:          {result.height_m:g} m")
    print(f"Camera sees:     {result.strip_width_m:.1f} m wide")
    print(f"Lines:           {result.line_count}, {result.line_spacing_m:.1f} m apart")
    print(f"Total distance:  {result.distance_m:.0f} m, with the way there and back")
    print(f"Flight time:     about {minutes} min {seconds:02d} s (estimate)")
    if result.outside_m > 0.05:
        print(f"Outside area:    the lines go up to {result.outside_m:.1f} m past the edge")
    else:
        print("Outside area:    no, all lines stay inside")
    if result.unseen:
        size = len(result.unseen) * result.unseen_square_m**2
        print(
            f"NOT SEEN:        {result.unseen_percent:.1f}% of the area, about "
            f"{size:.0f} square metres (red in the picture)"
        )
    else:
        print("Not seen:        nothing, the camera sees the whole area")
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


def status(drone, options):
    """Print telemetry until Ctrl+C."""
    while not drone.link_lost:
        show(drone.telemetry)
        time.sleep(1)
    raise DroneError("Link lost: no heartbeat from the drone")


def ground_test(drone, options):
    """Start and stop the simulated motors without taking off."""
    settings = read_settings(options)
    drone.set_return(settings.height_m, settings.speed_m_s)
    print(f"Return set to {settings.height_m:g} m high, {settings.speed_m_s:g} m/s.")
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
            action(drone, options)

    return run


def make_parser():
    parser = argparse.ArgumentParser(prog="skysearch")
    commands = parser.add_subparsers(dest="command", required=True)

    # Options shared by all commands that use the settings file.
    survey = argparse.ArgumentParser(add_help=False)
    survey.add_argument("--settings", default=DEFAULT_SETTINGS)
    survey.add_argument("--height", type=float, help="use this height in metres")
    survey.add_argument(
        "--keep-inside", action=argparse.BooleanOptionalAction,
        help="keep the whole route inside the area, or not",
    )

    command = commands.add_parser(
        "plan", parents=[survey], help="plan the route and draw it"
    )
    command.add_argument("--picture", default="output/plan.svg")
    command.set_defaults(run=plan)

    for name, action, parents, text in [
        ("status", status, [], "show live telemetry"),
        ("ground-test", ground_test, [survey], "start and stop the motors on the ground"),
    ]:
        command = commands.add_parser(name, parents=parents, help=text)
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
