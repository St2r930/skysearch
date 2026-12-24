"""Command line: `skysearch plan`, `fly`, `watch`, `demo`, `replay` and more."""

import argparse
import json
import signal
import sys
import time
from pathlib import Path

from skysearch import demo, watch
from skysearch.drone import Drone, DroneError
from skysearch.flight import Flight
from skysearch.flightlog import FlightLog
from skysearch.live import LiveView, show_replay
from skysearch.picture import draw_plan
from skysearch.planner import make_plan
from skysearch.report import make_report
from skysearch.safety import SafetyError
from skysearch.settings import SettingsError, load_settings

DEFAULT_ADDRESS = "tcp:127.0.0.1:5760"
VIEWER_ADDRESS = "tcp:127.0.0.1:5762"  # the simulator's second connection
STOPPED = 130  # the usual exit code after Ctrl+C
NEXT_FLIGHT_AFTER_S = 6
DEFAULT_RECORDING = "output/last_flight.json"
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
    print(f"Fence:           ceiling at {result.ceiling_m:g} m, wall outside the field")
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
    save_picture(options.picture, draw_plan(result))


def save_picture(path, svg):
    path = Path(path)
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(svg, encoding="utf-8")
    except OSError as error:
        raise SettingsError(f"Cannot save the picture: {error}") from error
    print(f"Picture:         {path}")


def fly(drone, options):
    """Fly the survey, return, land, then print a report and save a picture."""
    if options.allow_failures:  # only `skysearch demo` uses this
        signal.signal(signal.SIGUSR1, lambda *_: setattr(drone, "radio_off", True))
        signal.signal(signal.SIGUSR2, lambda *_: setattr(drone, "radio_off", False))
    settings = read_settings(options)
    survey = make_plan(settings)
    log = FlightLog(survey, settings)
    # In a demo the separate viewer shows the page, so do not open a second one.
    view = None if options.allow_failures else open_live_view(log.snapshot, options.browser)
    flight = Flight(drone, survey, settings, log)
    try:
        flight.run()
    finally:
        if view:
            view.close()
    report = make_report(survey, settings, flight)
    print()
    print(report.text)
    save_picture(options.picture, draw_plan(survey, report.path, report.caption))
    log.save(options.recording)
    command = "uv run skysearch replay"
    if options.recording != DEFAULT_RECORDING:
        command += f" --recording {options.recording}"
    print(f"Watch it again: {command}")
    if flight.stopped_by_user:
        return STOPPED
    if flight.problem:
        raise DroneError(f"The survey was not finished: {flight.problem}")


def open_live_view(snapshot, open_browser):
    """Show the flight in the browser. Without it, the flight still works."""
    try:
        view = LiveView(snapshot)
    except OSError as error:
        print(f"The live map is not available: {error}")
        return None
    print(f"Live map: {view.url}")
    if open_browser:
        view.open_browser()
    return view


def watch_only(options):
    """Show the drone from a separate program that can only look."""
    settings = read_settings(options)
    survey = make_plan(settings)
    log = FlightLog(survey, settings)
    log.event("Waiting for a flight")
    watcher = watch.Watcher(survey, settings, log)
    view = open_live_view(log.snapshot, options.browser)
    print("View only. Waiting for a flight. Press Ctrl+C to close.", flush=True)
    listener = None
    try:
        listener = watch.connect(options.address, log, watcher)
        print("Connected to the drone.", flush=True)
        while True:
            time.sleep(1)
    finally:
        if listener:
            listener.close()
        if view:
            view.close(wait_s=0)


def run_demo(options):
    """Cause a failure in a simulator of its own and show it on the map."""
    failures = [make() for make in demo.FAILURES[options.failure]]
    for failure in failures:
        if options.wind is not None:
            failure.wind_m_s = options.wind
            failure.needs_control = True
    settings = read_settings(options)
    survey = make_plan(settings)
    flight_options = ["--settings", options.settings]
    if options.height is not None:
        flight_options += ["--height", str(options.height)]
    if options.keep_inside is not None:
        flight_options.append("--keep-inside" if options.keep_inside else "--no-keep-inside")

    log = FlightLog(survey, settings)
    view = open_live_view(lambda start: log.snapshot(start), options.browser)
    all_good, everything_flown = True, False
    try:
        for number, failure in enumerate(failures, 1):
            if number > 1:
                print("\nThe next flight starts in a moment.", flush=True)
                time.sleep(NEXT_FLIGHT_AFTER_S)  # time to look at the landing
                log = FlightLog(survey, settings)  # the page starts again
            print(f"\nFLIGHT {number} of {len(failures)}: {failure.title}. "
                  "It happens by itself.", flush=True)
            speed = options.speedup or failure.speedup
            print(f"Wind: {failure.wind_m_s:g} m/s. "
                  f"Speed: {speed} x real time.", flush=True)
            all_good &= fly_demo(failure, survey, settings, log, flight_options,
                                 options.speedup or failure.speedup)
        everything_flown = True
        if view and options.browser:
            print("\nThe page has a Replay button now. Press Ctrl+C to close.", flush=True)
            while True:
                time.sleep(1)
    except KeyboardInterrupt:
        if not everything_flown:
            raise
    finally:
        if view:
            view.close(wait_s=0)
    if not all_good:
        raise DroneError("The drone did not do what it should")


def fly_demo(failure, survey, settings, log, flight_options, speedup):
    """One flight with one failure. True if the drone did everything right."""
    log.event("Getting ready")
    watcher = watch.Watcher(survey, settings, log)
    folder = Path("output/demo")
    recording = folder / f"{failure.name}.json"
    files = ["--recording", str(recording), "--picture", str(folder / f"{failure.name}.svg")]
    exit_code = demo.run(
        failure, watcher, flight_options + files, folder / "simulator", speedup=speedup
    )
    log.save(recording)
    results = demo.check(failure, watcher, exit_code)
    if exit_code == 1:
        print("(An error from the flight program is expected here: we caused the problem on purpose.)")
    print(f"\nRESULT: {failure.title}")
    for text, good in results:
        print(f"  {'yes' if good else 'NO '}  {text}")
    if isinstance(failure, demo.GpsLost):
        print(f"  It really landed {demo.drift(failure, watcher):.0f} m from where GPS "
              f"failed, in {failure.wind_m_s:g} m/s wind.")
    print(f"Watch it again: uv run skysearch replay --recording {recording}", flush=True)
    return all(good for _, good in results)


def replay(options):
    """Show the last flight in the browser. Needs no drone."""
    try:
        data = json.loads(Path(options.recording).read_text(encoding="utf-8"))
    except OSError as error:
        raise SettingsError("No saved flight yet. First run: skysearch fly") from error
    except ValueError as error:
        raise SettingsError(f"{options.recording} is damaged: {error}") from error
    show_replay(data)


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
    print("Waiting until the drone is ready ...")
    drone.get_ready()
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
            return action(drone, options)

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

    command = commands.add_parser("replay", help="watch the last flight again")
    command.add_argument("--recording", default=DEFAULT_RECORDING)
    command.set_defaults(run=replay)

    browser = argparse.ArgumentParser(add_help=False)
    browser.add_argument(
        "--browser", action=argparse.BooleanOptionalAction, default=True,
        help="open the live map in the browser, or not",
    )

    command = commands.add_parser(
        "watch", parents=[survey, browser], help="only look, from a separate program"
    )
    command.add_argument("--address", default=VIEWER_ADDRESS)
    command.set_defaults(run=watch_only)

    command = commands.add_parser(
        "demo", parents=[survey, browser], help="cause a failure and watch the drone"
    )
    command.add_argument("failure", choices=demo.FAILURES)
    command.add_argument("--speedup", type=int, help="faster than real time")
    command.add_argument("--wind", type=float, help="simulated wind in m/s")
    command.set_defaults(run=run_demo)

    for name, action, parents, text in [
        ("fly", fly, [survey, browser], "fly the survey, return and land"),
        ("status", status, [], "show live telemetry"),
        ("ground-test", ground_test, [survey], "start and stop the motors on the ground"),
    ]:
        command = commands.add_parser(name, parents=parents, help=text)
        command.add_argument("--address", default=DEFAULT_ADDRESS)
        if name == "fly":
            command.add_argument("--picture", default="output/flight.svg")
            command.add_argument("--recording", default=DEFAULT_RECORDING)
            command.add_argument(
                "--allow-failures", action="store_true", help=argparse.SUPPRESS
            )
        command.set_defaults(run=with_drone(action))
    return parser


def main(arguments=None):
    options = make_parser().parse_args(arguments)
    try:
        return options.run(options) or 0
    except SafetyError as error:
        print(f"REFUSED: {error}\nThe motors were not started.", file=sys.stderr)
        return 2
    except (DroneError, SettingsError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Stopped.")
        return STOPPED
