"""Cause a failure on purpose in a simulator of our own, and check the result.

This program is the viewer. It starts a simulator and a flight program as
separate programs, breaks something in the middle of the flight, and watches
what the drone does.
"""

import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from skysearch import watch
from skysearch.drone import DRONE_NOTICES_AFTER_S, DroneError
from skysearch.planner import to_metres

START_SIMULATOR = Path("scripts/start_sim.sh")
INSTANCE = 20  # its own ports, away from a simulator that you started
LANDED_WITHIN_M = 1.0
TAKEOFF_KILL_M = 1.0  # already in the air, but far from the full height


class LostLink:
    """The flight program keeps running, but its radio link is dead."""

    name = "link"
    title = "Lost link"
    moment = "line 2"
    problem = watch.LOST_LINK
    expected_mode = "RTL"
    announcement = (
        f"TEST: link cut. The drone should notice in {DRONE_NOTICES_AFTER_S} seconds"
    )

    def is_time(self, watcher):
        return watcher.point == 3  # searching along line 2

    def cause(self, flight):
        flight.send_signal(signal.SIGUSR1)

    def after_landing(self, flight):
        flight.send_signal(signal.SIGUSR2)  # so that the program can finish

    def extra_checks(self, flight_exit_code):
        return []


class KilledInSearch(LostLink):
    """The flight program is ended by force. It cannot react or say goodbye."""

    name = "kill_search"
    title = "Flight program killed during the search"
    announcement = (
        "TEST: flight program killed. The drone should notice in "
        f"{DRONE_NOTICES_AFTER_S} seconds"
    )

    def cause(self, flight):
        flight.kill()  # the same as kill -9, and only for this one program

    def after_landing(self, flight):
        pass  # it is gone

    def extra_checks(self, flight_exit_code):
        return [("The flight program was really killed", flight_exit_code == -signal.SIGKILL)]


class KilledInTakeoff(KilledInSearch):
    name = "kill_takeoff"
    title = "Flight program killed during takeoff"
    moment = "the takeoff"

    def is_time(self, watcher):
        path = watcher.log.path
        return watcher.flying and path[-1].height_m >= TAKEOFF_KILL_M


# One command can fly more than once.
FAILURES = {"link": [LostLink], "kill": [KilledInSearch, KilledInTakeoff]}


def run(failure, watcher, flight_options, folder, instance=INSTANCE, speedup=1):
    """Fly, cause the failure, and wait until the drone has landed.

    Returns the exit code of the flight program.
    """
    folder = Path(folder).resolve()
    port = 5760 + 10 * instance
    simulator = flight = listener = None
    try:
        simulator = _start_simulator(folder, instance, speedup)
        flight = subprocess.Popen([
            sys.executable, "-c",
            "from skysearch.cli import main; raise SystemExit(main())",
            "fly", "--address", f"tcp:127.0.0.1:{port}", "--no-browser",
            "--allow-failures", *flight_options,
        ])
        listener = watch.connect(
            f"tcp:127.0.0.1:{port + 2}", watcher.log, watcher, timeout_s=60
        )
        _wait(lambda: failure.is_time(watcher), 300, flight, failure.moment)
        print(f"\n>>> {failure.announcement}.\n", flush=True)
        watcher.log.event(failure.announcement)
        failure.cause(flight)
        _wait(lambda: watcher.landed, 300, None, "the landing")
        failure.after_landing(flight)
        try:
            return flight.wait(timeout=30)
        except subprocess.TimeoutExpired:
            print("The flight program did not end by itself.")
            return None
    finally:
        if listener:
            listener.close()
        for process in (flight, simulator):
            if process and process.poll() is None:
                process.kill()
                process.wait()


def check(failure, watcher, flight_exit_code=None):
    """What did the drone really do? Returns a list of (question, yes or no)."""
    last = watcher.log.path[-1]
    distance = math.hypot(
        *to_metres((last.latitude, last.longitude), watcher.settings.takeoff)
    )
    return failure.extra_checks(flight_exit_code) + [
        ("The drone noticed the problem", watcher.problem == failure.problem),
        ("It flew home", watcher.modes_after_problem[:1] == [failure.expected_mode]),
        (f"It landed near the start ({distance:.2f} m away)", distance < LANDED_WITHIN_M),
        ("It never went back to the search",
         not watcher.searched_after_problem and "GUIDED" not in watcher.modes_after_problem),
    ]


def _start_simulator(folder, instance, speedup):
    if not START_SIMULATOR.exists():
        raise DroneError("Run this command inside the project folder")
    folder.mkdir(parents=True, exist_ok=True)
    output = folder / "simulator.txt"
    with open(output, "w") as file:
        process = subprocess.Popen(
            [START_SIMULATOR, "--instance", str(instance), "--speedup", str(speedup)],
            env={**os.environ, "RUN_DIR": str(folder)}, stdout=file, stderr=file,
        )
    deadline = time.monotonic() + 15
    while "Waiting for connection" not in output.read_text(errors="replace"):
        if process.poll() is not None or time.monotonic() > deadline:
            process.kill()
            process.wait()
            raise DroneError(f"The simulator did not start, see {output}")
        time.sleep(0.1)
    return process


def _wait(condition, timeout_s, flight, description):
    deadline = time.monotonic() + timeout_s
    while not condition():
        if flight and flight.poll() is not None:
            raise DroneError(f"The flight program ended before {description}")
        if time.monotonic() > deadline:
            raise DroneError(f"Timed out waiting for {description}")
        time.sleep(0.05)
