"""Somebody new, without the simulator, must learn what to do next."""

import socket

import pytest

from skysearch import demo
from skysearch.cli import main
from skysearch.drone import DroneError


def test_flying_without_a_simulator_says_how_to_start_it(capsys):
    with socket.socket() as free:
        free.bind(("127.0.0.1", 0))
        address = f"tcp:127.0.0.1:{free.getsockname()[1]}"
    # The port is closed again, so nobody answers there.
    assert main(["fly", "--no-browser", "--address", address]) == 1
    assert "./scripts/start_sim.sh" in capsys.readouterr().err


def test_demo_without_a_simulator_says_how_to_build_it(monkeypatch, tmp_path):
    monkeypatch.setenv("SITL_DIR", str(tmp_path / "nothing"))
    with pytest.raises(DroneError, match="docs/simulator.md"):
        demo._start_simulator(tmp_path / "run", instance=1, speedup=1)
