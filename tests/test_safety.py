"""The safety lock must refuse everything that is not clearly a simulator."""

import math
from unittest.mock import patch

import pytest
from fake_drone import SPEEDYBEE_BOARD, USB_VENDOR, FakeDrone

from skysearch.cli import main
from skysearch.drone import Drone
from skysearch.safety import SafetyError, check_address


@pytest.fixture
def fake():
    drone = FakeDrone()
    yield drone
    drone.close()


def connect(fake):
    return Drone(fake.address, timeout_s=0.3)


# --- Addresses ---


@pytest.mark.parametrize(
    "address",
    ["/dev/cu.usbmodem1101", "/dev/tty.usbserial-10", "/dev/ttyACM0",
     "serial:/dev/cu.usbmodem1101:115200", "COM3", "usbmodem1101"],
)
def test_usb_and_serial_are_refused_without_opening_them(address):
    # If the program ever tries to open the port, fail at once.
    opened = AssertionError("tried to open a serial port")
    with patch(
        "skysearch.drone.mavutil.mavlink_connection", side_effect=opened
    ) as open_connection:
        with pytest.raises(SafetyError, match="USB or serial"):
            Drone(address)
    open_connection.assert_not_called()


@pytest.mark.parametrize(
    "address",
    ["tcp:192.168.1.20:5760", "udp:127.0.0.1:14550", "udpin:0.0.0.0:14550",
     "tcp:localhost:5760", "tcp:127.0.0.1", "tcp:127.0.0.1:0",
     "tcp:127.0.0.1:99999", "tcp:127.0.0.1:5760\n", "tcp:127.0.0.1:5760,/dev/ttyACM0",
     "", "127.0.0.1:5760"],
)
def test_other_addresses_are_refused(address):
    with pytest.raises(SafetyError, match="not allowed"):
        check_address(address)


def test_simulator_address_is_allowed():
    check_address("tcp:127.0.0.1:5760")


# --- Answers when connecting ---


def refuse_on_connect(fake, reason):
    with pytest.raises(SafetyError, match=reason):
        connect(fake)
    assert fake.arm_commands == 0


def test_no_answer_is_refused(fake):
    fake.sim_speedup = None
    refuse_on_connect(fake, "did not confirm")


@pytest.mark.parametrize("value", [math.nan, math.inf, 0.0, -1.0])
def test_unclear_value_is_refused(fake, value):
    fake.sim_speedup = value
    refuse_on_connect(fake, "unclear answer")


def test_answer_about_another_setting_is_refused(fake):
    fake.param_name = b"SIM_SPEEDUP2"
    refuse_on_connect(fake, "did not confirm")


def test_answer_from_another_drone_is_refused(fake):
    fake.answer_system = 2
    refuse_on_connect(fake, "did not confirm")


def test_no_board_answer_is_refused(fake):
    fake.answers_version = False
    refuse_on_connect(fake, "did not say what board")


def test_real_board_with_simulator_settings_is_refused(fake):
    fake.board_version = SPEEDYBEE_BOARD
    refuse_on_connect(fake, "board ID 1136")


def test_usb_hardware_is_refused(fake):
    fake.vendor_id = USB_VENDOR
    refuse_on_connect(fake, "USB hardware")


# --- The check runs again before every arm command ---


def test_simulator_is_checked_before_every_arm(fake):
    with connect(fake) as drone:
        assert fake.sim_checks == 1
        drone.arm()
        assert fake.sim_checks == 2
        drone.disarm()
        drone.arm()
        assert fake.sim_checks == 3
    assert fake.arm_commands == 2


@pytest.mark.parametrize("change", ["silent", "unclear", "real"])
def test_arm_is_refused_if_the_answer_changes_after_connecting(fake, change):
    with connect(fake) as drone:
        if change == "silent":
            fake.sim_speedup = None
        elif change == "unclear":
            fake.sim_speedup = math.nan
        else:
            fake.become_real()
        with pytest.raises(SafetyError):
            drone.arm()
        assert fake.arm_commands == 0
        assert not drone.telemetry.armed


# --- What the user sees ---


def test_program_says_refused_and_exits_with_an_error(capsys):
    assert main(["ground-test", "--address", "/dev/cu.usbmodem1101"]) == 2
    assert "REFUSED" in capsys.readouterr().err
