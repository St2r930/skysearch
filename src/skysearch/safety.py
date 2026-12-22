"""The safety lock: only a simulated drone on this computer may be armed.

The rule is "no clear yes means no". There is deliberately no option to turn
the lock off.
"""

import math
import re


class SafetyError(Exception):
    """The program refuses to continue because this may be a real drone."""


def check_address(address):
    """Allow only a network connection to this same computer.

    This runs before anything is opened, so a USB port is never even touched.
    """
    match = re.fullmatch(r"tcp:127\.0\.0\.1:([0-9]{1,5})", address)
    if match and 1 <= int(match.group(1)) <= 65535:
        return
    if re.match(r"(/dev/|serial:|com[0-9]|tty|cu\.|usb)", address, re.IGNORECASE):
        raise SafetyError(
            f"'{address}' is a USB or serial connection. "
            "Real drones connect this way, so it is never allowed."
        )
    raise SafetyError(
        f"'{address}' is not allowed. "
        "Only the simulator on this computer is: tcp:127.0.0.1:PORT"
    )


def check_simulator_answers(sim_speedup, version):
    """Check the drone's two answers. `None` means it did not answer.

    sim_speedup: value of the SIM_SPEEDUP setting, which normal firmware for
        real boards does not have.
    version: the AUTOPILOT_VERSION message. Real ArduPilot boards report a
        board ID and a USB maker number here; the simulator reports zeros.
        This also catches special firmware that runs a simulation on a real
        board and therefore has the SIM_ settings.
    """
    if sim_speedup is None:
        raise SafetyError(
            "The drone did not confirm that it is a simulator "
            "(no answer about the SIM_SPEEDUP setting)."
        )
    if not math.isfinite(sim_speedup) or sim_speedup <= 0:
        raise SafetyError(
            "The drone gave an unclear answer to the simulator check "
            f"(SIM_SPEEDUP = {sim_speedup})."
        )
    if version is None:
        raise SafetyError("The drone did not say what board it runs on.")
    if version.board_version != 0:
        raise SafetyError(
            "The drone runs on a real flight controller "
            f"(board ID {version.board_version >> 16})."
        )
    if version.vendor_id != 0 or version.product_id != 0:
        raise SafetyError("The drone reports USB hardware, so it may be real.")
