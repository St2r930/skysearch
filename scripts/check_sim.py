"""Print live position and battery data from the simulator. Never arms or flies.

Run scripts/start_sim.sh first, then: uv run scripts/check_sim.py
"""

import time

from pymavlink import mavutil

ADDRESS = "tcp:127.0.0.1:5760"
GPS_TIMEOUT_S = 60
LINES_TO_PRINT = 5


def main():
    link = mavutil.mavlink_connection(ADDRESS)
    if link.wait_heartbeat(timeout=30) is None:
        raise SystemExit("No heartbeat: is the simulator running?")
    print(f"Connected to vehicle {link.target_system}, mode {link.flightmode}")

    # Ask the drone to send its data twice per second.
    link.mav.request_data_stream_send(
        link.target_system, link.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 2, 1,
    )

    # The drone needs a moment to work out where it is, like a phone after start.
    deadline = time.monotonic() + GPS_TIMEOUT_S
    while True:
        link.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
        position = link.messages.get("GLOBAL_POSITION_INT")
        gps = link.messages.get("GPS_RAW_INT")
        if position and position.lat != 0 and gps and gps.fix_type >= 3:
            break
        if time.monotonic() > deadline:
            raise SystemExit("No GPS position received in time.")

    for _ in range(LINES_TO_PRINT):
        position = link.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
        battery = link.recv_match(type="SYS_STATUS", blocking=True, timeout=5)
        if position is None or battery is None:
            raise SystemExit("The simulator stopped sending data.")
        gps = link.messages["GPS_RAW_INT"]
        # MAVLink sends whole numbers, so convert them to normal units.
        print(
            f"lat {position.lat / 1e7:.7f}  lon {position.lon / 1e7:.7f}  "
            f"height {position.relative_alt / 1000:.2f} m  "
            f"sea level {position.alt / 1000:.1f} m  "
            f"satellites {gps.satellites_visible}  "
            f"battery {battery.voltage_battery / 1000:.2f} V  "
            f"{battery.current_battery / 100:.2f} A  {battery.battery_remaining}%"
        )
    print("Motors armed:", bool(link.motors_armed()))


if __name__ == "__main__":
    main()
