"""Diagnose why PX4 rejects arming: dump STATUSTEXT/COMMAND_ACK for a window."""
from __future__ import annotations

import sys
import time

from pymavlink import mavutil


def main() -> int:
    m = mavutil.mavlink_connection("udp:127.0.0.1:14540")
    if m.wait_heartbeat(timeout=8) is None:
        print("no heartbeat received")
        return 1
    m.target_system = 1
    m.target_component = 1

    m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)

    end = time.time() + 8
    while time.time() < end:
        msg = m.recv_match(blocking=False)
        if msg is not None and msg.get_type() in ("STATUSTEXT", "COMMAND_ACK", "SYS_STATUS"):
            print(msg.get_type(), msg.to_dict())
        time.sleep(0.02)
    return 0


if __name__ == "__main__":
    sys.exit(main())
