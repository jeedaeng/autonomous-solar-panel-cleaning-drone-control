from __future__ import annotations

import argparse
import logging
from pathlib import Path
import sys
import time

from actuator.pump_control import pump_off, pump_on
from control.mavlink_bridge import MavlinkBridge
from control.panel_mission_fsm import PanelMissionFSM, PanelMissionState, Telemetry
from utils.config_loader import load_config, set_nested
from utils.time_utils import now_s


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "SITL/Gazebo-only 4-panel waypoint patrol-and-clean mission. "
            "Never run together with the ROS 2 Mission Manager or main.py "
            "against the same vehicle."
        )
    )
    parser.add_argument("--config", default="config/params.yaml", help="Path to YAML config")
    parser.add_argument(
        "--live",
        action="store_true",
        help="Actually connect and send MAVLink commands (default is dry-run/log-only)",
    )
    return parser.parse_args()


def main() -> int:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    args = parse_args()
    config = load_config(Path(args.config))
    mission_config = config.get("panel_mission", {})

    if args.live:
        set_nested(mission_config, "mavlink.dry_run", False)

    logging.warning(
        "SITL/Gazebo panel mission only. Do not run this together with the "
        "ROS 2 Mission Manager or main.py against the same vehicle."
    )

    mavlink = MavlinkBridge(mission_config.get("mavlink", {}))
    fsm = PanelMissionFSM(mission_config)
    control_rate_hz = float(mission_config.get("control_rate_hz", 10.0))
    period_s = 1.0 / control_rate_hz

    mavlink.connect()
    try:
        # PX4's HEARTBEAT (armed/mode feedback) arrives at ~1 Hz, far slower
        # than this 10 Hz control loop. Resending ARM/SET_MODE every tick
        # floods PX4 with redundant commands before it can even confirm the
        # previous one, which was observed to prevent OFFBOARD from sticking
        # (it kept reverting to POSCTL). Throttle retries to this interval.
        command_retry_interval_s = 1.0
        last_arm_request_s = -command_retry_interval_s
        last_takeoff_request_s = -command_retry_interval_s
        last_offboard_request_s = -command_retry_interval_s

        pump_is_on = False
        while fsm.state != PanelMissionState.DONE:
            mavlink.refresh_telemetry()
            telemetry = Telemetry(
                armed=mavlink.armed,
                mode=mavlink.mode,
                position_xyz=mavlink.local_position,
                timestamp=now_s(),
                vertical_speed_mps=mavlink.vertical_speed_mps,
            )
            output = fsm.tick(telemetry)

            if (
                output.should_arm
                and not telemetry.armed
                and telemetry.timestamp - last_arm_request_s >= command_retry_interval_s
            ):
                mavlink.arm()
                last_arm_request_s = telemetry.timestamp
            if (
                output.should_takeoff
                and telemetry.mode != "TAKEOFF"
                and telemetry.timestamp - last_takeoff_request_s >= command_retry_interval_s
            ):
                mavlink.set_mode("TAKEOFF")
                last_takeoff_request_s = telemetry.timestamp
            if (
                output.should_offboard
                and telemetry.mode != "OFFBOARD"
                and telemetry.timestamp - last_offboard_request_s >= command_retry_interval_s
            ):
                mavlink.set_mode("OFFBOARD")
                last_offboard_request_s = telemetry.timestamp
            if output.should_land:
                mavlink.land()
            else:
                mavlink.send_position_target_local_ned(
                    output.target_x, output.target_y, output.target_altitude_m
                )

            if output.pump_on and not pump_is_on:
                pump_on()
                pump_is_on = True
            elif not output.pump_on and pump_is_on:
                pump_off()
                pump_is_on = False

            logging.info("[%s] %s", output.state.name, output.message)
            time.sleep(period_s)

        logging.info("Panel mission complete")
    finally:
        mavlink.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
