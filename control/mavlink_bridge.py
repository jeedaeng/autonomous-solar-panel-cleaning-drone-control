from __future__ import annotations

import logging
from typing import Any

logger = logging.getLogger(__name__)

MAV_COMP_ID_AUTOPILOT1 = 1
MAV_MODE_FLAG_SAFETY_ARMED = 0x80


def _px4_mode_lookup() -> dict[tuple[int, int], str]:
    from pymavlink.mavutil import px4_map

    return {(main, sub): name for name, (_, main, sub) in px4_map.items()}


class MavlinkBridge:
    """Safe Pixhawk/MAVLink bridge.

    Dry-run is the default. Live mode requires explicit configuration and must
    be tested without propellers, in SITL, and under restraint before flight.
    """

    def __init__(self, mavlink_config: dict[str, Any]):
        self.dry_run = bool(mavlink_config.get("dry_run", True))
        self.connection_string = str(mavlink_config.get("connection_string", "udp:127.0.0.1:14550"))
        self.baudrate = int(mavlink_config.get("baudrate", 57600))
        self.master = None
        self._local_position: tuple[float, float, float] | None = None
        self._vertical_speed_mps: float | None = None
        self._distance_sensor_m: float | None = None
        self._armed = False
        self._mode = ""
        self._mode_lookup: dict[tuple[int, int], str] | None = None

    def connect(self) -> None:
        if self.dry_run:
            logger.info("[DRY-RUN] MAVLink connect skipped: %s", self.connection_string)
            return

        from pymavlink import mavutil

        self.master = mavutil.mavlink_connection(self.connection_string, baud=self.baudrate)
        heartbeat = self.master.wait_heartbeat(timeout=10)
        if heartbeat is None:
            # recv_match() returns None (not an exception) on timeout, so a
            # missing heartbeat silently fell through here and we'd hardcode
            # target_system below regardless of whether the vehicle was ever
            # actually heard from.
            raise RuntimeError(
                f"No MAVLink heartbeat received on {self.connection_string} within 10s "
                "(is PX4 SITL / gz sim actually running?)"
            )
        # pymavlink's UDP socket sets SO_REUSEADDR, so more than one process
        # (this script, a diagnostic one-liner, QGroundControl) can bind the
        # same local port at once and the OS splits delivery between them —
        # target_system then reads whichever sender's heartbeat this
        # particular socket happened to catch, which was observed to be 0
        # (no vehicle) as often as 1 (PX4). This is a single-vehicle SITL
        # setup, so pin it to PX4's fixed system id instead of trusting
        # auto-detection. Likewise its command handler only acts on commands
        # addressed to MAV_COMP_ID_AUTOPILOT1 (component 0 is silently
        # dropped, no COMMAND_ACK).
        self.master.target_system = 1
        self.master.target_component = MAV_COMP_ID_AUTOPILOT1
        logger.info("Connected to MAVLink system=%s component=%s", self.master.target_system, self.master.target_component)

    def is_connected(self) -> bool:
        return self.dry_run or self.master is not None

    def send_velocity_setpoint(self, vx: float, vy: float, vz: float, yaw_rate: float = 0.0) -> None:
        if self.dry_run:
            logger.info("[DRY-RUN] velocity setpoint vx=%.3f vy=%.3f vz=%.3f yaw_rate=%.3f", vx, vy, vz, yaw_rate)
            return

        if self.master is None:
            raise RuntimeError("MAVLink is not connected")

        from pymavlink import mavutil

        # Velocity-only BODY_NED setpoint. Confirm frame/sign conventions on the real aircraft.
        type_mask = (1 << 0) | (1 << 1) | (1 << 2) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 10)
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            type_mask,
            0,
            0,
            0,
            vx,
            vy,
            vz,
            0,
            0,
            0,
            0,
            yaw_rate,
        )

    def arm(self) -> None:
        if self.dry_run:
            logger.info("[DRY-RUN] arm")
            return

        if self.master is None:
            raise RuntimeError("MAVLink is not connected")

        from pymavlink import mavutil

        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,
            0, 0, 0, 0, 0, 0,
        )

    def set_mode(self, mode: str) -> None:
        if self.dry_run:
            logger.info("[DRY-RUN] set_mode %s", mode)
            return

        if self.master is None:
            raise RuntimeError("MAVLink is not connected")

        from pymavlink import mavutil
        from pymavlink.mavutil import px4_map

        # mavfile.set_mode() auto-detects APM vs PX4 from whichever HEARTBEAT
        # last landed in self.messages['HEARTBEAT'] — if QGroundControl (or
        # any other GCS) is connected to the same vehicle, its heartbeat can
        # overwrite that cache and mis-dispatch to the ArduPilot mode
        # encoding, which PX4 silently accepts (ACK result=0) without ever
        # actually switching modes. Encode the PX4 mode explicitly instead.
        if mode not in px4_map:
            raise ValueError(f"Unknown PX4 mode '{mode}'")
        base_mode, custom_main_mode, custom_sub_mode = px4_map[mode]
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            base_mode,
            custom_main_mode,
            custom_sub_mode,
            0, 0, 0, 0,
        )

    def send_position_target_local_ned(self, x: float, y: float, altitude_up_m: float) -> None:
        """Send a LOCAL_NED position setpoint. altitude_up_m is up-positive (converted to NED down)."""
        if self.dry_run:
            logger.info("[DRY-RUN] position target x=%.2f y=%.2f alt=%.2f", x, y, altitude_up_m)
            return

        if self.master is None:
            raise RuntimeError("MAVLink is not connected")

        from pymavlink import mavutil

        type_mask = 0b0000111111111000  # position bits only
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            x, y, -altitude_up_m,
            0, 0, 0,
            0, 0, 0,
            0, 0,
        )

    def land(self) -> None:
        # pymavlink's PX4 mode map (mavutil.px4_map) uses "LAND", not the
        # PX4-native "AUTO.LAND" string; the wrong name is silently ignored.
        self.set_mode("LAND")

    def refresh_telemetry(self) -> None:
        """Drain pending MAVLink messages and cache the latest position/sensor readings."""
        if self.dry_run or self.master is None:
            return

        while True:
            message = self.master.recv_match(blocking=False)
            if message is None:
                return
            message_type = message.get_type()
            if message_type == "LOCAL_POSITION_NED":
                self._local_position = (message.x, message.y, -message.z)
                # NED vz is down-positive; flip to match the up-positive
                # altitude convention used everywhere else in this bridge.
                self._vertical_speed_mps = -message.vz
            elif message_type == "DISTANCE_SENSOR":
                self._distance_sensor_m = message.current_distance / 100.0
            elif message_type == "COMMAND_ACK":
                logger.info("COMMAND_ACK command=%s result=%s", message.command, message.result)
            elif message_type == "STATUSTEXT":
                logger.info("STATUSTEXT: %s", message.text)
            elif message_type == "HEARTBEAT":
                self._handle_heartbeat(message)

    def _handle_heartbeat(self, message: Any) -> None:
        from pymavlink import mavutil

        # Other GCS clients (QGroundControl, a stray diagnostic script) can
        # also be heard on this socket and send their own HEARTBEAT with
        # type=MAV_TYPE_GCS / autopilot=MAV_AUTOPILOT_INVALID. Relying on
        # pymavlink's mavfile.flightmode/motors_armed() for mode/armed state
        # meant whichever HEARTBEAT arrived *last* silently overwrote the
        # cache those helpers read from — including a GCS heartbeat that
        # carries no real mode/armed info — which is why "OFFBOARD" would
        # get accepted (COMMAND_ACK result=0) but never actually stick.
        # Decode only genuine vehicle heartbeats ourselves instead.
        if message.type in (
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_TYPE_GIMBAL,
            mavutil.mavlink.MAV_TYPE_ADSB,
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
        ):
            return
        if message.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            return

        self._armed = bool(message.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)

        if self._mode_lookup is None:
            self._mode_lookup = _px4_mode_lookup()
        custom_mode = int(message.custom_mode)
        main_mode = (custom_mode >> 16) & 0xFF
        sub_mode = (custom_mode >> 24) & 0xFF
        self._mode = self._mode_lookup.get((main_mode, sub_mode), "UNKNOWN")

    @property
    def local_position(self) -> tuple[float, float, float] | None:
        return self._local_position

    @property
    def distance_sensor_m(self) -> float | None:
        return self._distance_sensor_m

    @property
    def vertical_speed_mps(self) -> float | None:
        return self._vertical_speed_mps

    @property
    def armed(self) -> bool:
        if self.dry_run:
            return True
        return self._armed

    @property
    def mode(self) -> str:
        if self.dry_run:
            return "OFFBOARD"
        return self._mode

    def send_hold(self) -> None:
        logger.info("send_hold")
        self.send_velocity_setpoint(0.0, 0.0, 0.0, 0.0)

    def send_stop(self) -> None:
        logger.info("send_stop")
        self.send_velocity_setpoint(0.0, 0.0, 0.0, 0.0)

    def send_spray_trigger(self, duration_s: float) -> None:
        if self.dry_run:
            logger.info("[DRY-RUN] spray trigger duration=%.3fs", duration_s)
            return

        # The exact actuator command depends on Pixhawk output mapping
        # (relay, servo PWM, or custom actuator function). Keep live spray
        # disabled until that mapping is configured and bench-tested.
        logger.warning("Live MAVLink spray trigger is not configured. duration=%.3fs", duration_s)

    def close(self) -> None:
        if self.master is not None:
            self.master.close()
            self.master = None
