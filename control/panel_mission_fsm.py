from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
import math
from typing import Any


class PanelMissionState(Enum):
    INIT = auto()
    TAKEOFF = auto()
    WAIT_HOVER = auto()
    CHECK_SENSOR = auto()
    PRESTREAM = auto()
    ENTER_OFFBOARD = auto()
    PATROL = auto()
    RETURN_TO_PANEL1 = auto()
    APPROACH_PANEL = auto()
    DISTANCE_CONTROL = auto()
    SPRAY = auto()
    RECOVERY = auto()
    LAND = auto()
    DONE = auto()


@dataclass(slots=True)
class Telemetry:
    armed: bool
    mode: str
    position_xyz: tuple[float, float, float] | None
    timestamp: float
    vertical_speed_mps: float | None = None


@dataclass(slots=True)
class PanelMissionOutput:
    state: PanelMissionState
    target_x: float
    target_y: float
    target_altitude_m: float
    should_arm: bool = False
    should_takeoff: bool = False
    should_offboard: bool = False
    should_land: bool = False
    pump_on: bool = False
    done: bool = False
    message: str = ""


class _StableWindow:
    """Require a condition to remain true continuously for a duration."""

    def __init__(self, duration_s: float) -> None:
        self.duration_s = duration_s
        self._since: float | None = None

    def reset(self) -> None:
        self._since = None

    def update(self, condition: bool, now_s: float) -> bool:
        if not condition:
            self.reset()
            return False
        if self._since is None:
            self._since = now_s
        return now_s - self._since >= self.duration_s


class PanelMissionFSM:
    """Patrol panels 1-4 at altitude, then approach and spray each in turn.

    Pure state machine: it decides targets/actions but performs no MAVLink or
    actuator I/O itself, matching MissionFSM's command/output separation.

    Takeoff is deliberately NOT done under OFFBOARD: the vehicle arms, climbs
    under PX4's own native TAKEOFF mode, and only switches into OFFBOARD once
    a stable hover is confirmed. Doing the climb itself under OFFBOARD would
    bypass PX4's own hover/altitude safety checks.
    """

    PATROL_ORDER = (1, 2, 3, 4)

    def __init__(self, mission_config: dict[str, Any]):
        self.panels: dict[int, tuple[float, float]] = {
            int(number): (float(xy[0]), float(xy[1])) for number, xy in mission_config["panels"].items()
        }
        self.takeoff_altitude_m = float(mission_config.get("takeoff_altitude_m", 2.0))
        self.arrival_tolerance_m = float(mission_config.get("arrival_tolerance_m", 0.3))
        self.distance_target_m = float(mission_config.get("distance_target_m", 1.0))
        self.spray_duration_s = float(mission_config.get("spray_duration_s", 5.0))
        self.recovery_duration_s = float(mission_config.get("recovery_duration_s", 3.0))
        # Spray/recovery hardware isn't implemented yet; when disabled, each
        # panel visit does distance control only, then moves straight on.
        self.enable_spray = bool(mission_config.get("enable_spray", True))

        # Hover-confirmation gate between native TAKEOFF and OFFBOARD entry.
        self.hover_hold_s = float(mission_config.get("hover_hold_s", 2.0))
        self.hover_altitude_tolerance_m = float(
            mission_config.get("hover_altitude_tolerance_m", self.arrival_tolerance_m)
        )
        self.hover_max_vertical_speed_mps = float(
            mission_config.get("hover_max_vertical_speed_mps", 0.15)
        )
        self.prestream_duration_s = float(mission_config.get("prestream_duration_s", 2.0))

        # Distance-control settling gate: require the measured distance to
        # stay within tolerance continuously before declaring the panel
        # "reached", instead of the old instantaneous single-tick check.
        self.distance_stable_duration_s = float(mission_config.get("distance_stable_duration_s", 3.0))
        self.distance_stable_tolerance_m = float(
            mission_config.get("distance_stable_tolerance_m", self.arrival_tolerance_m)
        )

        self.state = PanelMissionState.INIT
        self.patrol_index = 0
        self.panel_index = 1
        self._hover_window = _StableWindow(self.hover_hold_s)
        self._distance_window = _StableWindow(self.distance_stable_duration_s)
        self._prestream_started_s: float | None = None
        self._spray_started_s: float | None = None
        self._recovery_started_s: float | None = None

    def _target_xy(self) -> tuple[float, float]:
        if self.state in (
            PanelMissionState.INIT,
            PanelMissionState.TAKEOFF,
            PanelMissionState.WAIT_HOVER,
            PanelMissionState.CHECK_SENSOR,
            PanelMissionState.PRESTREAM,
            PanelMissionState.ENTER_OFFBOARD,
        ):
            # Climb straight up over the home position first. Defaulting
            # this to panels[panel_index] (panel 1) made the vehicle drift
            # toward panel 1 while still climbing, so by the time it reached
            # altitude it was already "arrived" and patrol skipped straight
            # to panel 2 without ever visibly stopping at panel 1.
            return (0.0, 0.0)
        if self.state == PanelMissionState.PATROL:
            return self.panels[self.PATROL_ORDER[self.patrol_index]]
        if self.state == PanelMissionState.RETURN_TO_PANEL1:
            return self.panels[1]
        return self.panels[self.panel_index]

    def _target_altitude_m(self) -> float:
        if self.state in (
            PanelMissionState.DISTANCE_CONTROL,
            PanelMissionState.SPRAY,
            PanelMissionState.RECOVERY,
        ):
            return self.distance_target_m
        return self.takeoff_altitude_m

    def _arrived_xy(self, position_xyz: tuple[float, float, float] | None) -> bool:
        if position_xyz is None:
            return False
        target_x, target_y = self._target_xy()
        return math.hypot(position_xyz[0] - target_x, position_xyz[1] - target_y) <= self.arrival_tolerance_m

    def _reached_altitude(self, position_xyz: tuple[float, float, float] | None, target_altitude_m: float) -> bool:
        if position_xyz is None:
            return False
        return abs(position_xyz[2] - target_altitude_m) <= self.arrival_tolerance_m

    def _measured_distance_m(self, position_xyz: tuple[float, float, float] | None) -> float | None:
        """Distance from the vehicle down to the panel surface.

        Stubbed to the vehicle's own altitude for now, since gz_x500 has no
        downward range sensor attached (a real LiDAR/DISTANCE_SENSOR reading
        should replace this directly — everything downstream only depends on
        this one function returning a distance in meters).
        """
        if position_xyz is None:
            return None
        return position_xyz[2]

    def tick(self, telemetry: Telemetry) -> PanelMissionOutput:
        handlers = {
            PanelMissionState.INIT: self._tick_init,
            PanelMissionState.TAKEOFF: self._tick_takeoff,
            PanelMissionState.WAIT_HOVER: self._tick_wait_hover,
            PanelMissionState.CHECK_SENSOR: self._tick_check_sensor,
            PanelMissionState.PRESTREAM: self._tick_prestream,
            PanelMissionState.ENTER_OFFBOARD: self._tick_enter_offboard,
            PanelMissionState.PATROL: self._tick_patrol,
            PanelMissionState.RETURN_TO_PANEL1: self._tick_return_to_panel1,
            PanelMissionState.APPROACH_PANEL: self._tick_approach_panel,
            PanelMissionState.DISTANCE_CONTROL: self._tick_distance_control,
            PanelMissionState.SPRAY: self._tick_spray,
            PanelMissionState.RECOVERY: self._tick_recovery,
            PanelMissionState.LAND: self._tick_land,
            PanelMissionState.DONE: self._tick_done,
        }
        return handlers[self.state](telemetry)

    def _base_output(self, **overrides: Any) -> PanelMissionOutput:
        target_x, target_y = self._target_xy()
        defaults: dict[str, Any] = dict(
            state=self.state,
            target_x=target_x,
            target_y=target_y,
            target_altitude_m=self._target_altitude_m(),
        )
        defaults.update(overrides)
        return PanelMissionOutput(**defaults)

    def _tick_init(self, telemetry: Telemetry) -> PanelMissionOutput:
        if telemetry.armed:
            self.state = PanelMissionState.TAKEOFF
            return self._tick_takeoff(telemetry)
        return self._base_output(should_arm=True, message="arming")

    def _tick_takeoff(self, telemetry: Telemetry) -> PanelMissionOutput:
        if telemetry.mode == "TAKEOFF":
            self.state = PanelMissionState.WAIT_HOVER
            self._hover_window.reset()
            return self._tick_wait_hover(telemetry)
        return self._base_output(should_takeoff=True, message="requesting native takeoff mode")

    def _tick_wait_hover(self, telemetry: Telemetry) -> PanelMissionOutput:
        if telemetry.position_xyz is None or telemetry.vertical_speed_mps is None:
            self._hover_window.reset()
            return self._base_output(message="waiting for pose/velocity telemetry")
        stable = (
            abs(telemetry.position_xyz[2] - self.takeoff_altitude_m) <= self.hover_altitude_tolerance_m
            and abs(telemetry.vertical_speed_mps) <= self.hover_max_vertical_speed_mps
        )
        if self._hover_window.update(stable, telemetry.timestamp):
            self.state = PanelMissionState.CHECK_SENSOR
            return self._tick_check_sensor(telemetry)
        return self._base_output(message="waiting for stable hover")

    def _tick_check_sensor(self, telemetry: Telemetry) -> PanelMissionOutput:
        # Stub for now: no real distance sensor is wired into this FSM yet.
        # A future step should gate this on sensor health before continuing.
        self.state = PanelMissionState.PRESTREAM
        self._prestream_started_s = None
        return self._tick_prestream(telemetry)

    def _tick_prestream(self, telemetry: Telemetry) -> PanelMissionOutput:
        if self._prestream_started_s is None:
            self._prestream_started_s = telemetry.timestamp
        if telemetry.timestamp - self._prestream_started_s >= self.prestream_duration_s:
            self.state = PanelMissionState.ENTER_OFFBOARD
            return self._tick_enter_offboard(telemetry)
        return self._base_output(message="prestreaming offboard setpoints")

    def _tick_enter_offboard(self, telemetry: Telemetry) -> PanelMissionOutput:
        if telemetry.mode == "OFFBOARD":
            self.state = PanelMissionState.PATROL
            self.patrol_index = 0
            return self._tick_patrol(telemetry)
        return self._base_output(should_offboard=True, message="entering OFFBOARD")

    def _tick_patrol(self, telemetry: Telemetry) -> PanelMissionOutput:
        if self._arrived_xy(telemetry.position_xyz):
            if self.patrol_index < len(self.PATROL_ORDER) - 1:
                self.patrol_index += 1
            else:
                self.state = PanelMissionState.RETURN_TO_PANEL1
                return self._tick_return_to_panel1(telemetry)
        return self._base_output(message=f"patrolling panel {self.PATROL_ORDER[self.patrol_index]}")

    def _tick_return_to_panel1(self, telemetry: Telemetry) -> PanelMissionOutput:
        if self._arrived_xy(telemetry.position_xyz):
            self.panel_index = 1
            self.state = PanelMissionState.APPROACH_PANEL
            return self._tick_approach_panel(telemetry)
        return self._base_output(message="returning to panel 1")

    def _tick_approach_panel(self, telemetry: Telemetry) -> PanelMissionOutput:
        if self._arrived_xy(telemetry.position_xyz):
            self.state = PanelMissionState.DISTANCE_CONTROL
            self._distance_window.reset()
            return self._tick_distance_control(telemetry)
        return self._base_output(message=f"approaching panel {self.panel_index}")

    def _tick_distance_control(self, telemetry: Telemetry) -> PanelMissionOutput:
        measured_m = self._measured_distance_m(telemetry.position_xyz)
        in_tolerance = (
            measured_m is not None
            and abs(measured_m - self.distance_target_m) <= self.distance_stable_tolerance_m
        )
        reached = self._distance_window.update(in_tolerance, telemetry.timestamp)
        if reached:
            if not self.enable_spray:
                return self._advance_past_panel(telemetry)
            self.state = PanelMissionState.SPRAY
            self._spray_started_s = telemetry.timestamp
            return self._base_output(pump_on=True, message=f"panel {self.panel_index} spray start")
        distance_text = f"{measured_m:.2f}m" if measured_m is not None else "unknown"
        return self._base_output(message=f"panel {self.panel_index} holding distance ({distance_text})")

    def _tick_spray(self, telemetry: Telemetry) -> PanelMissionOutput:
        if self._spray_started_s is None:
            self._spray_started_s = telemetry.timestamp
        if telemetry.timestamp - self._spray_started_s >= self.spray_duration_s:
            self._spray_started_s = None
            self.state = PanelMissionState.RECOVERY
            self._recovery_started_s = telemetry.timestamp
            return self._base_output(pump_on=False, message=f"panel {self.panel_index} spray done")
        return self._base_output(pump_on=True, message=f"panel {self.panel_index} spraying")

    def _tick_recovery(self, telemetry: Telemetry) -> PanelMissionOutput:
        if self._recovery_started_s is None:
            self._recovery_started_s = telemetry.timestamp
        if telemetry.timestamp - self._recovery_started_s >= self.recovery_duration_s:
            self._recovery_started_s = None
            return self._advance_past_panel(telemetry)
        return self._base_output(message=f"panel {self.panel_index} recovering")

    def _advance_past_panel(self, telemetry: Telemetry) -> PanelMissionOutput:
        if self.panel_index < 4:
            self.panel_index += 1
            self.state = PanelMissionState.APPROACH_PANEL
            return self._tick_approach_panel(telemetry)
        self.state = PanelMissionState.LAND
        return self._tick_land(telemetry)

    def _tick_land(self, telemetry: Telemetry) -> PanelMissionOutput:
        if not telemetry.armed:
            self.state = PanelMissionState.DONE
            return self._tick_done(telemetry)
        return self._base_output(should_land=True, message="landing")

    def _tick_done(self, telemetry: Telemetry) -> PanelMissionOutput:
        return self._base_output(done=True, message="mission complete")
