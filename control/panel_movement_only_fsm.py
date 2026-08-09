from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
import math
from typing import Any


class PanelMovementState(Enum):
    INIT = auto()
    PRESTREAM = auto()
    ENTER_OFFBOARD = auto()
    WAIT_HOVER = auto()
    PATROL = auto()
    RETURN_TO_PANEL1 = auto()
    APPROACH_PANEL = auto()
    HOLD_PANEL = auto()
    HANDOFF = auto()
    DONE = auto()


@dataclass(slots=True)
class Telemetry:
    armed: bool
    mode: str
    position_xyz: tuple[float, float, float] | None
    timestamp: float
    vertical_speed_mps: float | None = None


@dataclass(slots=True)
class PanelMovementOutput:
    state: PanelMovementState
    target_x: float
    target_y: float
    target_altitude_m: float
    should_arm: bool = False
    should_offboard: bool = False
    holding_for_qgc: bool = False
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


class PanelMovementFSM:
    """Movement-only extract of PanelMissionFSM: patrol panels 1-4 at
    altitude, then visit each panel in turn and hold position briefly.

    Derived from control/panel_mission_fsm.py (not modified) with the
    distance-sensor feedback loop (DISTANCE_CONTROL), spray (SPRAY), and
    spray-recovery wait (RECOVERY) states removed, leaving only waypoint
    movement (PATROL/APPROACH_PANEL) and a plain position hold (HOLD_PANEL)
    for today's real-airframe move-and-stop bring-up test. No LiDAR/pump
    I/O is referenced anywhere in this file.

    Landing is QGC's job, not this FSM's: there is no LAND state and this
    FSM never requests a mode change to land. After the last panel it enters
    HANDOFF and just holds position, waiting for the QGC operator to take
    over. Because arming/OFFBOARD are all commanded autonomously from the
    companion computer with no RC pilot riding shotgun as a backup, any
    unexpected exit from OFFBOARD while a waypoint is active (PX4 failsafe,
    QGC operator taking manual control, etc.) is treated as "someone else
    has command now": the FSM stops immediately, does not try to re-enter
    OFFBOARD, and goes straight to DONE.

    Climb happens entirely inside OFFBOARD (no PX4 native TAKEOFF mode):
    arm -> prestream a ground-level setpoint -> switch to OFFBOARD -> climb
    to takeoff_altitude_m. This matches the real distance-control mission's
    LocalTakeoffController (see ros2_ws .../distance_controller.py) instead
    of the older AMSL-based /mavros/cmd/takeoff service, which the team hit
    a bug with. `position_xyz[2]` / `takeoff_altitude_m` / `approach_altitude_m`
    are all Local-Z-relative-to-arm, never GPS/AMSL-based — GPS has been
    unreliable, and Local Z is the only altitude reference that has been
    validated stable so far. The bridge feeding Telemetry into this FSM is
    responsible for subtracting the arm-time Local Z baseline before calling
    tick(), exactly like altitude_guard.py's ground-reference latch.

    Pure state machine: it decides targets/actions but performs no MAVLink
    or actuator I/O itself.
    """

    PATROL_ORDER = (1, 2, 3, 4)
    OFFBOARD_ACTIVE_STATES = frozenset(
        {
            PanelMovementState.WAIT_HOVER,
            PanelMovementState.PATROL,
            PanelMovementState.RETURN_TO_PANEL1,
            PanelMovementState.APPROACH_PANEL,
            PanelMovementState.HOLD_PANEL,
            PanelMovementState.HANDOFF,
        }
    )

    def __init__(self, mission_config: dict[str, Any]):
        self.panels: dict[int, tuple[float, float]] = {
            int(number): (float(xy[0]), float(xy[1])) for number, xy in mission_config["panels"].items()
        }
        self.takeoff_altitude_m = float(mission_config.get("takeoff_altitude_m", 2.0))
        self.arrival_tolerance_m = float(mission_config.get("arrival_tolerance_m", 0.3))
        self.approach_altitude_m = float(mission_config.get("approach_altitude_m", 1.0))
        self.hold_duration_s = float(mission_config.get("hold_duration_s", 3.0))

        # Hover-confirmation gate after climbing to takeoff_altitude_m under OFFBOARD.
        self.hover_hold_s = float(mission_config.get("hover_hold_s", 2.0))
        self.hover_altitude_tolerance_m = float(
            mission_config.get("hover_altitude_tolerance_m", self.arrival_tolerance_m)
        )
        self.hover_max_vertical_speed_mps = float(
            mission_config.get("hover_max_vertical_speed_mps", 0.15)
        )
        self.prestream_duration_s = float(mission_config.get("prestream_duration_s", 2.0))

        self.state = PanelMovementState.INIT
        self.patrol_index = 0
        self.panel_index = 1
        self._hover_window = _StableWindow(self.hover_hold_s)
        self._hold_window = _StableWindow(self.hold_duration_s)
        self._prestream_started_s: float | None = None
        self._hold_started_s: float | None = None

    def _target_xy(self) -> tuple[float, float]:
        if self.state in (
            PanelMovementState.INIT,
            PanelMovementState.PRESTREAM,
            PanelMovementState.ENTER_OFFBOARD,
            PanelMovementState.WAIT_HOVER,
        ):
            # Climb straight up over the home position first, same reasoning
            # as panel_mission_fsm.py: targeting panel 1 here made the
            # vehicle drift toward it while still climbing.
            return (0.0, 0.0)
        if self.state == PanelMovementState.PATROL:
            return self.panels[self.PATROL_ORDER[self.patrol_index]]
        if self.state == PanelMovementState.RETURN_TO_PANEL1:
            return self.panels[1]
        return self.panels[self.panel_index]

    def _target_altitude_m(self) -> float:
        if self.state in (
            PanelMovementState.APPROACH_PANEL,
            PanelMovementState.HOLD_PANEL,
            PanelMovementState.HANDOFF,
        ):
            return self.approach_altitude_m
        if self.state in (
            PanelMovementState.INIT,
            PanelMovementState.PRESTREAM,
            PanelMovementState.ENTER_OFFBOARD,
        ):
            # Ground-level setpoint through OFFBOARD entry, so the very
            # first accepted OFFBOARD setpoint doesn't jump straight to the
            # climb target the instant OFFBOARD engages. Climb only starts
            # once OFFBOARD is confirmed and we move into WAIT_HOVER.
            return 0.0
        return self.takeoff_altitude_m

    def _arrived_xy(self, position_xyz: tuple[float, float, float] | None) -> bool:
        if position_xyz is None:
            return False
        target_x, target_y = self._target_xy()
        return math.hypot(position_xyz[0] - target_x, position_xyz[1] - target_y) <= self.arrival_tolerance_m

    def _arrived_altitude(self, position_xyz: tuple[float, float, float] | None) -> bool:
        if position_xyz is None:
            return False
        return abs(position_xyz[2] - self._target_altitude_m()) <= self.arrival_tolerance_m

    def tick(self, telemetry: Telemetry) -> PanelMovementOutput:
        if self.state in self.OFFBOARD_ACTIVE_STATES and telemetry.mode != "OFFBOARD":
            # No RC pilot is backing this up, so the instant OFFBOARD is
            # lost (PX4 failsafe, QGC operator taking over, ...) stop
            # commanding altogether rather than fight to get it back.
            # Landing from here on is QGC's responsibility.
            self.state = PanelMovementState.DONE
            return self._base_output(
                done=True,
                message=f"OFFBOARD lost (mode={telemetry.mode}); handing off to QGC",
            )
        handlers = {
            PanelMovementState.INIT: self._tick_init,
            PanelMovementState.PRESTREAM: self._tick_prestream,
            PanelMovementState.ENTER_OFFBOARD: self._tick_enter_offboard,
            PanelMovementState.WAIT_HOVER: self._tick_wait_hover,
            PanelMovementState.PATROL: self._tick_patrol,
            PanelMovementState.RETURN_TO_PANEL1: self._tick_return_to_panel1,
            PanelMovementState.APPROACH_PANEL: self._tick_approach_panel,
            PanelMovementState.HOLD_PANEL: self._tick_hold_panel,
            PanelMovementState.HANDOFF: self._tick_handoff,
            PanelMovementState.DONE: self._tick_done,
        }
        return handlers[self.state](telemetry)

    def _base_output(self, **overrides: Any) -> PanelMovementOutput:
        target_x, target_y = self._target_xy()
        defaults: dict[str, Any] = dict(
            state=self.state,
            target_x=target_x,
            target_y=target_y,
            target_altitude_m=self._target_altitude_m(),
        )
        defaults.update(overrides)
        return PanelMovementOutput(**defaults)

    def _tick_init(self, telemetry: Telemetry) -> PanelMovementOutput:
        if telemetry.armed:
            self.state = PanelMovementState.PRESTREAM
            self._prestream_started_s = None
            return self._tick_prestream(telemetry)
        return self._base_output(should_arm=True, message="arming")

    def _tick_prestream(self, telemetry: Telemetry) -> PanelMovementOutput:
        if self._prestream_started_s is None:
            self._prestream_started_s = telemetry.timestamp
        if telemetry.timestamp - self._prestream_started_s >= self.prestream_duration_s:
            self.state = PanelMovementState.ENTER_OFFBOARD
            return self._tick_enter_offboard(telemetry)
        return self._base_output(message="prestreaming ground-level offboard setpoints")

    def _tick_enter_offboard(self, telemetry: Telemetry) -> PanelMovementOutput:
        if telemetry.mode == "OFFBOARD":
            self.state = PanelMovementState.WAIT_HOVER
            self._hover_window.reset()
            return self._tick_wait_hover(telemetry)
        return self._base_output(should_offboard=True, message="entering OFFBOARD")

    def _tick_wait_hover(self, telemetry: Telemetry) -> PanelMovementOutput:
        # Climb happens here: _target_altitude_m() is already
        # takeoff_altitude_m in this state, so as soon as OFFBOARD is
        # confirmed the published setpoint pulls the vehicle up.
        if telemetry.position_xyz is None or telemetry.vertical_speed_mps is None:
            self._hover_window.reset()
            return self._base_output(message="waiting for pose/velocity telemetry")
        stable = (
            abs(telemetry.position_xyz[2] - self.takeoff_altitude_m) <= self.hover_altitude_tolerance_m
            and abs(telemetry.vertical_speed_mps) <= self.hover_max_vertical_speed_mps
        )
        if self._hover_window.update(stable, telemetry.timestamp):
            self.state = PanelMovementState.PATROL
            self.patrol_index = 0
            return self._tick_patrol(telemetry)
        return self._base_output(message="climbing to takeoff altitude / waiting for stable hover")

    def _tick_patrol(self, telemetry: Telemetry) -> PanelMovementOutput:
        if self._arrived_xy(telemetry.position_xyz):
            if self.patrol_index < len(self.PATROL_ORDER) - 1:
                self.patrol_index += 1
            else:
                self.state = PanelMovementState.RETURN_TO_PANEL1
                return self._tick_return_to_panel1(telemetry)
        return self._base_output(message=f"patrolling panel {self.PATROL_ORDER[self.patrol_index]}")

    def _tick_return_to_panel1(self, telemetry: Telemetry) -> PanelMovementOutput:
        if self._arrived_xy(telemetry.position_xyz):
            self.panel_index = 1
            self.state = PanelMovementState.APPROACH_PANEL
            return self._tick_approach_panel(telemetry)
        return self._base_output(message="returning to panel 1")

    def _tick_approach_panel(self, telemetry: Telemetry) -> PanelMovementOutput:
        if self._arrived_xy(telemetry.position_xyz) and self._arrived_altitude(telemetry.position_xyz):
            self.state = PanelMovementState.HOLD_PANEL
            self._hold_window.reset()
            self._hold_started_s = None
            return self._tick_hold_panel(telemetry)
        return self._base_output(message=f"approaching panel {self.panel_index}")

    def _tick_hold_panel(self, telemetry: Telemetry) -> PanelMovementOutput:
        # Plain position hold: no distance-sensor feedback, no spray. Just
        # stop at the panel's xy/altitude target for hold_duration_s.
        if self._hold_started_s is None:
            self._hold_started_s = telemetry.timestamp
        if telemetry.timestamp - self._hold_started_s >= self.hold_duration_s:
            self._hold_started_s = None
            return self._advance_past_panel(telemetry)
        return self._base_output(message=f"holding at panel {self.panel_index}")

    def _advance_past_panel(self, telemetry: Telemetry) -> PanelMovementOutput:
        if self.panel_index < 4:
            self.panel_index += 1
            self.state = PanelMovementState.APPROACH_PANEL
            return self._tick_approach_panel(telemetry)
        self.state = PanelMovementState.HANDOFF
        return self._tick_handoff(telemetry)

    def _tick_handoff(self, telemetry: Telemetry) -> PanelMovementOutput:
        # All 4 panels visited. Keep holding the last panel's xy/altitude
        # so the vehicle doesn't drift, but do not request a mode change:
        # landing is commanded manually from QGC from here on.
        return self._base_output(
            holding_for_qgc=True,
            message="panel movement complete; holding position for QGC landing",
        )

    def _tick_done(self, telemetry: Telemetry) -> PanelMovementOutput:
        return self._base_output(done=True, message="mission complete")
