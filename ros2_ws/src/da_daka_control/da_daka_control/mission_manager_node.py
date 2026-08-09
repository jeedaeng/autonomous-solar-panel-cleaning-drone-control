"""Coordinate the DA-DAKA distance-control flight as a non-blocking FSM."""

import csv
from datetime import datetime
from enum import auto, Enum
import math
from pathlib import Path
import time
from typing import Callable, Dict, IO, Optional

from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import Altitude, ExtendedState, State, SysStatus
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, Range
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import SetBool, Trigger

try:
    # Only present in the Gazebo SITL environment. HaniumJetForce is a
    # simulation-only reaction-force plugin; the real airframe fires the
    # pump through separate GPIO/relay hardware, not this path.
    import gz.transport13 as gz_transport
    from gz.msgs10.boolean_pb2 import Boolean as GzBoolean
except ImportError:
    gz_transport = None
    GzBoolean = None


class MissionState(Enum):
    """Mission states published by name on /mission/state."""

    IDLE = auto()
    PRECHECK = auto()
    ARMING = auto()
    TAKEOFF = auto()
    WAIT_HOVER = auto()
    WAIT_HANDOFF = auto()
    CHECK_SENSOR = auto()
    PRESTREAM_SETPOINT = auto()
    ENABLE_DISTANCE_CONTROL = auto()
    ENTER_OFFBOARD = auto()
    DISTANCE_CONTROL = auto()
    TARGET_HOLD = auto()
    LOITER_HANDOVER = auto()
    AUTO_LAND = auto()
    WAIT_DISARM = auto()
    COMPLETE = auto()
    ABORT = auto()


class StableWindow:
    """Require a condition to remain true continuously for a duration."""

    def __init__(self, duration_s: float) -> None:
        if duration_s <= 0.0:
            raise ValueError('duration_s must be greater than zero')
        self.duration_s = duration_s
        self._since: Optional[float] = None

    def reset(self) -> None:
        """Reset the continuous-condition timer."""
        self._since = None

    def update(self, condition: bool, now_s: float) -> bool:
        """Return true once condition has stayed true for duration_s."""
        if not condition:
            self.reset()
            return False
        if self._since is None:
            self._since = now_s
        return now_s - self._since >= self.duration_s


def status_failures(
    *,
    now_s: float,
    timeout_s: float,
    battery_remaining: Optional[float],
    battery_time_s: Optional[float],
    minimum_battery_remaining: float,
    landed_state: Optional[int],
    extended_state_time_s: Optional[float],
    require_on_ground: bool,
    sensors_enabled: Optional[int],
    sensors_health: Optional[int],
    sys_status_time_s: Optional[float],
    require_enabled_sensors_healthy: bool,
) -> list[str]:
    """Return actionable PX4 status failures for mission gating."""
    failures = []
    if battery_time_s is None or now_s - battery_time_s > timeout_s:
        failures.append('battery telemetry unavailable or stale')
    elif battery_remaining is None:
        failures.append('battery remaining is invalid')
    elif battery_remaining < minimum_battery_remaining:
        failures.append(
            f'battery {battery_remaining:.0%} below '
            f'{minimum_battery_remaining:.0%}'
        )

    if extended_state_time_s is None or (
        now_s - extended_state_time_s > timeout_s
    ):
        failures.append('extended state unavailable or stale')
    elif require_on_ground and landed_state != 1:
        failures.append(f'vehicle is not confirmed on ground ({landed_state})')

    if require_enabled_sensors_healthy:
        if sys_status_time_s is None or now_s - sys_status_time_s > timeout_s:
            failures.append('PX4 system status unavailable or stale')
        elif sensors_enabled is None or sensors_health is None:
            failures.append('PX4 sensor health is unavailable')
        else:
            unhealthy_mask = sensors_enabled & ~sensors_health
            if unhealthy_mask:
                failures.append(
                    f'PX4 enabled sensors unhealthy (mask=0x{unhealthy_mask:x})'
                )
    return failures


class MissionManagerNode(Node):
    """Run the distance-control mission without blocking ROS callbacks."""

    OFFBOARD_CONTROL_STATES = {
        MissionState.DISTANCE_CONTROL,
        MissionState.TARGET_HOLD,
    }
    ACTIVE_STATES = {
        MissionState.PRECHECK,
        MissionState.ARMING,
        MissionState.TAKEOFF,
        MissionState.WAIT_HOVER,
        MissionState.WAIT_HANDOFF,
        MissionState.CHECK_SENSOR,
        MissionState.PRESTREAM_SETPOINT,
        MissionState.ENABLE_DISTANCE_CONTROL,
        MissionState.ENTER_OFFBOARD,
        MissionState.DISTANCE_CONTROL,
        MissionState.TARGET_HOLD,
        MissionState.LOITER_HANDOVER,
        MissionState.AUTO_LAND,
        MissionState.WAIT_DISARM,
    }
    SENSOR_CRITICAL_STATES = {
        MissionState.ARMING,
        MissionState.TAKEOFF,
        MissionState.WAIT_HOVER,
        MissionState.WAIT_HANDOFF,
        MissionState.CHECK_SENSOR,
        MissionState.PRESTREAM_SETPOINT,
        MissionState.ENABLE_DISTANCE_CONTROL,
        MissionState.ENTER_OFFBOARD,
        MissionState.DISTANCE_CONTROL,
        MissionState.TARGET_HOLD,
    }
    ARMED_REQUIRED_STATES = {
        MissionState.TAKEOFF,
        MissionState.WAIT_HOVER,
        MissionState.WAIT_HANDOFF,
        MissionState.CHECK_SENSOR,
        MissionState.PRESTREAM_SETPOINT,
        MissionState.ENABLE_DISTANCE_CONTROL,
        MissionState.ENTER_OFFBOARD,
        MissionState.DISTANCE_CONTROL,
        MissionState.TARGET_HOLD,
        MissionState.LOITER_HANDOVER,
    }

    def __init__(self) -> None:
        super().__init__('mission_manager')
        self._declare_parameters()
        self._load_parameters()

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._state_publisher = self.create_publisher(
            String,
            '/mission/state',
            latched_qos,
        )
        self._result_publisher = self.create_publisher(
            String,
            '/mission/result',
            latched_qos,
        )
        self._start_service = self.create_service(
            Trigger,
            '/mission/start',
            self._start_callback,
        )
        self._abort_service = self.create_service(
            Trigger,
            '/mission/abort',
            self._abort_callback,
        )

        self.create_subscription(
            Range,
            '/distance/filtered',
            self._range_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Bool,
            '/distance_control/enabled',
            self._enabled_callback,
            latched_qos,
        )
        self.create_subscription(
            Bool,
            '/distance_control/target_reached',
            self._target_callback,
            latched_qos,
        )
        self.create_subscription(
            Float32,
            '/distance_control/error',
            self._control_error_callback,
            10,
        )
        self.create_subscription(
            Float32,
            '/distance_control/vertical_speed_cmd',
            self._control_command_callback,
            10,
        )
        self.create_subscription(
            State,
            '/mavros/state',
            self._mavros_state_callback,
            10,
        )
        self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self._pose_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            TwistStamped,
            '/mavros/local_position/velocity_local',
            self._velocity_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Altitude,
            '/mavros/altitude',
            self._altitude_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            BatteryState,
            '/mavros/battery',
            self._battery_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            ExtendedState,
            '/mavros/extended_state',
            self._extended_state_callback,
            10,
        )
        self.create_subscription(
            SysStatus,
            '/mavros/sys_status',
            self._sys_status_callback,
            10,
        )

        self._arming_client = self.create_client(
            CommandBool,
            '/mavros/cmd/arming',
        )
        self._takeoff_client = self.create_client(
            CommandTOL,
            '/mavros/cmd/takeoff',
        )
        self._mode_client = self.create_client(
            SetMode,
            '/mavros/set_mode',
        )
        self._distance_enable_client = self.create_client(
            SetBool,
            '/distance_control/enable',
        )

        self._gz_node = None
        self._gz_spray_pub = None
        if self._enable_gz_spray_trigger:
            if gz_transport is None:
                self.get_logger().warning(
                    'enable_gz_spray_trigger is set but gz-transport '
                    'Python bindings are unavailable; spray trigger disabled'
                )
            else:
                self._gz_node = gz_transport.Node()
                self._gz_spray_pub = self._gz_node.advertise(
                    self._gz_spray_trigger_topic,
                    GzBoolean,
                )

        self._state = MissionState.IDLE
        self._state_entered_s = time.monotonic()
        self._state_retry_count = 0
        self._pending_action: Optional[str] = None
        self._last_action_request_s: Dict[str, float] = {}
        self._action_attempts: Dict[str, int] = {}
        self._takeoff_accepted = False
        self._handoff_triggered = False
        self._was_armed = False
        self._spray_triggered = False
        self._offboard_confirmed_once = False
        self._operator_override_latched = False
        self._operator_override_mode = ''
        self._abort_safe_complete_logged = False
        self._prestream_started_s: Optional[float] = None
        self._distance_control_started_s: Optional[float] = None
        self._target_hold_started_s: Optional[float] = None
        self._abort_reason = ''
        self._mission_started_s: Optional[float] = None
        self._last_log_sample_s = -math.inf
        self._log_file: Optional[IO[str]] = None
        self._log_writer = None
        self._log_path = ''

        self._mavros_received = False
        self._mavros_connected = False
        self._armed = False
        self._mode = ''
        self._distance_enabled = False
        self._target_reached = False
        self._control_error_m: Optional[float] = None
        self._control_command_mps: Optional[float] = None
        self._distance_m: Optional[float] = None
        self._range_min_m = 0.0
        self._range_max_m = 0.0
        self._range_time_s: Optional[float] = None
        self._altitude_m: Optional[float] = None
        self._relative_altitude_m: Optional[float] = None
        self._pose_time_s: Optional[float] = None
        self._vertical_speed_mps: Optional[float] = None
        self._velocity_time_s: Optional[float] = None
        self._home_amsl_m: Optional[float] = None
        self._battery_remaining: Optional[float] = None
        self._battery_time_s: Optional[float] = None
        self._landed_state: Optional[int] = None
        self._extended_state_time_s: Optional[float] = None
        self._sensors_enabled: Optional[int] = None
        self._sensors_health: Optional[int] = None
        self._sys_status_time_s: Optional[float] = None
        self._hover_window = StableWindow(self._hover_hold_s)

        self._timer = self.create_timer(
            1.0 / self._fsm_rate_hz,
            self._tick,
        )
        self._publish_state()
        self._publish_result('IDLE')
        self.get_logger().info(
            'Mission manager ready; call /mission/start to begin'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('takeoff_altitude', 1.1)
        self.declare_parameter('hover_altitude_tolerance', 0.1)
        self.declare_parameter('hover_max_vertical_speed', 0.1)
        self.declare_parameter('hover_hold_duration', 2.0)
        self.declare_parameter('enable_auto_handoff', False)
        self.declare_parameter('handoff_mode', 'AUTO.LOITER')
        # Gazebo-only: fire the HaniumJetForce spray-reaction plugin once
        # the 1 m distance hold is confirmed. No effect on real hardware.
        self.declare_parameter('enable_gz_spray_trigger', False)
        self.declare_parameter('gz_spray_trigger_topic', '/hanium/spray_trigger')
        self.declare_parameter('prestream_duration', 2.0)
        self.declare_parameter('sensor_timeout', 0.3)
        self.declare_parameter('telemetry_timeout', 0.5)
        self.declare_parameter('status_timeout', 2.0)
        self.declare_parameter('minimum_battery_remaining', 0.30)
        self.declare_parameter('require_on_ground_at_start', True)
        self.declare_parameter('require_enabled_sensors_healthy', True)
        self.declare_parameter('distance_control_timeout', 20.0)
        self.declare_parameter('target_hold_confirm_duration', 0.2)
        self.declare_parameter('fsm_rate_hz', 20.0)
        self.declare_parameter('service_retry_interval', 1.0)
        self.declare_parameter('max_retries', 3)
        self.declare_parameter('loiter_mode', 'AUTO.LOITER')
        self.declare_parameter('land_mode', 'AUTO.LAND')
        self.declare_parameter('respect_external_mode_override', True)
        self.declare_parameter('precheck_timeout', 5.0)
        self.declare_parameter('arming_timeout', 5.0)
        self.declare_parameter('takeoff_timeout', 5.0)
        self.declare_parameter('wait_hover_timeout', 15.0)
        self.declare_parameter('wait_handoff_timeout', 15.0)
        self.declare_parameter('check_sensor_timeout', 3.0)
        self.declare_parameter('prestream_timeout', 6.0)
        self.declare_parameter('enable_timeout', 3.0)
        self.declare_parameter('offboard_timeout', 5.0)
        self.declare_parameter('target_hold_timeout', 3.0)
        self.declare_parameter('loiter_timeout', 5.0)
        self.declare_parameter('land_timeout', 5.0)
        self.declare_parameter('wait_disarm_timeout', 30.0)
        self.declare_parameter('abort_timeout', 30.0)
        self.declare_parameter('enable_csv_logging', True)
        self.declare_parameter(
            'log_directory',
            '~/da_daka_logs/distance_mission',
        )
        self.declare_parameter('telemetry_log_rate_hz', 10.0)

    def _load_parameters(self) -> None:
        def value(name: str):
            return self.get_parameter(name).value

        self._takeoff_altitude_m = float(value('takeoff_altitude'))
        self._hover_tolerance_m = float(
            value('hover_altitude_tolerance')
        )
        self._hover_speed_mps = float(value('hover_max_vertical_speed'))
        self._hover_hold_s = float(value('hover_hold_duration'))
        self._enable_auto_handoff = bool(value('enable_auto_handoff'))
        self._handoff_mode = str(value('handoff_mode'))
        self._enable_gz_spray_trigger = bool(value('enable_gz_spray_trigger'))
        self._gz_spray_trigger_topic = str(value('gz_spray_trigger_topic'))
        self._prestream_s = float(value('prestream_duration'))
        self._sensor_timeout_s = float(value('sensor_timeout'))
        self._telemetry_timeout_s = float(value('telemetry_timeout'))
        self._status_timeout_s = float(value('status_timeout'))
        self._minimum_battery_remaining = float(
            value('minimum_battery_remaining')
        )
        self._require_on_ground_at_start = bool(
            value('require_on_ground_at_start')
        )
        self._require_enabled_sensors_healthy = bool(
            value('require_enabled_sensors_healthy')
        )
        self._control_timeout_s = float(
            value('distance_control_timeout')
        )
        self._target_hold_s = float(
            value('target_hold_confirm_duration')
        )
        self._fsm_rate_hz = float(value('fsm_rate_hz'))
        self._request_interval_s = float(value('service_retry_interval'))
        self._max_retries = int(value('max_retries'))
        self._loiter_mode = str(value('loiter_mode'))
        self._land_mode = str(value('land_mode'))
        self._respect_external_mode_override = bool(
            value('respect_external_mode_override')
        )
        self._enable_csv_logging = bool(value('enable_csv_logging'))
        self._log_directory = str(value('log_directory'))
        self._telemetry_log_rate_hz = float(
            value('telemetry_log_rate_hz')
        )
        self._timeouts = {
            MissionState.PRECHECK: float(value('precheck_timeout')),
            MissionState.ARMING: float(value('arming_timeout')),
            MissionState.TAKEOFF: float(value('takeoff_timeout')),
            MissionState.WAIT_HOVER: float(value('wait_hover_timeout')),
            MissionState.WAIT_HANDOFF: float(value('wait_handoff_timeout')),
            MissionState.CHECK_SENSOR: float(
                value('check_sensor_timeout')
            ),
            MissionState.PRESTREAM_SETPOINT: float(
                value('prestream_timeout')
            ),
            MissionState.ENABLE_DISTANCE_CONTROL: float(
                value('enable_timeout')
            ),
            MissionState.ENTER_OFFBOARD: float(
                value('offboard_timeout')
            ),
            MissionState.DISTANCE_CONTROL: self._control_timeout_s,
            MissionState.TARGET_HOLD: float(
                value('target_hold_timeout')
            ),
            MissionState.LOITER_HANDOVER: float(
                value('loiter_timeout')
            ),
            MissionState.AUTO_LAND: float(value('land_timeout')),
            MissionState.WAIT_DISARM: float(
                value('wait_disarm_timeout')
            ),
            MissionState.ABORT: float(value('abort_timeout')),
        }
        positive_values = [
            self._takeoff_altitude_m,
            self._hover_tolerance_m,
            self._hover_hold_s,
            self._prestream_s,
            self._sensor_timeout_s,
            self._telemetry_timeout_s,
            self._status_timeout_s,
            self._control_timeout_s,
            self._fsm_rate_hz,
            self._request_interval_s,
            self._telemetry_log_rate_hz,
        ]
        if any(item <= 0.0 for item in positive_values):
            raise ValueError('mission timing and distance values must be > 0')
        if self._hover_speed_mps < 0.0:
            raise ValueError('hover_max_vertical_speed cannot be negative')
        if not 0.0 <= self._minimum_battery_remaining <= 1.0:
            raise ValueError('minimum_battery_remaining must be within [0, 1]')
        if self._max_retries < 0:
            raise ValueError('max_retries cannot be negative')
        if not self._log_directory:
            raise ValueError('log_directory cannot be empty')

    def _start_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if self._state in self.ACTIVE_STATES or self._armed:
            response.success = False
            response.message = (
                f'mission cannot start from {self._state.name}; '
                f'armed={self._armed}'
            )
            return response
        if self._distance_enabled:
            response.success = False
            response.message = (
                'mission cannot start while distance control is enabled'
            )
            return response
        failures = self._preflight_failures(time.monotonic())
        if failures:
            response.success = False
            response.message = 'preflight failed: ' + '; '.join(failures)
            return response
        self._reset_mission()
        self._open_log()
        self._publish_result(f'RUNNING log={self._log_path}')
        self._transition(MissionState.PRECHECK)
        response.success = True
        response.message = 'mission start accepted'
        return response

    def _abort_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        self._abort('operator requested abort')
        response.success = True
        response.message = 'abort accepted; safe landing sequence active'
        return response

    def _range_callback(self, message: Range) -> None:
        if not math.isfinite(message.range):
            return
        self._distance_m = float(message.range)
        self._range_min_m = float(message.min_range)
        self._range_max_m = float(message.max_range)
        self._range_time_s = time.monotonic()

    def _enabled_callback(self, message: Bool) -> None:
        self._distance_enabled = bool(message.data)

    def _target_callback(self, message: Bool) -> None:
        self._target_reached = bool(message.data)

    def _control_error_callback(self, message: Float32) -> None:
        value = float(message.data)
        if math.isfinite(value):
            self._control_error_m = value

    def _control_command_callback(self, message: Float32) -> None:
        value = float(message.data)
        if math.isfinite(value):
            self._control_command_mps = value

    def _mavros_state_callback(self, message: State) -> None:
        previous_mode = self._mode
        self._mavros_received = True
        self._mavros_connected = bool(message.connected)
        self._armed = bool(message.armed)
        self._mode = str(message.mode)
        if self._armed and not self._was_armed:
            self._handoff_triggered = False
        self._was_armed = self._armed
        if (
            self._respect_external_mode_override
            and self._is_external_land_override(
                self._state,
                previous_mode,
                self._mode,
                self._armed,
                self._land_mode,
            )
        ):
            self._operator_override_latched = True
            self._operator_override_mode = self._mode
            self._abort(
                f'external AUTO.LAND confirmed: '
                f'{previous_mode}->{self._mode}'
            )
            return
        if (
            self._respect_external_mode_override
            and self._is_external_mode_override(
                self._state,
                previous_mode,
                self._mode,
                self._offboard_confirmed_once,
            )
        ):
            self._operator_override_latched = True
            self._operator_override_mode = self._mode
            self._abort(
                f'external PX4 mode override confirmed: '
                f'{previous_mode}->{self._mode}'
            )
            return
        if (
            self._operator_override_latched
            and self._state == MissionState.ABORT
            and self._mode != 'OFFBOARD'
        ):
            self._operator_override_mode = self._mode
            return
        if (
            self._enable_auto_handoff
            and self._state == MissionState.IDLE
            and self._armed
            and self._mode == self._handoff_mode
            and not self._handoff_triggered
        ):
            self._try_auto_handoff()

    def _try_auto_handoff(self) -> None:
        now_s = time.monotonic()
        failures = self._preflight_failures(now_s, require_on_ground=False)
        if failures:
            self.get_logger().warning(
                f'QGC handoff seen in {self._handoff_mode} but not ready: '
                + '; '.join(failures),
                throttle_duration_sec=2.0,
            )
            return
        self._handoff_triggered = True
        self._reset_mission()
        self._open_log()
        self._publish_result(f'RUNNING (handoff) log={self._log_path}')
        self._transition(MissionState.WAIT_HANDOFF)
        self.get_logger().info(
            f'QGC mission handoff detected in {self._handoff_mode}; '
            'taking over for OFFBOARD approach'
        )

    def _pose_callback(self, message: PoseStamped) -> None:
        altitude = float(message.pose.position.z)
        if math.isfinite(altitude):
            self._altitude_m = altitude
            self._pose_time_s = time.monotonic()

    def _velocity_callback(self, message: TwistStamped) -> None:
        speed = float(message.twist.linear.z)
        if math.isfinite(speed):
            self._vertical_speed_mps = speed
            self._velocity_time_s = time.monotonic()

    def _altitude_callback(self, message: Altitude) -> None:
        amsl = float(message.amsl)
        relative = float(message.relative)
        if math.isfinite(amsl) and math.isfinite(relative):
            self._home_amsl_m = amsl - relative
            self._relative_altitude_m = relative

    def _battery_callback(self, message: BatteryState) -> None:
        remaining = float(message.percentage)
        if math.isfinite(remaining) and 0.0 <= remaining <= 1.0:
            self._battery_remaining = remaining
            self._battery_time_s = time.monotonic()

    def _extended_state_callback(self, message: ExtendedState) -> None:
        self._landed_state = int(message.landed_state)
        self._extended_state_time_s = time.monotonic()

    def _sys_status_callback(self, message: SysStatus) -> None:
        self._sensors_enabled = int(message.sensors_enabled)
        self._sensors_health = int(message.sensors_health)
        self._sys_status_time_s = time.monotonic()

    def _reset_mission(self) -> None:
        self._close_log()
        self._pending_action = None
        self._last_action_request_s.clear()
        self._action_attempts.clear()
        self._takeoff_accepted = False
        self._spray_triggered = False
        self._offboard_confirmed_once = False
        self._operator_override_latched = False
        self._operator_override_mode = ''
        self._abort_safe_complete_logged = False
        self._prestream_started_s = None
        self._distance_control_started_s = None
        self._target_hold_started_s = None
        self._abort_reason = ''
        self._hover_window.reset()
        self._mission_started_s = time.monotonic()
        self._last_log_sample_s = -math.inf

    @classmethod
    def _is_external_mode_override(
        cls,
        state: MissionState,
        previous_mode: str,
        current_mode: str,
        offboard_confirmed_once: bool,
    ) -> bool:
        """Return true when PX4 leaves OFFBOARD during active control."""
        return (
            offboard_confirmed_once
            and state in cls.OFFBOARD_CONTROL_STATES
            and previous_mode == 'OFFBOARD'
            and current_mode != 'OFFBOARD'
        )

    @classmethod
    def _is_external_land_override(
        cls,
        state: MissionState,
        previous_mode: str,
        current_mode: str,
        armed: bool,
        land_mode: str,
    ) -> bool:
        """Return true for an operator/PX4 LAND during an active mission."""
        return (
            armed
            and state in cls.ACTIVE_STATES
            and state not in {
                MissionState.AUTO_LAND,
                MissionState.WAIT_DISARM,
            }
            and previous_mode != land_mode
            and current_mode == land_mode
        )

    def _transition(self, next_state: MissionState) -> None:
        if next_state == self._state:
            return
        previous = self._state
        self._state = next_state
        self._state_entered_s = time.monotonic()
        self._state_retry_count = 0
        self._pending_action = None
        self._action_attempts.clear()
        if next_state == MissionState.PRESTREAM_SETPOINT:
            self._prestream_started_s = None
        if next_state == MissionState.DISTANCE_CONTROL:
            if self._distance_control_started_s is None:
                self._distance_control_started_s = time.monotonic()
        if next_state == MissionState.TARGET_HOLD:
            self._target_hold_started_s = None
        self._publish_state()
        self._write_log_row(f'STATE:{previous.name}->{next_state.name}')
        self.get_logger().info(
            f'FSM {previous.name} -> {next_state.name}'
        )

    def _publish_state(self) -> None:
        self._state_publisher.publish(String(data=self._state.name))

    def _publish_result(self, text: str) -> None:
        self._result_publisher.publish(String(data=text))
        self._write_log_row(f'RESULT:{text}')

    def _sensor_healthy(self, now_s: float) -> bool:
        if self._distance_m is None or self._range_time_s is None:
            return False
        if now_s - self._range_time_s > self._sensor_timeout_s:
            return False
        if not math.isfinite(self._distance_m) or self._distance_m <= 0.0:
            return False
        if self._range_min_m > 0.0 and self._distance_m < self._range_min_m:
            return False
        if self._range_max_m > 0.0 and self._distance_m > self._range_max_m:
            return False
        return True

    def _flight_data_healthy(self, now_s: float) -> bool:
        if not self._mavros_received or not self._mavros_connected:
            return False
        if self._pose_time_s is None or self._velocity_time_s is None:
            return False
        return (
            now_s - self._pose_time_s <= self._telemetry_timeout_s
            and now_s - self._velocity_time_s <= self._telemetry_timeout_s
        )

    def _precheck_ready(self, now_s: float) -> bool:
        return not self._preflight_failures(now_s)

    def _preflight_failures(
        self,
        now_s: float,
        require_on_ground: Optional[bool] = None,
    ) -> list[str]:
        if require_on_ground is None:
            require_on_ground = self._require_on_ground_at_start
        failures = []
        if not self._flight_data_healthy(now_s):
            failures.append('MAVROS pose or velocity telemetry unavailable')
        if not self._sensor_healthy(now_s):
            failures.append('distance sensor unavailable or invalid')
        if self._home_amsl_m is None:
            failures.append('home AMSL altitude unavailable')
        failures.extend(
            status_failures(
                now_s=now_s,
                timeout_s=self._status_timeout_s,
                battery_remaining=self._battery_remaining,
                battery_time_s=self._battery_time_s,
                minimum_battery_remaining=self._minimum_battery_remaining,
                landed_state=self._landed_state,
                extended_state_time_s=self._extended_state_time_s,
                require_on_ground=require_on_ground,
                sensors_enabled=self._sensors_enabled,
                sensors_health=self._sensors_health,
                sys_status_time_s=self._sys_status_time_s,
                require_enabled_sensors_healthy=(
                    self._require_enabled_sensors_healthy
                ),
            )
        )
        return failures

    def _inflight_status_failures(self, now_s: float) -> list[str]:
        return status_failures(
            now_s=now_s,
            timeout_s=self._status_timeout_s,
            battery_remaining=self._battery_remaining,
            battery_time_s=self._battery_time_s,
            minimum_battery_remaining=self._minimum_battery_remaining,
            landed_state=self._landed_state,
            extended_state_time_s=self._extended_state_time_s,
            require_on_ground=False,
            sensors_enabled=self._sensors_enabled,
            sensors_health=self._sensors_health,
            sys_status_time_s=self._sys_status_time_s,
            require_enabled_sensors_healthy=(
                self._require_enabled_sensors_healthy
            ),
        )

    def _tick(self) -> None:
        now_s = time.monotonic()
        self._write_periodic_log(now_s)
        if self._state in {MissionState.IDLE, MissionState.COMPLETE}:
            return
        if self._state == MissionState.ABORT:
            self._tick_abort(now_s)
            return

        if (
            self._state in self.ACTIVE_STATES
            and self._state != MissionState.PRECHECK
            and not self._mavros_connected
        ):
            self._abort('MAVROS disconnected')
            return
        if (
            self._state in self.ARMED_REQUIRED_STATES
            and (status_errors := self._inflight_status_failures(now_s))
        ):
            self._abort('PX4 status unhealthy: ' + '; '.join(status_errors))
            return
        if (
            self._state in self.SENSOR_CRITICAL_STATES
            and not self._sensor_healthy(now_s)
        ):
            self._abort('distance sensor timeout or invalid range')
            return
        if (
            self._state in self.ARMED_REQUIRED_STATES
            and not self._armed
        ):
            self._abort(f'vehicle disarmed unexpectedly in {self._state.name}')
            return

        handlers = {
            MissionState.PRECHECK: self._tick_precheck,
            MissionState.ARMING: self._tick_arming,
            MissionState.TAKEOFF: self._tick_takeoff,
            MissionState.WAIT_HOVER: self._tick_wait_hover,
            MissionState.WAIT_HANDOFF: self._tick_wait_handoff,
            MissionState.CHECK_SENSOR: self._tick_check_sensor,
            MissionState.PRESTREAM_SETPOINT: self._tick_prestream,
            MissionState.ENABLE_DISTANCE_CONTROL: self._tick_enable,
            MissionState.ENTER_OFFBOARD: self._tick_offboard,
            MissionState.DISTANCE_CONTROL: self._tick_distance_control,
            MissionState.TARGET_HOLD: self._tick_target_hold,
            MissionState.LOITER_HANDOVER: self._tick_loiter,
            MissionState.AUTO_LAND: self._tick_auto_land,
            MissionState.WAIT_DISARM: self._tick_wait_disarm,
        }
        handler = handlers.get(self._state)
        if handler is not None:
            handler(now_s)
        self._check_state_timeout(now_s)

    def _tick_precheck(self, now_s: float) -> None:
        if self._precheck_ready(now_s):
            self._transition(MissionState.ARMING)

    def _tick_arming(self, _now_s: float) -> None:
        if self._armed:
            self._transition(MissionState.TAKEOFF)
            return
        request = CommandBool.Request()
        request.value = True
        self._request_action(
            'arm',
            self._arming_client,
            request,
            lambda response: bool(response.success),
        )

    def _tick_takeoff(self, _now_s: float) -> None:
        if (
            self._altitude_m is not None
            and self._altitude_m >= self._takeoff_altitude_m - 0.2
        ):
            self._transition(MissionState.WAIT_HOVER)
            return
        if self._takeoff_accepted:
            self._transition(MissionState.WAIT_HOVER)
            return
        request = CommandTOL.Request()
        request.min_pitch = 0.0
        request.yaw = math.nan
        request.latitude = math.nan
        request.longitude = math.nan
        if self._home_amsl_m is None:
            self._abort('home AMSL altitude unavailable for relative takeoff')
            return
        # MAV_CMD_NAV_TAKEOFF expects an absolute global altitude. Keep the
        # ROS parameter relative to home by converting MAVROS AMSL-relative
        # telemetry to the PX4 home AMSL altitude at request time.
        request.altitude = self._home_amsl_m + self._takeoff_altitude_m
        self._request_action(
            'takeoff',
            self._takeoff_client,
            request,
            self._takeoff_response_accepted,
        )

    def _takeoff_response_accepted(self, response) -> bool:
        accepted = bool(response.success)
        self._takeoff_accepted = accepted
        return accepted

    def _tick_wait_hover(self, now_s: float) -> None:
        if (
            self._relative_altitude_m is None
            or self._vertical_speed_mps is None
        ):
            self._hover_window.reset()
            return
        stable = (
            abs(self._relative_altitude_m - self._takeoff_altitude_m)
            <= self._hover_tolerance_m
            and abs(self._vertical_speed_mps) <= self._hover_speed_mps
        )
        if self._hover_window.update(stable, now_s):
            self._transition(MissionState.CHECK_SENSOR)

    def _tick_wait_handoff(self, now_s: float) -> None:
        # QGC's AUTO.MISSION already flew and positioned the vehicle, so
        # unlike _tick_wait_hover this does not re-check a specific
        # altitude target - only that the vehicle has settled (low vertical
        # speed) and QGC hasn't already moved on to another mode.
        if self._mode != self._handoff_mode:
            self._abort(
                f'handoff mode lost before OFFBOARD entry (mode={self._mode})'
            )
            return
        if self._vertical_speed_mps is None:
            self._hover_window.reset()
            return
        stable = abs(self._vertical_speed_mps) <= self._hover_speed_mps
        if self._hover_window.update(stable, now_s):
            self._transition(MissionState.CHECK_SENSOR)

    def _tick_check_sensor(self, now_s: float) -> None:
        if self._sensor_healthy(now_s):
            self._transition(MissionState.PRESTREAM_SETPOINT)

    def _tick_prestream(self, now_s: float) -> None:
        if not self._distance_enabled:
            self._prestream_started_s = None
            request = SetBool.Request()
            request.data = True
            self._request_action(
                'distance_enable',
                self._distance_enable_client,
                request,
                lambda response: bool(response.success),
            )
            return
        if self._prestream_started_s is None:
            self._prestream_started_s = now_s
            self.get_logger().info(
                'Distance controller confirmed enabled; prestream started'
            )
        if now_s - self._prestream_started_s >= self._prestream_s:
            self._transition(MissionState.ENABLE_DISTANCE_CONTROL)

    def _tick_enable(self, _now_s: float) -> None:
        if self._distance_enabled:
            self._transition(MissionState.ENTER_OFFBOARD)
            return
        request = SetBool.Request()
        request.data = True
        self._request_action(
            'distance_enable',
            self._distance_enable_client,
            request,
            lambda response: bool(response.success),
        )

    def _tick_offboard(self, _now_s: float) -> None:
        if self._mode == 'OFFBOARD':
            self._offboard_confirmed_once = True
            self._distance_control_started_s = time.monotonic()
            self._transition(MissionState.DISTANCE_CONTROL)
            return
        if (
            self._respect_external_mode_override
            and self._mode == self._land_mode
        ):
            self._operator_override_latched = True
            self._operator_override_mode = self._mode
            self._abort(
                'external AUTO.LAND confirmed before OFFBOARD entry'
            )
            return
        self._request_mode('OFFBOARD')

    def _tick_distance_control(self, now_s: float) -> None:
        if not self._distance_enabled:
            self._abort('distance controller unexpectedly disabled')
            return
        if self._mode != 'OFFBOARD':
            self._operator_override_latched = (
                self._respect_external_mode_override
            )
            self._operator_override_mode = self._mode
            self._abort(
                f'OFFBOARD lost; respecting actual mode={self._mode}'
            )
            return
        if (
            self._distance_control_started_s is not None
            and now_s - self._distance_control_started_s
            > self._control_timeout_s
        ):
            self._abort('distance control exceeded 20 second timeout')
            return
        if self._target_reached:
            self._transition(MissionState.TARGET_HOLD)

    def _tick_target_hold(self, now_s: float) -> None:
        if self._mode != 'OFFBOARD':
            self._operator_override_latched = (
                self._respect_external_mode_override
            )
            self._operator_override_mode = self._mode
            self._abort(
                f'OFFBOARD lost during target hold; '
                f'respecting actual mode={self._mode}'
            )
            return
        if not self._target_reached:
            self._target_hold_started_s = None
            self._transition(MissionState.DISTANCE_CONTROL)
            return
        if self._target_hold_started_s is None:
            self._target_hold_started_s = now_s
        if now_s - self._target_hold_started_s >= self._target_hold_s:
            self._trigger_spray_burst()
            self._transition(MissionState.LOITER_HANDOVER)

    def _tick_loiter(self, _now_s: float) -> None:
        if self._mode != self._loiter_mode:
            self._request_mode(self._loiter_mode)
            return
        if self._distance_enabled:
            self._request_distance_enable(False, 'distance_disable')
            return
        self._transition(MissionState.AUTO_LAND)

    def _tick_auto_land(self, _now_s: float) -> None:
        if self._mode == self._land_mode:
            self._transition(MissionState.WAIT_DISARM)
            return
        self._request_mode(self._land_mode)

    def _tick_wait_disarm(self, _now_s: float) -> None:
        if self._armed:
            return
        self._transition(MissionState.COMPLETE)
        self._publish_result(f'SUCCESS log={self._log_path}')
        self._close_log()
        self.get_logger().info('Mission complete; vehicle disarmed')

    def _trigger_spray_burst(self) -> None:
        """Fire the Gazebo HaniumJetForce plugin once, SITL-only."""
        if self._spray_triggered:
            return
        self._spray_triggered = True
        self._write_log_row('SPRAY_TRIGGER')
        if self._gz_spray_pub is None:
            return
        message = GzBoolean()
        message.data = True
        self._gz_spray_pub.publish(message)
        self.get_logger().info(
            f'Spray-reaction burst triggered on {self._gz_spray_trigger_topic}'
        )

    def _request_mode(self, mode: str) -> None:
        request = SetMode.Request()
        request.base_mode = 0
        request.custom_mode = mode
        self._request_action(
            f'mode:{mode}',
            self._mode_client,
            request,
            lambda response: bool(response.mode_sent),
        )

    def _request_distance_enable(self, enabled: bool, action: str) -> None:
        request = SetBool.Request()
        request.data = enabled
        self._request_action(
            action,
            self._distance_enable_client,
            request,
            lambda response: bool(response.success),
        )

    def _request_action(
        self,
        action: str,
        client,
        request,
        accepted: Callable[[object], bool],
    ) -> None:
        now_s = time.monotonic()
        if self._pending_action is not None:
            return
        last_request = self._last_action_request_s.get(action, -math.inf)
        if now_s - last_request < self._request_interval_s:
            return
        attempts = self._action_attempts.get(action, 0)
        if attempts >= self._max_retries + 1:
            self._abort(f'{action} exceeded retry limit')
            return
        if not client.service_is_ready():
            self._last_action_request_s[action] = now_s
            self._action_attempts[action] = attempts + 1
            self.get_logger().warning(f'{action} service unavailable')
            return

        self._pending_action = action
        self._last_action_request_s[action] = now_s
        self._action_attempts[action] = attempts + 1
        future = client.call_async(request)
        future.add_done_callback(
            lambda completed: self._action_done(
                action,
                completed,
                accepted,
            )
        )
        self.get_logger().info(
            f'Requested {action} '
            f'(attempt {self._action_attempts[action]})'
        )

    def _action_done(
        self,
        action: str,
        future,
        accepted: Callable[[object], bool],
    ) -> None:
        if self._pending_action == action:
            self._pending_action = None
        try:
            response = future.result()
        except Exception as error:  # pragma: no cover - transport failure
            self.get_logger().error(f'{action} service error: {error}')
            return
        if not accepted(response):
            self.get_logger().warning(
                f'{action} request rejected; waiting for state/retry'
            )

    def _check_state_timeout(self, now_s: float) -> None:
        timeout_s = self._timeouts.get(self._state)
        if timeout_s is None:
            return
        if now_s - self._state_entered_s <= timeout_s:
            return
        if self._state == MissionState.DISTANCE_CONTROL:
            self._abort('distance control exceeded 20 second timeout')
            return
        if self._state_retry_count < self._max_retries:
            self._state_retry_count += 1
            self._state_entered_s = now_s
            self._pending_action = None
            self._action_attempts.clear()
            self._hover_window.reset()
            self.get_logger().warning(
                f'{self._state.name} timeout; '
                f'retry {self._state_retry_count}/{self._max_retries}'
            )
            return
        self._abort(
            f'{self._state.name} timed out after '
            f'{self._max_retries} retries'
        )

    def _abort(self, reason: str) -> None:
        if self._state == MissionState.ABORT:
            return
        self._abort_reason = reason
        self._transition(MissionState.ABORT)
        self._publish_result(
            f'ABORTED: {reason}; log={self._log_path}'
        )
        self.get_logger().error(f'Mission abort: {reason}')

    def _tick_abort(self, now_s: float) -> None:
        if not self._armed:
            if self._distance_enabled:
                self._request_distance_enable(
                    False,
                    'abort_distance_disable',
                )
                return
            if not self._abort_safe_complete_logged:
                self._write_log_row('ABORT_SAFE_COMPLETE')
                self._abort_safe_complete_logged = True
            self._close_log()
            return

        if (
            self._respect_external_mode_override
            and self._operator_override_latched
            and self._mode != 'OFFBOARD'
        ):
            # PX4 has already confirmed the QGC/RC/failsafe-selected mode.
            # Never fight that mode or re-enter OFFBOARD. Setpoints may stop
            # only after the non-OFFBOARD state has been observed here.
            if self._distance_enabled:
                self._request_distance_enable(
                    False,
                    'override_distance_disable',
                )
                return
            if not self._abort_safe_complete_logged:
                self._write_log_row(
                    f'EXTERNAL_MODE_OVERRIDE:{self._operator_override_mode}'
                )
                self._publish_result(
                    'ABORTED: external mode override retained; '
                    f'mode={self._operator_override_mode}; '
                    'operator/PX4 owns recovery'
                )
                self._abort_safe_complete_logged = True
            return

        if self._mode != self._land_mode:
            self._request_mode(self._land_mode)
            return

        # Keep OFFBOARD setpoints alive until PX4 confirms AUTO.LAND.
        if self._distance_enabled:
            self._request_distance_enable(
                False,
                'abort_distance_disable',
            )

        timeout_s = self._timeouts[MissionState.ABORT]
        if now_s - self._state_entered_s > timeout_s:
            self.get_logger().error(
                'ABORT timeout: AUTO.LAND remains active; '
                'use QGC/RC emergency procedure'
            )
            self._state_entered_s = now_s

    def _open_log(self) -> None:
        if not self._enable_csv_logging:
            self._log_path = 'disabled'
            return
        directory = Path(self._log_directory).expanduser()
        directory.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        path = directory / f'distance_mission_{timestamp}.csv'
        self._log_file = path.open('x', newline='', encoding='utf-8')
        self._log_writer = csv.writer(self._log_file)
        self._log_path = str(path)
        self._log_writer.writerow(
            [
                'wall_time',
                'elapsed_s',
                'event',
                'mission_state',
                'mavros_connected',
                'armed',
                'px4_mode',
                'distance_m',
                'control_error_m',
                'vertical_speed_command_mps',
                'altitude_m',
                'relative_altitude_m',
                'vertical_speed_mps',
                'distance_enabled',
                'target_reached',
                'operator_override_latched',
                'operator_override_mode',
            ]
        )
        self._log_file.flush()
        self.get_logger().info(f'Mission CSV log: {self._log_path}')

    def _write_periodic_log(self, now_s: float) -> None:
        period_s = 1.0 / self._telemetry_log_rate_hz
        if now_s - self._last_log_sample_s < period_s:
            return
        self._last_log_sample_s = now_s
        self._write_log_row('')

    @staticmethod
    def _optional_number(value: Optional[float]):
        if value is None:
            return ''
        return f'{value:.6f}'

    def _write_log_row(self, event: str) -> None:
        if self._log_writer is None or self._log_file is None:
            return
        now_s = time.monotonic()
        elapsed_s = (
            now_s - self._mission_started_s
            if self._mission_started_s is not None
            else 0.0
        )
        self._log_writer.writerow(
            [
                datetime.now().astimezone().isoformat(timespec='milliseconds'),
                f'{elapsed_s:.3f}',
                event,
                self._state.name,
                self._mavros_connected,
                self._armed,
                self._mode,
                self._optional_number(self._distance_m),
                self._optional_number(self._control_error_m),
                self._optional_number(self._control_command_mps),
                self._optional_number(self._altitude_m),
                self._optional_number(self._relative_altitude_m),
                self._optional_number(self._vertical_speed_mps),
                self._distance_enabled,
                self._target_reached,
                self._operator_override_latched,
                self._operator_override_mode,
            ]
        )
        self._log_file.flush()

    def _close_log(self) -> None:
        if self._log_file is None:
            return
        self._log_file.flush()
        self._log_file.close()
        self._log_file = None
        self._log_writer = None


def main(args=None) -> None:
    """Run the mission manager node."""
    rclpy.init(args=args)
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._close_log()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
