"""Bridge control/panel_movement_only_fsm.py to MAVROS for a real-airframe test.

Movement-only bring-up flight: arm, climb under OFFBOARD to a Local-Z
altitude, patrol panels 1-4, approach+hold each panel in turn, then hold
position for QGC to land manually. No LiDAR distance control, no spray -
see control/panel_movement_only_fsm.py for what was deliberately left out
and why.

GPS/XY position has not been validated as stable yet, only Local Z has, so
every altitude value fed into the FSM is Local-Z-relative-to-arm, captured
the same way altitude_guard.py latches its ground reference - never
GPS/AMSL.
"""

import math
from pathlib import Path
import sys
import time
from typing import Optional

from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, State
from mavros_msgs.srv import CommandBool, SetMode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

# control/ lives at the repo root, one level above ros2_ws/, and is not
# installed as a ROS package - import it directly like the ROS2 unit tests
# do for control/mission_fsm.py.
REPO_ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO_ROOT))

from control.panel_movement_only_fsm import (  # noqa: E402
    PanelMovementFSM,
    PanelMovementState,
    Telemetry,
)


class PanelMovementNode(Node):
    """Tick PanelMovementFSM against live MAVROS telemetry and setpoints."""

    LANDED_STATE_ON_GROUND = 1

    def __init__(self) -> None:
        super().__init__('panel_movement')
        self._declare_parameters()
        panels = {
            1: (self._panel1_x, self._panel1_y),
            2: (self._panel2_x, self._panel2_y),
            3: (self._panel3_x, self._panel3_y),
            4: (self._panel4_x, self._panel4_y),
        }
        self._fsm = PanelMovementFSM(
            {
                'panels': panels,
                'takeoff_altitude_m': self._takeoff_altitude_m,
                'arrival_tolerance_m': self._arrival_tolerance_m,
                'approach_altitude_m': self._approach_altitude_m,
                'hold_duration_s': self._hold_duration_s,
                'hover_hold_s': self._hover_hold_s,
                'hover_altitude_tolerance_m': self._hover_altitude_tolerance_m,
                'hover_max_vertical_speed_mps': self._hover_max_vertical_speed_mps,
                'prestream_duration_s': self._prestream_duration_s,
            }
        )

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._state_publisher = self.create_publisher(
            String,
            '/panel_movement/state',
            latched_qos,
        )
        self._setpoint_publisher = self.create_publisher(
            PoseStamped,
            '/mavros/setpoint_position/local',
            10,
        )

        self.create_subscription(State, '/mavros/state', self._state_callback, 10)
        self.create_subscription(
            ExtendedState,
            '/mavros/extended_state',
            self._extended_state_callback,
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

        self._arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self._mode_client = self.create_client(SetMode, '/mavros/set_mode')

        self._connected = False
        self._armed = False
        self._was_armed = False
        self._mode = ''
        self._landed_state: Optional[int] = None
        self._latest_raw_z_m: Optional[float] = None
        self._ground_z_m: Optional[float] = None
        self._launch_z_m: Optional[float] = None
        self._latest_xy: Optional[tuple[float, float]] = None
        self._latest_orientation = None
        self._pose_time_s: Optional[float] = None
        self._vertical_speed_mps: Optional[float] = None
        self._velocity_time_s: Optional[float] = None

        self._pending_action: Optional[str] = None
        self._last_action_request_s: dict[str, float] = {}
        self._last_message = ''

        self._timer = self.create_timer(1.0 / self._tick_rate_hz, self._tick)
        self.get_logger().info(
            'Panel movement bridge ready; waiting for a valid Local Z '
            'ground reference before arming is permitted'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('panel1_x', 0.0)
        self.declare_parameter('panel1_y', 3.0)
        self.declare_parameter('panel2_x', 3.0)
        self.declare_parameter('panel2_y', 3.0)
        self.declare_parameter('panel3_x', 3.0)
        self.declare_parameter('panel3_y', 0.0)
        self.declare_parameter('panel4_x', 0.0)
        self.declare_parameter('panel4_y', 0.0)
        self.declare_parameter('takeoff_altitude_m', 2.0)
        self.declare_parameter('approach_altitude_m', 1.0)
        self.declare_parameter('arrival_tolerance_m', 0.3)
        self.declare_parameter('hold_duration_s', 3.0)
        self.declare_parameter('hover_hold_s', 2.0)
        self.declare_parameter('hover_altitude_tolerance_m', 0.3)
        self.declare_parameter('hover_max_vertical_speed_mps', 0.15)
        self.declare_parameter('prestream_duration_s', 2.0)
        self.declare_parameter('tick_rate_hz', 20.0)
        self.declare_parameter('telemetry_timeout_s', 0.5)
        self.declare_parameter('service_retry_interval_s', 1.0)

        def value(name: str):
            return self.get_parameter(name).value

        self._panel1_x = float(value('panel1_x'))
        self._panel1_y = float(value('panel1_y'))
        self._panel2_x = float(value('panel2_x'))
        self._panel2_y = float(value('panel2_y'))
        self._panel3_x = float(value('panel3_x'))
        self._panel3_y = float(value('panel3_y'))
        self._panel4_x = float(value('panel4_x'))
        self._panel4_y = float(value('panel4_y'))
        self._takeoff_altitude_m = float(value('takeoff_altitude_m'))
        self._approach_altitude_m = float(value('approach_altitude_m'))
        self._arrival_tolerance_m = float(value('arrival_tolerance_m'))
        self._hold_duration_s = float(value('hold_duration_s'))
        self._hover_hold_s = float(value('hover_hold_s'))
        self._hover_altitude_tolerance_m = float(value('hover_altitude_tolerance_m'))
        self._hover_max_vertical_speed_mps = float(value('hover_max_vertical_speed_mps'))
        self._prestream_duration_s = float(value('prestream_duration_s'))
        self._tick_rate_hz = float(value('tick_rate_hz'))
        self._telemetry_timeout_s = float(value('telemetry_timeout_s'))
        self._request_interval_s = float(value('service_retry_interval_s'))

    def _state_callback(self, message: State) -> None:
        self._connected = bool(message.connected)
        self._armed = bool(message.armed)
        self._mode = str(message.mode)
        if self._armed and not self._was_armed:
            if self._ground_z_m is not None:
                self._launch_z_m = self._ground_z_m
                self.get_logger().info(
                    f'Launch Local Z reference latched at {self._launch_z_m:.3f} m'
                )
            else:
                self.get_logger().error(
                    'Armed without a valid Local Z ground reference; '
                    'altitude comparisons will be wrong until this is fixed'
                )
        elif self._was_armed and not self._armed:
            self._launch_z_m = None
        self._was_armed = self._armed

    def _extended_state_callback(self, message: ExtendedState) -> None:
        self._landed_state = int(message.landed_state)
        self._capture_ground_reference()

    def _pose_callback(self, message: PoseStamped) -> None:
        raw_z = float(message.pose.position.z)
        if not math.isfinite(raw_z):
            return
        self._latest_raw_z_m = raw_z
        self._latest_xy = (
            float(message.pose.position.x),
            float(message.pose.position.y),
        )
        self._latest_orientation = message.pose.orientation
        self._pose_time_s = time.monotonic()
        self._capture_ground_reference()

    def _velocity_callback(self, message: TwistStamped) -> None:
        speed = float(message.twist.linear.z)
        if math.isfinite(speed):
            self._vertical_speed_mps = speed
            self._velocity_time_s = time.monotonic()

    def _capture_ground_reference(self) -> None:
        # Same convention as altitude_guard.py: only trust a ground sample
        # while disarmed and PX4 confirms the vehicle is actually landed.
        if (
            not self._armed
            and self._landed_state == self.LANDED_STATE_ON_GROUND
            and self._latest_raw_z_m is not None
        ):
            self._ground_z_m = self._latest_raw_z_m

    def _relative_position_xyz(self) -> Optional[tuple[float, float, float]]:
        if self._latest_xy is None or self._latest_raw_z_m is None:
            return None
        if self._launch_z_m is None:
            return None
        x, y = self._latest_xy
        return (x, y, self._latest_raw_z_m - self._launch_z_m)

    def _telemetry_healthy(self, now_s: float) -> bool:
        if self._pose_time_s is None or self._velocity_time_s is None:
            return False
        return (
            now_s - self._pose_time_s <= self._telemetry_timeout_s
            and now_s - self._velocity_time_s <= self._telemetry_timeout_s
        )

    def _tick(self) -> None:
        now_s = time.monotonic()
        if not self._connected:
            return
        if not self._telemetry_healthy(now_s):
            self.get_logger().warning(
                'Pose/velocity telemetry stale; holding last setpoint, no new FSM tick',
                throttle_duration_sec=2.0,
            )
            return

        telemetry = Telemetry(
            armed=self._armed,
            mode=self._mode,
            position_xyz=self._relative_position_xyz(),
            timestamp=now_s,
            vertical_speed_mps=self._vertical_speed_mps,
        )
        output = self._fsm.tick(telemetry)
        self._publish_state(output.state.name)
        if output.message != self._last_message:
            self.get_logger().info(f'{output.state.name}: {output.message}')
            self._last_message = output.message

        if output.should_arm and not self._armed:
            if self._launch_z_m is None and self._ground_z_m is None:
                self.get_logger().warning(
                    'FSM wants to arm but no Local Z ground reference yet; withholding arm request',
                    throttle_duration_sec=2.0,
                )
            else:
                self._request_arm(now_s)
        if output.should_offboard and self._mode != 'OFFBOARD':
            self._request_offboard(now_s)

        if self._fsm.state != PanelMovementState.INIT:
            self._publish_setpoint(output.target_x, output.target_y, output.target_altitude_m)

        if output.done:
            self.get_logger().info(f'Panel movement bridge done: {output.message}')

    def _publish_setpoint(self, target_x: float, target_y: float, target_altitude_m: float) -> None:
        if self._launch_z_m is None:
            return
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.pose.position.x = target_x
        message.pose.position.y = target_y
        message.pose.position.z = self._launch_z_m + target_altitude_m
        if self._latest_orientation is not None:
            # Hold whatever yaw the vehicle already has - this bridge never
            # commands a heading change.
            message.pose.orientation = self._latest_orientation
        else:
            message.pose.orientation.w = 1.0
        self._setpoint_publisher.publish(message)

    def _publish_state(self, state_name: str) -> None:
        self._state_publisher.publish(String(data=state_name))

    def _request_arm(self, now_s: float) -> None:
        request = CommandBool.Request()
        request.value = True
        self._request_action('arm', self._arming_client, request, now_s)

    def _request_offboard(self, now_s: float) -> None:
        request = SetMode.Request()
        request.base_mode = 0
        request.custom_mode = 'OFFBOARD'
        self._request_action('offboard', self._mode_client, request, now_s)

    def _request_action(self, action: str, client, request, now_s: float) -> None:
        if self._pending_action is not None:
            return
        last_request = self._last_action_request_s.get(action, -math.inf)
        if now_s - last_request < self._request_interval_s:
            return
        if not client.service_is_ready():
            self._last_action_request_s[action] = now_s
            self.get_logger().warning(f'{action} service unavailable', throttle_duration_sec=2.0)
            return
        self._pending_action = action
        self._last_action_request_s[action] = now_s
        future = client.call_async(request)
        future.add_done_callback(lambda completed: self._action_done(action, completed))
        self.get_logger().info(f'Requested {action}')

    def _action_done(self, action: str, future) -> None:
        if self._pending_action == action:
            self._pending_action = None
        try:
            future.result()
        except Exception as error:  # pragma: no cover - transport failure
            self.get_logger().error(f'{action} service error: {error}')


def main(args=None) -> None:
    """Run the panel-movement bridge node."""
    rclpy.init(args=args)
    node = PanelMovementNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
