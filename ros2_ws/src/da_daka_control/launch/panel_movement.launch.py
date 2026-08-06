"""Launch the movement-only panel-patrol bridge with the independent altitude guard.

altitude_guard runs decoupled from panel_movement: it watches Local Z climb
and pose telemetry on its own and requests AUTO.LAND itself if either goes
bad, regardless of what panel_movement's FSM is doing.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Build the panel-movement-only launch description."""
    package_share = get_package_share_directory('da_daka_control')
    panel_movement_config = os.path.join(
        package_share,
        'config',
        'panel_movement.yaml',
    )
    altitude_guard_config = os.path.join(
        package_share,
        'config',
        'altitude_guard.yaml',
    )

    return LaunchDescription(
        [
            Node(
                package='da_daka_control',
                executable='panel_movement',
                name='panel_movement',
                output='screen',
                parameters=[panel_movement_config],
            ),
            Node(
                package='da_daka_control',
                executable='altitude_guard',
                name='altitude_guard',
                output='screen',
                parameters=[altitude_guard_config],
            ),
        ]
    )
