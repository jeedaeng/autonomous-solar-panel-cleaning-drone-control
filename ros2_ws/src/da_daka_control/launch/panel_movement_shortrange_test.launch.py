"""Launch the movement-only bridge (short-range, low-speed XY test profile)
with the independent altitude guard, tightened to this profile's 1 m ceiling.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Build the short-range XY smoke-test launch description."""
    package_share = get_package_share_directory('da_daka_control')
    panel_movement_config = os.path.join(
        package_share,
        'config',
        'panel_movement_shortrange_test.yaml',
    )
    altitude_guard_config = os.path.join(
        package_share,
        'config',
        'altitude_guard_shortrange_test.yaml',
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
