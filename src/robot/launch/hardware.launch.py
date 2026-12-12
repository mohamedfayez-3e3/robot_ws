import os

from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    robot_pkg = get_package_share_directory(
        'robot'
    )

    calibration_file = os.path.join(
        robot_pkg,
        'config',
        'servo_calibration.yaml'
    )

    esp32_bridge = Node(

        package='robot',

        executable='esp32_bridge.py',

        name='esp32_bridge',

        output='screen',

        parameters=[
            calibration_file,
            {
                'use_sim_time': False
            }
        ]
    )

    return LaunchDescription([
        esp32_bridge
    ])