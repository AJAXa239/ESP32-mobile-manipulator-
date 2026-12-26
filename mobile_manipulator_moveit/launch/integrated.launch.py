from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

import os


def generate_launch_description():

    moveit_package = get_package_share_directory(
        'mobile_manipulator_moveit'
    )

    moveit_launch_file = os.path.join(
        moveit_package,
        'launch',
        'moveit.launch.py'
    )

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(moveit_launch_file)
    )

    bridge_node = Node(
        package='mobile_manipulator_bridge',
        executable='bridge_node',
        name='mobile_manipulator_bridge',
        output='screen',
        parameters=[
            {'enable_hardware_output': False}
        ]
    )

    return LaunchDescription([
        moveit_launch,
        bridge_node
    ])
