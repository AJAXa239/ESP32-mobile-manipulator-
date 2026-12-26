
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    teleop_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard_preview',
        output='screen',
        remappings=[
            ('cmd_vel', '/cmd_vel_preview')
        ],
        parameters=[
            {'speed': 0.0},
            {'turn': 0.0},
            {'stamped': False}
        ]
    )

    return LaunchDescription([
        teleop_node
    ])

