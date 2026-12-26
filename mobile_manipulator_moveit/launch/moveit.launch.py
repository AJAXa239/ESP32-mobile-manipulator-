
import os
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # Package locations
    description_pkg = get_package_share_directory(
        'mobile_manipulator_description'
    )

    moveit_pkg = get_package_share_directory(
        'mobile_manipulator_moveit'
    )

    # Robot Xacro
    xacro_file = os.path.join(
        description_pkg,
        'urdf',
        'mobile_chassis.xacro'
    )

    # MoveIt configuration files
    config_dir = os.path.join(moveit_pkg, 'config')

    srdf_file = os.path.join(
        config_dir,
        'mobile_manipulator.srdf'
    )

    kinematics_file = os.path.join(
        config_dir,
        'kinematics.yaml'
    )

    joint_limits_file = os.path.join(
        config_dir,
        'joint_limits.yaml'
    )

    ompl_file = os.path.join(
        config_dir,
        'ompl_planning.yaml'
    )

    controllers_file = os.path.join(
        config_dir,
        'moveit_controllers.yaml'
    )

    rviz_file = os.path.join(
        config_dir,
        'moveit.rviz'
    )

    # Robot description
    robot_description = {
        'robot_description': ParameterValue(
            Command(['xacro ', xacro_file]),
            value_type=str
        )
    }

    # Semantic robot description
    with open(srdf_file, 'r') as file:
        srdf_content = file.read()

    robot_description_semantic = {
        'robot_description_semantic': srdf_content
    }

    # Joint limits
    with open(joint_limits_file, 'r') as file:
        joint_limits = yaml.safe_load(file)

    robot_description_planning = {
        'robot_description_planning': joint_limits
    }

    # Kinematics
    with open(kinematics_file, 'r') as file:
        kinematics = yaml.safe_load(file)

    robot_description_kinematics = {
        'robot_description_kinematics': kinematics
    }

    # OMPL planning pipeline
    with open(ompl_file, 'r') as file:
        ompl_config = yaml.safe_load(file)

    planning_pipelines = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': ompl_config
    }

    # MoveIt controller configuration
    with open(controllers_file, 'r') as file:
        controller_config = yaml.safe_load(file)

    # MoveIt parameters
    moveit_parameters = [
        robot_description,
        robot_description_semantic,
        robot_description_planning,
        robot_description_kinematics,
        planning_pipelines,
        controller_config,
        {'use_sim_time': False}
    ]

    # MoveIt motion planning node
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=moveit_parameters
    )

    # Publish robot transforms
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )


    # RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            {'use_sim_time': False}
        ]
    )

    return LaunchDescription([
        robot_state_publisher,
        move_group,
        rviz
    ])

