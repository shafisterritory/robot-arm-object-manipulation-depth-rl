#!/usr/bin/env python3
"""Launch the Panda arm + D435 camera in Gazebo with the camera publishing RGB-D.

Usage:
    ros2 launch panda_camera_gazebo panda_camera.launch.py
    ros2 launch panda_camera_gazebo panda_camera.launch.py gui:=false   # headless
"""
import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg = get_package_share_directory('panda_camera_gazebo')

    # ---------------- Arguments ----------------
    gui = LaunchConfiguration('gui')
    declare_gui = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Set to false to run Gazebo headless (no GUI window).')

    use_rviz = LaunchConfiguration('use_rviz')
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='false',
        description='Set to true to also open RViz.')

    # ---------------- Robot description ----------------
    xacro_file = os.path.join(pkg, 'urdf', 'panda_camera.urdf.xacro')
    doc = xacro.process_file(xacro_file)
    robot_description = doc.toxml()
    # gazebo_ros2_control parses the URDF string as YAML and errors on ':' or
    # newlines inside XML comments (gz_ros2_control PR #505). Strip comments and
    # collapse whitespace to a single line before handing it over.
    robot_description = re.sub(r'<!--.*?-->', '', robot_description, flags=re.DOTALL)
    robot_description = ' '.join(robot_description.split())

    # ---------------- Gazebo ----------------
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(get_package_share_directory('gazebo_ros'), 'launch'),
             '/gazebo.launch.py']),
        launch_arguments={
            'world': os.path.join(pkg, 'worlds', 'panda_camera.world'),
            'gui': gui,
        }.items(),
    )

    # ---------------- Robot state publisher ----------------
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    # ---------------- Spawn ----------------
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'panda'],
        output='screen',
    )

    # ---------------- Controllers (start after Gazebo/spawn is ready) ----------------
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )
    arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['panda_arm_controller', '--controller-manager', '/controller_manager'],
    )
    hand_left_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['panda_handleft_controller', '--controller-manager', '/controller_manager'],
    )
    hand_right_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['panda_handright_controller', '--controller-manager', '/controller_manager'],
    )
    controllers = TimerAction(
        period=12.0,
        actions=[joint_state_broadcaster, arm_controller,
                 hand_left_controller, hand_right_controller],
    )

    # ---------------- RViz (optional) ----------------
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        condition=IfCondition(use_rviz),
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        declare_gui,
        declare_use_rviz,
        gazebo,
        robot_state_publisher,
        spawn_entity,
        controllers,
        rviz,
    ])
