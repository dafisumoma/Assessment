r"""
Launch Gazebo Sim with the greenhouse world and TurtleBot3 Burger.

This launch file starts:
  1. Gazebo Sim (headless or GUI, controlled by gz_args)
  2. robot_state_publisher (publishes the TB3 URDF to /tf)
  3. TurtleBot3 Burger spawn at a configurable pose
  4. ros_gz_bridge (forwards sensor data and commands between Gazebo and ROS)

It is designed to be included by greenhouse_nav.launch.py for the full
simulation + Nav2 stack, or launched standalone for simulation-only testing.

Usage:
  ros2 launch greenhouse_nav greenhouse_world.launch.py
  ros2 launch greenhouse_nav greenhouse_world.launch.py \\
      gz_args:="path/to/world.sdf -r -s"   # headless
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ---- Resolve paths to package resources ----
    greenhouse_share = get_package_share_directory('greenhouse_nav')
    turtlebot3_share = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_path = os.path.join(greenhouse_share, 'worlds',
                              'greenhouse_minimal.sdf')
    robot_sdf_path = os.path.join(turtlebot3_share, 'models',
                                  'turtlebot3_burger', 'model.sdf')
    robot_urdf_path = os.path.join(turtlebot3_share, 'urdf',
                                   'turtlebot3_burger.urdf')
    bridge_params = os.path.join(turtlebot3_share, 'params',
                                 'turtlebot3_burger_bridge.yaml')

    # Read the URDF once at launch time so robot_state_publisher can use it.
    # (Using a file path parameter would also work, but inlining avoids a
    #  second file read inside the node.)
    with open(robot_urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    # ---- Launch configurations (overridable via command line) ----
    use_sim_time = LaunchConfiguration('use_sim_time')
    gz_args = LaunchConfiguration('gz_args')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw = LaunchConfiguration('yaw')

    # ---- 1. Gazebo Sim ----
    # Includes the standard ros_gz_sim launch, passing our custom greenhouse
    # world and any extra Gazebo arguments (e.g. "-s" for headless).
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': gz_args,
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ---- 2. Robot state publisher ----
    # Publishes the static TurtleBot3 URDF transforms so that /tf has the
    # full robot tree (base_link → wheels, lidar, imu, etc.).
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description,
        }],
    )

    # ---- 3. Spawn TurtleBot3 ----
    # Uses ros_gz_sim's "create" executable to insert the TB3 SDF model
    # into the running Gazebo world. Pose defaults place it in corridor 1
    # at the south headland, facing north (ready for the first waypoint).
    spawn_turtlebot3 = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'turtlebot3_burger',
            '-file', robot_sdf_path,
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.05',          # slightly above floor to avoid collision
            '-Y', yaw,             # Gazebo uses -Y for yaw rotation
            '-allow_renaming', 'false',
        ],
    )

    # ---- 4. ROS–Gazebo bridge ----
    # The parameter_bridge reads a YAML config that declares which Gazebo
    # topics to bridge to ROS. The config is sourced from the upstream
    # turtlebot3_gazebo package (turtlebot3_burger_bridge.yaml).
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=['--ros-args', '-p', f'config_file:={bridge_params}'],
    )

    return LaunchDescription([
        # -- Launch arguments --
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use Gazebo simulation time (/clock) instead of '
                        'system wall-clock time.',
        ),
        DeclareLaunchArgument(
            'gz_args',
            default_value=f'{world_path} -r',
            description='Arguments forwarded to Gazebo Sim. Add "-s" for '
                        'headless (no GUI).',
        ),
        DeclareLaunchArgument(
            'x_pose', default_value='-2.6',
            description='Initial robot x position (corridor 1 centerline).',
        ),
        DeclareLaunchArgument(
            'y_pose', default_value='-2.3',
            description='Initial robot y position (south headland, ready '
                        'for first waypoint).',
        ),
        DeclareLaunchArgument(
            'yaw', default_value='1.5708',
            description='Initial robot yaw in radians (π/2 = facing north).',
        ),

        # Append the TurtleBot3 model directory so Gazebo can find mesh
        # files referenced by the SDF (e.g. the Burger body and wheels).
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            os.path.join(turtlebot3_share, 'models'),
        ),

        # -- Nodes (ordered so Gazebo starts first) --
        gazebo,
        robot_state_publisher,
        spawn_turtlebot3,
        ros_gz_bridge,
    ])
