r"""
Combined launch: Gazebo + TurtleBot3 + Nav2 + optional mission node.

This is the single launch file required by the assessment. It starts:
  1. The greenhouse world and TurtleBot3 (via greenhouse_world.launch.py)
  2. All Nav2 servers: map_server, AMCL, planner, controller, BT navigator,
     behavior server, velocity smoother, collision monitor, waypoint follower
  3. Optionally: the greenhouse_mission node after a short delay

Usage:
  # Simulation + Nav2 only (manual mission start)
  ros2 launch greenhouse_nav greenhouse_nav.launch.py

  # Simulation + Nav2 + auto-start mission
  ros2 launch greenhouse_nav greenhouse_nav.launch.py start_mission:=true

  # Headless (no GUI)
  ros2 launch greenhouse_nav greenhouse_nav.launch.py \\
      gz_args:="path/to/world.sdf -r -s" start_mission:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    greenhouse_share = get_package_share_directory('greenhouse_nav')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    world_path = os.path.join(greenhouse_share, 'worlds',
                              'greenhouse_minimal.sdf')
    map_path = os.path.join(greenhouse_share, 'maps',
                            'greenhouse_map.yaml')
    nav2_params_path = os.path.join(greenhouse_share, 'config',
                                    'nav2_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gz_args = LaunchConfiguration('gz_args')
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    start_mission = LaunchConfiguration('start_mission')

    # ---- 1. Simulation launch ----
    # Delegates to greenhouse_world.launch.py for Gazebo + TB3 + bridge.
    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(greenhouse_share, 'launch',
                         'greenhouse_world.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'gz_args': gz_args,
        }.items(),
    )

    # ---- 2. Nav2 bringup ----
    # Uses nav2_bringup's standard bringup_launch.py with our config:
    #   - slam=False:    use the pre-built static map, not online SLAM
    #   - autostart=true: lifecycle nodes auto-activate (no manual config)
    #   - use_composition=False: separate processes (easier to debug)
    #   - use_respawn=False:     no auto-restart on crash
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'slam': 'False',
            'map': map_file,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': 'true',
            'use_composition': 'False',
            'use_respawn': 'False',
            'log_level': 'info',
        }.items(),
    )

    # ---- 3. Mission node (optional, delayed start) ----
    # The 8-second delay gives Nav2 time to load the map, activate AMCL,
    # and publish the map→base_link transform before goals are sent.
    # Sending goals too early would cause the first NavigateToPose to fail.
    mission_node = TimerAction(
        period=8.0,
        actions=[
            Node(
                condition=IfCondition(start_mission),
                package='greenhouse_nav',
                executable='greenhouse_mission',
                name='greenhouse_mission',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'frame_id': 'map',
                }],
            )
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use Gazebo simulation time.',
        ),
        DeclareLaunchArgument(
            'gz_args',
            default_value=f'{world_path} -r',
            description='Arguments passed to Gazebo Sim.',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=map_path,
            description='Static map YAML for Nav2 map_server and AMCL.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=nav2_params_path,
            description='Nav2 parameters tuned for narrow greenhouse rows.',
        ),
        DeclareLaunchArgument(
            'start_mission',
            default_value='false',
            description='Automatically start the boustrophedon waypoint '
                        'mission after Nav2 is ready.',
        ),
        simulation_launch,
        nav2_launch,
        mission_node,
    ])
