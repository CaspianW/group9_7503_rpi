"""Prepare a real mission using the course field prior; hardware runs separately."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    nav = get_package_share_directory('jar_navigation')
    # The surveyed clean-course policy uses walls and tracked racks for both
    # planning and supervision. Live scans still feed AMCL and rack fitting.
    nav_params=RewrittenYaml(source_file=os.path.join(nav,'config','nav2_omni.yaml'),
        param_rewrites={f'{scope}.{scope}.ros__parameters.obstacle_layer.enabled':'false'
                        for scope in ('local_costmap','global_costmap')},convert_types=True)
    mission = Node(package='jar_mission_control', executable='mission_node', name='mission_control',
             output='screen', parameters=[LaunchConfiguration('mission_params'),
                 {'online_slam': False, 'sim_mode': False, 'use_sim_time': False,
                  'rack_docking_source': 'lidar',
                  'report_path':LaunchConfiguration('report_path'),
                  'wait_for_start_command': ParameterValue(LaunchConfiguration('wait_for_start_command'),value_type=bool),
                  'refresh_amcl_on_start': True}])
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(nav, 'maps', 'course_prior.yaml')),
        DeclareLaunchArgument('mission_params', default_value=os.path.expanduser('~/.config/jackandros/mission.yaml')),
        DeclareLaunchArgument('wait_for_start_command',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('report_path',default_value='~/jar_runs/mission_result.json'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'navigation.launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'), 'online_slam': 'false',
                              'use_sim_time': 'false', 'controller_mode': 'omni',
                              'lidar_mode': 'full', 'rviz': 'false','params_file':nav_params}.items()),
        mission,
        RegisterEventHandler(OnProcessExit(target_action=mission,
            on_exit=[EmitEvent(event=Shutdown(reason='Mission node exited'))])),
    ])
