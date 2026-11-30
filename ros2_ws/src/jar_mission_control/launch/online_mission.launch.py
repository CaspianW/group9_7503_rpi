"""Continuous SLAM + navigation + rack mission; hardware bringup is separate."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    if LaunchConfiguration('start_at_known_pose').perform(context) != 'true':
        raise ValueError('Place the robot at mission start_pose with the specified heading; then set start_at_known_pose:=true')
    nav = get_package_share_directory('jar_navigation')
    sim = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    return [
        GroupAction(actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav,'launch','slam.launch.py')),
            launch_arguments={'params_file':os.path.join(nav,'config','slam_online_mission.yaml'),
                'turn_scan_drop_rate':LaunchConfiguration('turn_scan_drop_rate').perform(context),
                'turn_scan_drop_seed':LaunchConfiguration('turn_scan_drop_seed').perform(context),
                'rack_mission_params':LaunchConfiguration('mission_params').perform(context),
                'use_sim_time':str(sim).lower(),'learn_self_filter':'false','rviz':'false'}.items())]),
        GroupAction(actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav,'launch','navigation.launch.py')),
            launch_arguments={'online_slam':'true','use_sim_time':str(sim).lower(),
                'params_file':os.path.join(nav,'config','nav2_omni.yaml'),
                'rviz_config':os.path.join(nav,'rviz','online_mission.rviz'),
                'rviz':LaunchConfiguration('rviz').perform(context)}.items())]),
        Node(package='jar_mission_control',executable='mission_node',name='mission_control',output='screen',
            parameters=[LaunchConfiguration('mission_params').perform(context),
                {'online_slam':True,'start_at_known_pose':True,'use_sim_time':sim,
                 'rack_docking_source':LaunchConfiguration('rack_docking_source').perform(context),
                 'boot_timeout_s':600.0 if sim else 20.0,'use_rack_localization_map':False,
                 'wait_for_start_command':LaunchConfiguration('prepare_only').perform(context)=='true'}]),
    ]


def generate_launch_description():
    mission = get_package_share_directory('jar_mission_control')
    return LaunchDescription([
        DeclareLaunchArgument('prepare_only',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('start_at_known_pose',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('turn_scan_drop_rate',default_value='0.0'),
        DeclareLaunchArgument('turn_scan_drop_seed',default_value='0'),
        DeclareLaunchArgument('use_sim_time',default_value='false'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('rack_docking_source',default_value='lidar',choices=['lidar','camera']),
        DeclareLaunchArgument('mission_params',default_value=os.path.join(mission,'config','mission_params.yaml')),
        OpaqueFunction(function=start),
    ])
