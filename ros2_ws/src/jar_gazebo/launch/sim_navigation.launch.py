"""Nav2 navigation in simulation: Gazebo field + map_server/AMCL/Nav2 + RViz.

Requires maps/sim_field.yaml (see sim_slam.launch.py + map_saver_cli to
create it). Set the initial pose in RViz (2D Pose Estimate at the start
zone, ~ (0.38, 1.00), facing west) or let the mission node set it.

Usage:
    ros2 launch jar_gazebo sim_navigation.launch.py
    ros2 launch jar_gazebo sim_navigation.launch.py gui:=false rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression


def generate_launch_description():
    gazebo_pkg = get_package_share_directory("jar_gazebo")
    nav_pkg = get_package_share_directory("jar_navigation")

    controller_config = PythonExpression([
        "'omni' if '", LaunchConfiguration("controller_mode"),
        "' == 'omni' and '", LaunchConfiguration("lidar_mode"),
        "' == 'full' and '", LaunchConfiguration("allow_lateral_motion"),
        "' == 'true' else '", LaunchConfiguration("lidar_mode"), "'"])

    nav2_params_sim = PathJoinSubstitution([gazebo_pkg,"config",["nav2_",controller_config,".yaml"]])
    sim_map = os.path.join(gazebo_pkg, "maps", "sim_field.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("self_filter_profile", default_value="~/.config/jackandros/self_filter.yaml"),
        DeclareLaunchArgument("self_filter_required", default_value="false"),
        DeclareLaunchArgument("front_lateral_speed", default_value="0.12"),
        DeclareLaunchArgument("allow_lateral_motion", default_value="true", choices=["true","false"]),
        DeclareLaunchArgument("controller_mode", default_value="omni", choices=["omni","forward"]),
        DeclareLaunchArgument("lidar_mode", default_value="full", choices=["full","front120"]),
        DeclareLaunchArgument("gui", default_value="true",
                              description="Gazebo GUI (false = headless)"),
        DeclareLaunchArgument("software_rendering", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("map", default_value=sim_map,
                              description="Map yaml file"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_pkg, "launch", "sim_field.launch.py")),
            launch_arguments={
                "self_filter_profile": LaunchConfiguration("self_filter_profile"),
                "self_filter_required": LaunchConfiguration("self_filter_required"),
                "gui": LaunchConfiguration("gui"),
                "lidar_mode": LaunchConfiguration("lidar_mode"),
                "allow_lateral_motion": LaunchConfiguration("allow_lateral_motion"),
                "front_lateral_speed": LaunchConfiguration("front_lateral_speed"),
                "software_rendering": LaunchConfiguration("software_rendering"),
            }.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_pkg, "launch", "navigation.launch.py")),
            launch_arguments={
                "map": LaunchConfiguration("map"),
                "use_sim_time": "true",
                "params_file": nav2_params_sim,
                "rviz": LaunchConfiguration("rviz"),
            }.items(),
        ),
    ])
