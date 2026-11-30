"""SLAM mapping in simulation: Gazebo field + slam_toolbox + RViz.

Drive the robot around (teleop_twist_keyboard) to build the map, then save:
    ros2 run nav2_map_server map_saver_cli -f \
        <ros2_ws>/src/jar_gazebo/maps/sim_field --ros-args -p use_sim_time:=true

Usage:
    ros2 launch jar_gazebo sim_slam.launch.py
    ros2 launch jar_gazebo sim_slam.launch.py gui:=false rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    gazebo_pkg = get_package_share_directory("jar_gazebo")
    nav_pkg = get_package_share_directory("jar_navigation")

    slam_params_sim = os.path.join(gazebo_pkg, "config", "slam_toolbox_params_sim.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("self_filter_profile",default_value="~/.config/jackandros/self_filter.yaml"),
        DeclareLaunchArgument("learn_self_filter",default_value="true"),
        DeclareLaunchArgument("range_tolerance",default_value="0.006"),
        DeclareLaunchArgument("range_padding",default_value="0.008"),
        DeclareLaunchArgument("gui", default_value="true",
                              description="Gazebo GUI (false = headless)"),
        DeclareLaunchArgument("software_rendering", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_pkg, "launch", "sim_field.launch.py")),
            launch_arguments={
                "self_filter_profile":LaunchConfiguration("self_filter_profile"),
                "gui": LaunchConfiguration("gui"),
                "software_rendering": LaunchConfiguration("software_rendering"),
            }.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_pkg, "launch", "slam.launch.py")),
            launch_arguments={
                "self_filter_profile":LaunchConfiguration("self_filter_profile"),
                "use_sim_time": "true",
                "learn_self_filter":LaunchConfiguration("learn_self_filter"),
                "range_tolerance":LaunchConfiguration("range_tolerance"),
                "range_padding":LaunchConfiguration("range_padding"),
                "params_file": slam_params_sim,
                "rviz": LaunchConfiguration("rviz"),
            }.items(),
        ),
    ])
