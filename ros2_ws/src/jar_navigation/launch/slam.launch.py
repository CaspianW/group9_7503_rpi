"""SLAM (map creation) launch: slam_toolbox online async + RViz.

Run the lidar driver FIRST (MS200 / Oradar_LiDAR):
    ros2 launch oradar_lidar ms200_scan.launch.py
Also make sure the micro-ROS agent and the ESP32 base are running.

Simulation: ros2 launch jar_gazebo sim_slam.launch.py (starts Gazebo +
bridge and passes use_sim_time:=true with the sim parameter file).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory("jar_navigation")
    slam_toolbox_dir = get_package_share_directory("slam_toolbox")

    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    use_rviz = LaunchConfiguration("rviz", default="true")

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument("use_sim_time", default_value="false"))
    ld.add_action(DeclareLaunchArgument("rack_mission_params", default_value=""))
    ld.add_action(DeclareLaunchArgument("turn_scan_drop_rate", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("turn_scan_drop_seed", default_value="0"))
    ld.add_action(Node(package="jar_navigation", executable="slam_scan_adapter", output="screen",
                       parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                                    "rack_mission_params":LaunchConfiguration("rack_mission_params"),
                                    "turn_scan_drop_rate": ParameterValue(LaunchConfiguration("turn_scan_drop_rate"), value_type=float),
                                    "turn_scan_drop_seed": ParameterValue(LaunchConfiguration("turn_scan_drop_seed"), value_type=int)}]))
    ld.add_action(DeclareLaunchArgument("self_filter_profile",default_value="~/.config/jackandros/self_filter.yaml"))
    ld.add_action(DeclareLaunchArgument("learn_self_filter",default_value="true"))
    for key,default in (("laser_x","0.105"),("laser_y","0.0"),("laser_z","0.1567"),("laser_yaw","0.0"),("range_tolerance","0.006"),("range_padding","0.008")):
        ld.add_action(DeclareLaunchArgument(key,default_value=default))
    ld.add_action(Node(package="jar_navigation",executable="self_filter_calibrator",output="screen",
        condition=IfCondition(LaunchConfiguration("learn_self_filter")),parameters=[{
            "use_sim_time":ParameterValue(use_sim_time,value_type=bool),
            "profile_path":LaunchConfiguration("self_filter_profile"),
            **{key:ParameterValue(LaunchConfiguration(key),value_type=float) for key in ("laser_x","laser_y","laser_z","laser_yaw","range_tolerance","range_padding")}}]))

    ld.add_action(DeclareLaunchArgument("rviz", default_value="true"))
    ld.add_action(DeclareLaunchArgument("params_file",
                                        default_value=os.path.join(
                                            pkg_dir, "config", "slam_toolbox_params.yaml"),
                                        description="slam_toolbox parameters yaml file"))

    # Use slam_toolbox's lifecycle-aware launcher.  Starting the executable as
    # a plain Node leaves it unconfigured and it never subscribes to scans.
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, "launch", "online_async_launch.py")),
        launch_arguments={
            "slam_params_file": params_file,
            "use_sim_time": use_sim_time,
            "autostart": "true",
            "use_lifecycle_manager": "true",
        }.items(),
    ))

    ld.add_action(Node(package="nav2_lifecycle_manager",executable="lifecycle_manager",
        name="lifecycle_manager_slam",output="screen",parameters=[{
            "use_sim_time":ParameterValue(use_sim_time,value_type=bool),
            "autostart":True,"node_names":["slam_toolbox"]}]))

    ld.add_action(Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(pkg_dir, "rviz", "jar_nav.rviz")],
        condition=IfCondition(use_rviz),
    ))

    return ld
