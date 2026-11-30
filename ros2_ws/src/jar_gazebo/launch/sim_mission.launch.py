"""Full mission in simulation: field + navigation + QR scanner + mission.

The robot spawns in the start zone facing the START board; the mission
node waits for START, then delivers racks A-D to the destination zone
automatically (see docs/SIMULATION.md for the full flow).

Evaluation (optional): eval:=true also runs eval_localization (AMCL vs
ground truth) and eval_mission (rack delivery scoring) for the whole game.

Usage:
    ros2 launch jar_gazebo sim_mission.launch.py
    ros2 launch jar_gazebo sim_mission.launch.py gui:=false rviz:=false eval:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_pkg = get_package_share_directory("jar_gazebo")
    mission_pkg = get_package_share_directory("jar_mission_control")
    qr_pkg = get_package_share_directory("jar_qr_scanner")

    mission_params_sim = os.path.join(gazebo_pkg, "config", "mission_params_sim.yaml")
    qr_params = os.path.join(qr_pkg, "config", "params.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=os.path.join(gazebo_pkg, "maps", "sim_field.yaml")),
        DeclareLaunchArgument("self_filter_profile", default_value="~/.config/jackandros/self_filter.yaml"),
        DeclareLaunchArgument("self_filter_required", default_value="false"),
        DeclareLaunchArgument("front_lateral_speed", default_value="0.12"),
        DeclareLaunchArgument("allow_lateral_motion", default_value="true", choices=["true","false"]),
        DeclareLaunchArgument("controller_mode", default_value="omni", choices=["omni","forward"]),
        DeclareLaunchArgument("lidar_mode", default_value="full", choices=["full","front120"]),
        DeclareLaunchArgument("gui", default_value="true",
                              description="Gazebo GUI (false = headless)"),
        DeclareLaunchArgument("software_rendering", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("eval", default_value="false",
                              description="Also run the evaluation nodes"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_pkg, "launch", "sim_navigation.launch.py")),
            launch_arguments={
                "map": LaunchConfiguration("map"),
                "controller_mode": LaunchConfiguration("controller_mode"),
                "self_filter_profile": LaunchConfiguration("self_filter_profile"),
                "self_filter_required": LaunchConfiguration("self_filter_required"),
                "gui": LaunchConfiguration("gui"),
                "lidar_mode": LaunchConfiguration("lidar_mode"),
                "allow_lateral_motion": LaunchConfiguration("allow_lateral_motion"),
                "front_lateral_speed": LaunchConfiguration("front_lateral_speed"),
                "software_rendering": LaunchConfiguration("software_rendering"),
                "rviz": LaunchConfiguration("rviz"),
            }.items(),
        ),

        # ros_gz_image keeps the Gazebo image topic name on the ROS side.
        Node(
            package="jar_qr_scanner",
            executable="qr_scanner_node",
            name="qr_scanner",
            output="screen",
            parameters=[qr_params,
                        {"camera_topic": "/camera",
                         "require_camera_info": False,
                         "use_sim_time": True}],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(mission_pkg, "launch", "mission.launch.py")),
            launch_arguments={
                "params_file": mission_params_sim,
                "use_sim_time": "true",
                "sim_mode": "true",
                "lidar_mode": LaunchConfiguration("lidar_mode"),
                "allow_lateral_motion": LaunchConfiguration("allow_lateral_motion"),
                "front_lateral_speed": LaunchConfiguration("front_lateral_speed"),
            }.items(),
        ),

        # --- evaluation (optional) ---
        Node(
            package="jar_gazebo",
            executable="eval_localization",
            name="eval_localization",
            output="screen",
            parameters=[{"use_sim_time": True, "duration_s": 200.0}],
            condition=IfCondition(LaunchConfiguration("eval")),
        ),
        Node(
            package="jar_gazebo",
            executable="eval_mission",
            name="eval_mission",
            output="screen",
            parameters=[{"use_sim_time": True, "duration_s": 200.0}],
            condition=IfCondition(LaunchConfiguration("eval")),
        ),
    ])
