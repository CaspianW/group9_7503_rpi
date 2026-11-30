"""Launch the autonomous game mission node.

Requires Nav2 (see jar_navigation) and the ESP32 bringup to be running.
Simulation uses jar_gazebo/launch/sim_mission.launch.py.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_mission(context, default_params):
    params_file = LaunchConfiguration("params_file").perform(context)
    parameters = {
        "use_sim_time": LaunchConfiguration("use_sim_time"),
        "sim_mode": LaunchConfiguration("sim_mode"),
        "front_lateral_speed": ParameterValue(LaunchConfiguration("front_lateral_speed"), value_type=float),
        "allow_lateral_motion": ParameterValue(LaunchConfiguration("allow_lateral_motion"), value_type=bool),
        "lidar_mode": LaunchConfiguration("lidar_mode"),
    }
    transport = LaunchConfiguration("base_transport").perform(context)
    if params_file == default_params and transport == "microros":
        parameters.update(lifter_down_angle=0, lifter_up_angle=90, lift_timeout_s=6.0)
    return [Node(
        package="jar_mission_control",
        executable="mission_node",
        name="mission_control",
        output="screen",
        parameters=[params_file, parameters],
    )]


def generate_launch_description():
    pkg_dir = get_package_share_directory("jar_mission_control")
    default_params = os.path.join(pkg_dir, "config", "mission_params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file",
                              default_value=default_params,
                              description="Mission parameters yaml file"),
        DeclareLaunchArgument("base_transport", default_value="v8", choices=["v8", "microros"],
                              description="Select endpoint defaults when using the built-in hardware parameters"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("front_lateral_speed", default_value="0.12"),
        DeclareLaunchArgument("allow_lateral_motion", default_value="true", choices=["true","false"]),
        DeclareLaunchArgument("lidar_mode", default_value="full", choices=["full","front120"]),
        DeclareLaunchArgument("sim_mode", default_value="false"),

        OpaqueFunction(function=start_mission, args=[default_params]),
    ])
