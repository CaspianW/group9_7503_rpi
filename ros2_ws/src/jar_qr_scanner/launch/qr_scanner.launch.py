"""Launch the QR scanner node with parameters from config/params.yaml.

Simulation: ros2 launch jar_gazebo sim_mission.launch.py starts this node
with camera_topic:=/camera/image_raw (ros_gz_image bridge) instead.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory("jar_qr_scanner")

    params_file = LaunchConfiguration("params_file")
    camera_topic = LaunchConfiguration("camera_topic")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument("params_file",
                              default_value=os.path.join(pkg_dir, "config", "params.yaml"),
                              description="QR scanner parameters yaml file"),
        DeclareLaunchArgument("camera_topic", default_value="/camera/image_raw",
                              description="Camera image topic to decode"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("identity_only", default_value="false", choices=["true","false"],
                              description="Decode QR identity without estimating metric pose"),

        Node(
            package="jar_qr_scanner",
            executable="qr_scanner_node",
            name="qr_scanner",
            output="screen",
            parameters=[params_file,
                        {"camera_topic": camera_topic,
                         "identity_only": ParameterValue(LaunchConfiguration("identity_only"), value_type=bool),
                         "use_sim_time": use_sim_time}],
        ),
    ])
