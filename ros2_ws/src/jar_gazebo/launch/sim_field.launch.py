"""Gazebo game field + ros_gz_bridge + simulation adapters.

Starts:
  - gz sim (GUI or headless, world: worlds/game_field.sdf)
  - ros_gz_bridge parameter_bridge (config/bridge.yaml): /clock, /cmd_vel,
    /odom, /tf, /scan, /sim_fork_cmd, attach/detach/state/pose per rack,
    /sim_gt_pose
  - ros_gz_image image_bridge for the camera (ROS topic: /camera)
  - static TF: base_link -> laser (0, 0, 0.16),
                base_link -> camera (0.13, 0, 0.15)
  - sim_rack_manager (adapts /lifter_command + attach/detach, relays
    /scan to /scan_filtered hiding the carried rack)

Usage:
    ros2 launch jar_gazebo sim_field.launch.py
    ros2 launch jar_gazebo sim_field.launch.py gui:=false   # headless
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            SetEnvironmentVariable, Shutdown)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory("jar_gazebo")
    world_file = os.path.join(pkg_dir, "worlds", "game_field.sdf")
    bridge_yaml = os.path.join(pkg_dir, "config", "bridge.yaml")

    gui = LaunchConfiguration("gui")
    software_rendering = LaunchConfiguration("software_rendering")
    world = LaunchConfiguration("world")
    odom_drift = LaunchConfiguration("odom_drift")

    resource_path = (
        os.path.join(pkg_dir, "models")
        + os.pathsep
        + os.path.join(pkg_dir, "worlds")
        + os.pathsep
        + os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    )

    return LaunchDescription([
        DeclareLaunchArgument("self_filter_profile", default_value="~/.config/jackandros/self_filter.yaml"),
        DeclareLaunchArgument("self_filter_required", default_value="false"),
        DeclareLaunchArgument("self_filter_mode", default_value="profile", choices=["profile","geometry"]),
        DeclareLaunchArgument("odom_drift", default_value="false", choices=["false","true"]),
        DeclareLaunchArgument("odom_linear_scale", default_value="1.012"),
        DeclareLaunchArgument("odom_angular_scale", default_value="1.0"),
        DeclareLaunchArgument("odom_yaw_bias_rad_per_m", default_value="0.018"),
        DeclareLaunchArgument("odom_drift_seed", default_value="0"),
        DeclareLaunchArgument("odom_linear_scale_jitter", default_value="0.0"),
        DeclareLaunchArgument("odom_yaw_jitter_rad_per_m", default_value="0.0"),
        DeclareLaunchArgument("front_lateral_speed", default_value="0.12"),
        DeclareLaunchArgument("allow_lateral_motion", default_value="true", choices=["true","false"]),
        DeclareLaunchArgument("lidar_mode", default_value="full", choices=["full","front120"]),
        DeclareLaunchArgument("gui", default_value="true",
                              description="Open the Gazebo GUI (false = headless)"),
        DeclareLaunchArgument(
            "software_rendering", default_value="true",
            description=("Use Mesa software rendering. Required on the tested "
                         "VMware setup to avoid GUI flicker and empty sensors"),
        ),
        DeclareLaunchArgument("world", default_value=world_file,
                              description="World sdf file"),

        SetEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=resource_path),
        SetEnvironmentVariable(
            name="LIBGL_ALWAYS_SOFTWARE", value="1",
            condition=IfCondition(software_rendering),
        ),

        # --- Gazebo (GUI) ---
        ExecuteProcess(
            cmd=["gz", "sim", world, "-r"],
            output="screen",
            condition=IfCondition(gui),
            on_exit=lambda event, context: [] if context.is_shutdown else [Shutdown(reason="Gazebo exited")],
        ),
        # --- Gazebo (headless server, sensors still render) ---
        ExecuteProcess(
            cmd=["gz", "sim", "-s", world, "-r"]
                + ([] if os.environ.get("DISPLAY") else ["--headless-rendering"]),
            output="screen",
            condition=UnlessCondition(gui),
            on_exit=lambda event, context: [] if context.is_shutdown else [Shutdown(reason="Gazebo exited")],
        ),

        # --- ros_gz_bridge (all non-image topics, see config/bridge.yaml) ---
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="ros_gz_bridge",
            output="screen",
            arguments=["--ros-args", "-p", f"config_file:={bridge_yaml}"],
            remappings=[
                ('/odom',PythonExpression(["'/sim/odom_nominal' if '",odom_drift,"' == 'true' else '/odom'"])),
                ('/tf',PythonExpression(["'/sim/tf_nominal' if '",odom_drift,"' == 'true' else '/tf'"])),
            ],
            parameters=[{"use_sim_time": True}],
        ),
        Node(package="jar_gazebo", executable="sim_odom_drift", output="screen",
             condition=IfCondition(odom_drift),
             parameters=[{"use_sim_time": True,
                          "linear_scale":ParameterValue(LaunchConfiguration("odom_linear_scale"),value_type=float),
                          "angular_scale":ParameterValue(LaunchConfiguration("odom_angular_scale"),value_type=float),
                          "yaw_bias_rad_per_m":ParameterValue(LaunchConfiguration("odom_yaw_bias_rad_per_m"),value_type=float),
                          "drift_seed":ParameterValue(LaunchConfiguration("odom_drift_seed"),value_type=int),
                          "linear_scale_jitter":ParameterValue(LaunchConfiguration("odom_linear_scale_jitter"),value_type=float),
                          "yaw_jitter_rad_per_m":ParameterValue(LaunchConfiguration("odom_yaw_jitter_rad_per_m"),value_type=float)}]),

        # --- ros_gz_image bridge: keeps the Gazebo topic name /camera ---
        Node(
            package="ros_gz_image",
            executable="image_bridge",
            name="image_bridge_camera",
            output="screen",
            arguments=["/camera", "/overview"],
            parameters=[{"use_sim_time": True}],
        ),

        # --- static TF (sensor mounts are fixed joints in the SDF, but the
        #     sim publishes TF only for odom -> base_link) ---
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="tf_base_laser",
            arguments=["--x", "0.10819", "--y", "-0.0049", "--z", "0.094",
                       "--yaw", "0", "--pitch", "0", "--roll", "0",
                       "--frame-id", "base_link", "--child-frame-id", "laser"],
            parameters=[{"use_sim_time": True}],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="tf_base_camera",
            arguments=["--x", "0.1476", "--y", "-0.005", "--z", "0.1219",
                       "--yaw", "0", "--pitch", "-0.12", "--roll", "0",
                       "--frame-id", "base_link", "--child-frame-id", "camera"],
            parameters=[{"use_sim_time": True}],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="tf_camera_optical",
            arguments=["--roll", "-1.5707963267948966", "--yaw", "-1.5707963267948966",
                       "--frame-id", "camera", "--child-frame-id", "camera_optical_frame"],
            parameters=[{"use_sim_time": True}],
        ),

        Node(package="jar_navigation", executable="motion_supervisor",
             parameters=[{"self_filter_profile":LaunchConfiguration("self_filter_profile"),"self_filter_required":ParameterValue(LaunchConfiguration("self_filter_required"),value_type=bool),"self_filter_mode":LaunchConfiguration("self_filter_mode"),"laser_x":0.10819,"laser_y":-0.0049,"laser_z":0.094,"use_sim_time": True, "front_lateral_speed":ParameterValue(LaunchConfiguration("front_lateral_speed"),value_type=float), "allow_lateral_motion": ParameterValue(LaunchConfiguration("allow_lateral_motion"),value_type=bool), "lidar_mode": LaunchConfiguration("lidar_mode")}]),
        # --- simulation adapters ---
        Node(
            package="jar_gazebo",
            executable="sim_rack_manager",
            name="sim_rack_manager",
            output="screen",
            parameters=[{"use_sim_time": True}],
        ),
    ])
