"""Real-boundary SIL: Gazebo plant + production base chain in the loop.

Unlike ``sim_field.launch.py``, Gazebo does **not** publish /odom or /tf.
The chain is the production one:

    board model (pty) <-> jar_bringup.v8_serial_bridge -> /odom
                                                     -> motion_supervisor
                                                        -> odom->base_link TF

The board reports *measured* wheel speeds (per-wheel scale, slip,
quantisation, noise, transport latency, sample-and-hold), so the odometry
handed to SLAM/AMCL/Nav2 is not the Gazebo ground truth any more.

Usage:
    ros2 launch jar_gazebo sim_sil.launch.py                      # ideal lidar
    ros2 launch jar_gazebo sim_sil.launch.py lidar:=driver        # real MS200 driver
    ros2 launch jar_gazebo sim_sil.launch.py wipe_nvs:=true       # simulate a full reflash
    ros2 launch jar_gazebo sim_sil.launch.py slip:=0.03 wheel_scale_spread:=0.06
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    SetEnvironmentVariable,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory("jar_gazebo")
    world_file = os.path.join(pkg_dir, "worlds", "game_field.sdf")
    driver_selected = PythonExpression(
        ["'", LaunchConfiguration("lidar"), "' == 'driver'"])
    bridge_config = PathJoinSubstitution([
        pkg_dir, "config",
        PythonExpression(["'bridge_sil_driver.yaml' if '", LaunchConfiguration("lidar"),
                          "' == 'driver' else 'bridge_sil.yaml'"])])

    try:
        get_package_share_directory("oradar_lidar")
        driver_available = True
    except Exception:
        driver_available = False

    resource_path = (
        os.path.join(pkg_dir, "models")
        + os.pathsep
        + os.path.join(pkg_dir, "worlds")
        + os.pathsep
        + os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    )

    arguments = [
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("software_rendering", default_value="true"),
        DeclareLaunchArgument("world", default_value=world_file),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("lidar", default_value="gz", choices=["gz", "driver"],
                              description="gz = ideal Gazebo scan, driver = real MS200 driver on a pty"),
        # --- board identity and metrology ---
        DeclareLaunchArgument("device", default_value="/tmp/jar_sil/v8_uart"),
        DeclareLaunchArgument("lidar_device", default_value="/tmp/jar_sil/ms200_uart"),
        DeclareLaunchArgument("nvs_file", default_value=os.path.expanduser("~/.config/jackandros/sil/nvs.json")),
        DeclareLaunchArgument("wipe_nvs", default_value="false", choices=["true", "false"],
                              description="Delete the stored calibration, like a full reflash"),
        DeclareLaunchArgument("boot_mask", default_value="-1",
                              description="-1 = use NVS, 0 = force uncalibrated, 15 = force calibrated"),
        DeclareLaunchArgument("wheel_scale", default_value="1.0"),
        DeclareLaunchArgument("wheel_scale_spread", default_value="0.0",
                              description="Per-wheel spread, 0.05 = -7.5%%..+7.5%% across the four wheels"),
        DeclareLaunchArgument("slip", default_value="0.0",
                              description="Fraction of wheel rotation not turned into motion"),
        DeclareLaunchArgument("quantum", default_value="0.0",
                              description="Encoder speed quantum in m/s (0.002 is realistic)"),
        DeclareLaunchArgument("noise_sigma", default_value="0.0"),
        DeclareLaunchArgument("latency", default_value="0.0",
                              description="Delay between sampling the wheels and the STATUS line"),
        DeclareLaunchArgument("hold", default_value="0",
                              description="Reuse one wheel sample for this many extra STATUS replies"),
        DeclareLaunchArgument("lag_tau", default_value="0.0",
                              description="First-order actuator lag in seconds (0.06..0.1 is realistic)"),
        DeclareLaunchArgument("deadband", default_value="0.0"),
        DeclareLaunchArgument("status_jitter", default_value="0.0"),
        DeclareLaunchArgument("seed", default_value="0"),
        # --- production base / supervisor ---
        DeclareLaunchArgument("odom_params_file", default_value="",
                              description="final.yaml from calibrate_odometry.py"),
        DeclareLaunchArgument("laser_x", default_value="0.10819"),
        DeclareLaunchArgument("laser_y", default_value="-0.0049"),
        DeclareLaunchArgument("laser_z", default_value="0.094"),
        DeclareLaunchArgument("laser_yaw", default_value="0.0",
                              description="Matches the SDF; use 1.5707963 to reproduce the site mounting"),
        DeclareLaunchArgument("self_filter_profile", default_value="~/.config/jackandros/self_filter.yaml"),
        DeclareLaunchArgument("self_filter_required", default_value="false"),
        DeclareLaunchArgument("self_filter_mode", default_value="profile", choices=["profile", "geometry"]),
        DeclareLaunchArgument("front_lateral_speed", default_value="0.12"),
        DeclareLaunchArgument("allow_lateral_motion", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("lidar_mode", default_value="full", choices=["full", "front120"]),
        DeclareLaunchArgument("nav_map_check", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("nav_scan_check", default_value="true", choices=["true", "false"]),
    ]

    description = list(arguments)
    description += [
        SetEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=resource_path),
        SetEnvironmentVariable(name="LIBGL_ALWAYS_SOFTWARE", value="1",
                               condition=IfCondition(LaunchConfiguration("software_rendering"))),
    ]

    description += [
        # --- Gazebo plant -------------------------------------------------
        ExecuteProcess(
            cmd=["gz", "sim", world_file, "-r"],
            output="screen",
            condition=IfCondition(LaunchConfiguration("gui")),
            on_exit=lambda event, context: [] if context.is_shutdown else [Shutdown(reason="Gazebo exited")],
        ),
        ExecuteProcess(
            cmd=["gz", "sim", "-s", world_file, "-r"]
                + ([] if os.environ.get("DISPLAY") else ["--headless-rendering"]),
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("gui")),
            on_exit=lambda event, context: [] if context.is_shutdown else [Shutdown(reason="Gazebo exited")],
        ),
        # --- plant I/O (no /odom, no /tf) ---------------------------------
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="ros_gz_bridge",
             output="screen",
             arguments=["--ros-args", "-p", ["config_file:=", bridge_config]],
             parameters=[{"use_sim_time": True}]),
        Node(package="ros_gz_image", executable="image_bridge", name="image_bridge_camera",
             output="screen", arguments=["/camera", "/overview"],
             parameters=[{"use_sim_time": True}]),

        # --- the real boundary --------------------------------------------
        Node(package="jar_gazebo", executable="v8_board", name="v8_board", output="screen",
             parameters=[{
                 "device": LaunchConfiguration("device"),
                 "lidar_device": LaunchConfiguration("lidar_device"),
                 "nvs_file": LaunchConfiguration("nvs_file"),
                 "wipe_nvs": ParameterValue(LaunchConfiguration("wipe_nvs"), value_type=bool),
                 "boot_mask": ParameterValue(LaunchConfiguration("boot_mask"), value_type=int),
                 "wheel_scale": ParameterValue(LaunchConfiguration("wheel_scale"), value_type=float),
                 "wheel_scale_spread": ParameterValue(LaunchConfiguration("wheel_scale_spread"), value_type=float),
                 "slip": ParameterValue(LaunchConfiguration("slip"), value_type=float),
                 "quantum": ParameterValue(LaunchConfiguration("quantum"), value_type=float),
                 "noise_sigma": ParameterValue(LaunchConfiguration("noise_sigma"), value_type=float),
                 "latency": ParameterValue(LaunchConfiguration("latency"), value_type=float),
                 "hold": ParameterValue(LaunchConfiguration("hold"), value_type=int),
                 "lag_tau": ParameterValue(LaunchConfiguration("lag_tau"), value_type=float),
                 "deadband": ParameterValue(LaunchConfiguration("deadband"), value_type=float),
                 "status_jitter": ParameterValue(LaunchConfiguration("status_jitter"), value_type=float),
                 "seed": ParameterValue(LaunchConfiguration("seed"), value_type=int),
             }]),
        # The production bridge binds to the pty the board just created.  It
        # retries every second, so a short delay only removes log noise.
        TimerAction(period=0.5, actions=[
            Node(package="jar_bringup", executable="v8_serial_bridge", name="v8_serial_bridge",
                 output="screen",
                 parameters=[{"serial_dev": LaunchConfiguration("device"),
                              "use_sim_time": True}]
                            + ([LaunchConfiguration("odom_params_file")]
                               if LaunchConfiguration("odom_params_file") else [])),
        ]),

        # --- production consumers ------------------------------------------
        Node(package="jar_navigation", executable="motion_supervisor", name="motion_supervisor",
             output="screen",
             parameters=[{
                 "publish_odom_tf": True,
                 "use_sim_time": True,
                 "self_filter_profile": LaunchConfiguration("self_filter_profile"),
                 "self_filter_required": ParameterValue(LaunchConfiguration("self_filter_required"), value_type=bool),
                 "self_filter_mode": LaunchConfiguration("self_filter_mode"),
                 "front_lateral_speed": ParameterValue(LaunchConfiguration("front_lateral_speed"), value_type=float),
                 "allow_lateral_motion": ParameterValue(LaunchConfiguration("allow_lateral_motion"), value_type=bool),
                 "lidar_mode": LaunchConfiguration("lidar_mode"),
                 "nav_map_check": ParameterValue(LaunchConfiguration("nav_map_check"), value_type=bool),
                 "nav_scan_check": ParameterValue(LaunchConfiguration("nav_scan_check"), value_type=bool),
                 "laser_x": ParameterValue(LaunchConfiguration("laser_x"), value_type=float),
                 "laser_y": ParameterValue(LaunchConfiguration("laser_y"), value_type=float),
                 "laser_z": ParameterValue(LaunchConfiguration("laser_z"), value_type=float),
                 "laser_yaw": ParameterValue(LaunchConfiguration("laser_yaw"), value_type=float),
             }]),
        Node(package="tf2_ros", executable="static_transform_publisher", name="base_to_laser",
             arguments=[LaunchConfiguration("laser_x"), LaunchConfiguration("laser_y"),
                        LaunchConfiguration("laser_z"), LaunchConfiguration("laser_yaw"),
                        "0", "0", "base_link", "laser"],
             parameters=[{"use_sim_time": True}], output="screen"),
        Node(package="tf2_ros", executable="static_transform_publisher", name="base_to_camera",
             arguments=["--x", "0.1476", "--y", "-0.005", "--z", "0.1219",
                        "--yaw", "0", "--pitch", "-0.12", "--roll", "0",
                        "--frame-id", "base_link", "--child-frame-id", "camera"],
             parameters=[{"use_sim_time": True}], output="screen"),
        Node(package="tf2_ros", executable="static_transform_publisher", name="camera_optical",
             arguments=["--roll", "-1.5707963267948966", "--yaw", "-1.5707963267948966",
                        "--frame-id", "camera", "--child-frame-id", "camera_optical_frame"],
             parameters=[{"use_sim_time": True}], output="screen"),
        Node(package="jar_gazebo", executable="sim_rack_manager", name="sim_rack_manager",
             output="screen", parameters=[{"use_sim_time": True}]),
    ]

    if driver_available:
        description.append(TimerAction(period=1.0, actions=[Node(
            package="oradar_lidar", executable="oradar_scan", name="ms200", output="screen",
            condition=IfCondition(driver_selected),
            parameters=[{"device_model": "MS200", "frame_id": "laser", "scan_topic": "/scan",
                         "port_name": LaunchConfiguration("lidar_device"), "baudrate": 230400,
                         "angle_min": 0., "angle_max": 360., "range_min": .05, "range_max": 12.,
                         "clockwise": False, "motor_speed": 10}])]))
    else:
        description.append(TimerAction(period=1.0, actions=[LogInfo(
            msg="[sim_sil] oradar_lidar not installed; lidar:=driver would have no /scan")]))

    return LaunchDescription(description)
