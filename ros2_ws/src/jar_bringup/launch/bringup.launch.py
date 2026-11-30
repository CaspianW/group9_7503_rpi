"""Master bringup for the DASE7503 logistics robot (Raspberry Pi 5 side).

Starts (all optional via arguments):
  - v8 text serial bridge (or micro-ROS agent when selected)
  - MS200 lidar driver (package oradar_lidar)
  - Raspberry Pi camera node (package camera_ros)
  - static TF publishers (lidar frame)
  - QR code scanner

Usage:
    ros2 launch jar_bringup bringup.launch.py
    ros2 launch jar_bringup bringup.launch.py serial_dev:=/dev/ttyACM0 camera:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


V8_SERIAL_DEVICE = "/dev/serial/by-id/usb-Silicon_Labs_ea60_0001-if00-port0"


def start_base_transport(context):
    transport = LaunchConfiguration("base_transport").perform(context)
    device = LaunchConfiguration("serial_dev").perform(context)
    baud = LaunchConfiguration("serial_baud").perform(context)
    if transport == "v8":
        device = device or V8_SERIAL_DEVICE
        baud = baud or "921600"
    else:
        device = device or "/dev/ttyUSB0"
        baud = baud or "115200"

    lidar_device = LaunchConfiguration("lidar_dev").perform(context)
    try:
        same_device = os.path.samefile(device, lidar_device)
    except OSError:
        same_device = os.path.realpath(device) == os.path.realpath(lidar_device)
    if same_device:
        raise ValueError("The ESP32 and lidar serial paths resolve to the same device")
    try:
        baud_rate = int(baud)
    except ValueError as exc:
        raise ValueError("serial_baud must be a positive integer") from exc
    if baud_rate <= 0:
        raise ValueError("serial_baud must be a positive integer")

    if transport == "v8":
        odom_params = LaunchConfiguration("odom_params_file").perform(context)
        return [Node(
            package="jar_bringup",
            executable="v8_serial_bridge",
            parameters=([os.path.expanduser(odom_params)] if odom_params else [])
                       + [{"serial_dev": device, "serial_baud": baud_rate}],
            output="screen",
        )]
    return [ExecuteProcess(
        cmd=["ros2", "run", "micro_ros_agent", "micro_ros_agent",
             "serial", "--dev", device, "-b", str(baud_rate)],
        output="screen",
    )]


def generate_launch_description():
    pkg_dir = get_package_share_directory("jar_bringup")

    start_agent = LaunchConfiguration("agent")
    start_lidar = LaunchConfiguration("lidar")
    start_camera = LaunchConfiguration("camera")
    start_qr = LaunchConfiguration("qr_scanner")
    laser_frame = LaunchConfiguration("laser_frame")

    # Optional external packages (checked at launch time)
    lidar_package = None
    for candidate in ("oradar_lidar", "oradar_lidar_ms200"):
        try:
            get_package_share_directory(candidate);lidar_package=candidate;break
        except Exception:pass

    camera_pkg_found = True
    try:
        get_package_share_directory("camera_ros")
    except Exception:
        camera_pkg_found = False

    return LaunchDescription([
        DeclareLaunchArgument("self_filter_profile", default_value="~/.config/jackandros/self_filter.yaml"),
        DeclareLaunchArgument("self_filter_required", default_value="false"),
        DeclareLaunchArgument("self_filter_mode", default_value="profile", choices=["profile","geometry"]),
        DeclareLaunchArgument("front_lateral_speed", default_value="0.12"),
        DeclareLaunchArgument("allow_lateral_motion", default_value="true", choices=["true","false"]),
        DeclareLaunchArgument("lidar_mode", default_value="full", choices=["full","front120"]),
        DeclareLaunchArgument("nav_map_check", default_value="true", choices=["true","false"],
                              description="Stop autonomous commands on costmap-grid collisions"),
        DeclareLaunchArgument("nav_scan_check", default_value="true", choices=["true","false"],
                              description="Stop autonomous commands on filtered-scan collisions"),
        DeclareLaunchArgument("base_transport", default_value="v8", choices=["v8", "microros"]),
        DeclareLaunchArgument("odom_params_file", default_value="",
                              description="Optional v8 calibrated odometry YAML"),
        DeclareLaunchArgument("serial_dev", default_value="",
                              description="ESP32 USB serial port. Default: CP2102 by-id for v8, /dev/ttyUSB0 for microros"),
        DeclareLaunchArgument("serial_baud", default_value="",
                              description="ESP32 serial baud. Default: 921600 for v8, 115200 for microros"),
        DeclareLaunchArgument("lidar_dev", default_value=os.environ.get("JAR_MS200", "/dev/ttyACM0")),
        DeclareLaunchArgument("lidar_baud", default_value="230400"),
        DeclareLaunchArgument("camera_params_file", default_value=os.path.join(pkg_dir,"config","camera.yaml")),
        DeclareLaunchArgument("agent", default_value="true", description="Start the selected ESP32 base transport"),
        DeclareLaunchArgument("lidar", default_value="true"),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("qr_scanner", default_value="true"),
        DeclareLaunchArgument("qr_identity_only", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("laser_frame", default_value="laser"),
        DeclareLaunchArgument("laser_x", default_value="0.105"),
        DeclareLaunchArgument("laser_y", default_value="0.0"),
        DeclareLaunchArgument("laser_z", default_value="0.1567"),
        DeclareLaunchArgument("laser_yaw", default_value="0.0"),
        DeclareLaunchArgument("rack_leg_x", default_value="0.057"),
        DeclareLaunchArgument("rack_leg_y", default_value="0.153"),
        DeclareLaunchArgument("rack_leg_radius", default_value="0.008"),
        DeclareLaunchArgument("known_obstacles_only", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("dock_map_fallback", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("chassis_bounds_json", default_value=""),

        Node(package="jar_navigation", executable="motion_supervisor",
             parameters=[{"self_filter_profile":LaunchConfiguration("self_filter_profile"),"self_filter_required":ParameterValue(LaunchConfiguration("self_filter_required"),value_type=bool),"laser_z":ParameterValue(LaunchConfiguration("laser_z"),value_type=float),"publish_odom_tf": True,"front_lateral_speed":ParameterValue(LaunchConfiguration("front_lateral_speed"),value_type=float), "allow_lateral_motion":ParameterValue(LaunchConfiguration("allow_lateral_motion"),value_type=bool),"lidar_mode":LaunchConfiguration("lidar_mode"),
                          "self_filter_mode":LaunchConfiguration("self_filter_mode"),
                          "chassis_bounds_json":ParameterValue(LaunchConfiguration("chassis_bounds_json"),value_type=str),
                          "rack_leg_x":ParameterValue(LaunchConfiguration("rack_leg_x"),value_type=float),
                          "rack_leg_y":ParameterValue(LaunchConfiguration("rack_leg_y"),value_type=float),
                          "rack_leg_radius":ParameterValue(LaunchConfiguration("rack_leg_radius"),value_type=float),
                          "known_obstacles_only":ParameterValue(LaunchConfiguration("known_obstacles_only"),value_type=bool),
                          "dock_map_fallback":ParameterValue(LaunchConfiguration("dock_map_fallback"),value_type=bool),
                          "nav_map_check":ParameterValue(LaunchConfiguration("nav_map_check"),value_type=bool),
                          "nav_scan_check":ParameterValue(LaunchConfiguration("nav_scan_check"),value_type=bool),
                          "laser_x":ParameterValue(LaunchConfiguration("laser_x"),value_type=float),
                          "laser_y":ParameterValue(LaunchConfiguration("laser_y"),value_type=float),
                          "laser_yaw":ParameterValue(LaunchConfiguration("laser_yaw"),value_type=float)}]),
        OpaqueFunction(
            function=start_base_transport,
            condition=IfCondition(start_agent),
        ),

        # ---- MS200 lidar driver ----
        GroupAction(
            condition=IfCondition(start_lidar),
            actions=[Node(package=lidar_package,executable="oradar_scan",name="ms200",output="screen",
                parameters=[{"device_model":"MS200","frame_id":laser_frame,"scan_topic":"/scan",
                    "port_name":LaunchConfiguration("lidar_dev"),
                    "baudrate":ParameterValue(LaunchConfiguration("lidar_baud"),value_type=int),
                    "angle_min":0.,"angle_max":360.,"range_min":.05,"range_max":12.,
                    "clockwise":False,"motor_speed":10}])]
            if lidar_package is not None else [TimerAction(
                period=2.0,
                actions=[LogInfo(msg="[bringup] NOTE: install the MS200 driver "
                                      "(https://github.com/Alliance-Algorithm/oradar_ros2_driver) "
                                      "if the lidar node is missing")])],
        ),

        # ---- camera (libcamera-based camera_ros node) ----
        GroupAction(
            condition=IfCondition(start_camera),
            actions=[Node(
                package="camera_ros",
                executable="camera_node",
                name="camera",
                output="screen",
                parameters=[LaunchConfiguration("camera_params_file")],
                remappings=[("~/image_raw","/camera/image_raw"),("~/camera_info","/camera/camera_info")],
            )] if camera_pkg_found else [TimerAction(
                period=2.0,
                actions=[LogInfo(msg="[bringup] NOTE: camera_ros not installed - "
                                      "start your camera node manually or set camera:=false")])],
        ),

        # ---- static TF for the lidar frame (adjust x/y/z to your mounting) ----
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_laser",
            arguments=[LaunchConfiguration("laser_x"),LaunchConfiguration("laser_y"),
                       LaunchConfiguration("laser_z"),LaunchConfiguration("laser_yaw"),
                       "0", "0", "base_link", laser_frame],
            output="screen",
        ),

        # ---- QR code scanner ----
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("jar_qr_scanner"),
                         "launch", "qr_scanner.launch.py")),
            launch_arguments={"identity_only":LaunchConfiguration("qr_identity_only")}.items(),
            condition=IfCondition(start_qr),
        ),
    ])
