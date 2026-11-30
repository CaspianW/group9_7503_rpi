"""Nav2 localization + navigation for the DASE7503 logistics robot.

Usage:
    ros2 launch jar_navigation navigation.launch.py map:=maps/game_field.yaml
The map must be created beforehand with:
    ros2 launch jar_navigation slam.launch.py        (drive around manually)
    ros2 run nav2_map_server map_saver_cli -f <map_dir>/game_field

Simulation: ros2 launch jar_gazebo sim_navigation.launch.py (starts Gazebo
+ bridge and passes use_sim_time:=true with the sim parameter file).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("jar_navigation")

    map_file = LaunchConfiguration("map")
    use_rviz = LaunchConfiguration("rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")

    controller_config = PythonExpression([
        "'omni' if '", LaunchConfiguration("controller_mode"),
        "' == 'omni' and '", LaunchConfiguration("lidar_mode"),
        "' == 'full' and '", LaunchConfiguration("allow_lateral_motion"),
        "' == 'true' else '", LaunchConfiguration("lidar_mode"), "'"])

    lifecycle_nodes = [
        "controller_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "velocity_smoother",
    ]

    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=os.path.join(pkg_dir, "maps", "game_field.yaml"),
                              description="Path to the map yaml file"),
        DeclareLaunchArgument("allow_lateral_motion", default_value="true", choices=["true","false"]),
        DeclareLaunchArgument("controller_mode", default_value="omni", choices=["omni","forward"]),
        DeclareLaunchArgument("lidar_mode", default_value="full", choices=["full","front120"]),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("rviz_config", default_value=os.path.join(pkg_dir,"rviz","jar_nav.rviz")),
        DeclareLaunchArgument("online_slam", default_value="false", choices=["true", "false"],
                              description="Use an already running SLAM map and TF instead of AMCL/map_server"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("params_file",
                              default_value=PathJoinSubstitution([pkg_dir,"config",["nav2_",controller_config,".yaml"]]),
                              description="Nav2 parameters yaml file"),

        # --- map + localization ---
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             condition=UnlessCondition(LaunchConfiguration("online_slam")),
             output="screen",
             parameters=[params_file,
                         {"yaml_filename": map_file, "use_sim_time": use_sim_time}]),
        Node(package="nav2_amcl", executable="amcl", name="amcl",
             condition=UnlessCondition(LaunchConfiguration("online_slam")),
             output="screen",
             parameters=[params_file, {"use_sim_time": use_sim_time}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization", output="screen",
             condition=UnlessCondition(LaunchConfiguration("online_slam")),
             parameters=[{"use_sim_time": use_sim_time,
                          "autostart": True,
                          "node_names": ["map_server", "amcl"]}]),

        # --- planning/control servers ---
        LifecycleNode(package="nav2_controller", executable="controller_server",
                      name="controller_server", namespace="", output="screen",
                      remappings=[("cmd_vel","/cmd_vel_nav")],
                      parameters=[params_file, {"use_sim_time": use_sim_time}]),
        LifecycleNode(package="nav2_planner", executable="planner_server",
                      name="planner_server", namespace="", output="screen",
                      parameters=[params_file, {"use_sim_time": use_sim_time}]),
        LifecycleNode(package="nav2_behaviors", executable="behavior_server",
                      name="behavior_server", namespace="", output="screen",
                      remappings=[("cmd_vel","/cmd_vel_nav")],
                      parameters=[params_file, {"use_sim_time": use_sim_time}]),
        LifecycleNode(package="nav2_bt_navigator", executable="bt_navigator",
                      name="bt_navigator", namespace="", output="screen",
                      parameters=[params_file, {"use_sim_time": use_sim_time, "default_nav_to_pose_bt_xml": os.path.join(pkg_dir,"config","navigate_safe.xml")}]),
        LifecycleNode(package="nav2_velocity_smoother", executable="velocity_smoother",
                      name="velocity_smoother", namespace="", output="screen",
                      remappings=[("cmd_vel","/cmd_vel_nav"),("cmd_vel_smoothed","/cmd_vel_smoothed")],
                      parameters=[params_file, {"use_sim_time": use_sim_time}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[{"use_sim_time": use_sim_time,
                          "autostart": True,
                          "node_names": lifecycle_nodes}]),

        # --- visualization ---
        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
             arguments=["-d", LaunchConfiguration("rviz_config")],
             parameters=[{"use_sim_time": use_sim_time}],
             condition=IfCondition(use_rviz)),
    ])
