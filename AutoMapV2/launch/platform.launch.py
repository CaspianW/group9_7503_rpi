"""Future opt-in platform startup: V8 hardware and map/AMCL only, no old mission."""
import json
from pathlib import Path
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    root=Path(__file__).resolve().parents[1]
    config=Path(os.environ.get('JAR_PI_CONFIG',str(Path.home()/'.config/jackandros/pi.yaml'))).expanduser().resolve()
    pi=yaml.safe_load(config.read_text())
    def resolve(name):
        value=Path(pi[name]).expanduser()
        return str((config.parent/value).resolve())
    mapping=yaml.safe_load(Path(resolve('mapping')).read_text())
    if Path(resolve('serial_dev')).resolve()==Path(resolve('lidar_dev')).resolve():
        raise ValueError('ESP32 and LiDAR must use independent serial devices')
    model=json.loads((root/'config/fixed_route.json').read_text())
    args=dict(base_transport='v8',serial_dev=resolve('serial_dev'),lidar_dev=resolve('lidar_dev'),
              camera_params_file=resolve('camera'),qr_identity_only='true',lidar_mode='full',
              allow_lateral_motion='true',self_filter_mode='geometry',known_obstacles_only='true',
              nav_scan_check='false',nav_map_check='false',
              chassis_bounds_json=json.dumps(model['assumptions']['chassis_bounds_base_link_m']))
    for key in ('laser_x','laser_y','laser_z','laser_yaw'):args[key]=str(mapping[key])
    if pi.get('odom_params'):args['odom_params_file']=resolve('odom_params')
    for key,value in zip(('rack_leg_x','rack_leg_y','rack_leg_radius'),model['assumptions']['leg_geometry_m']):args[key]=str(value)
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('jar_bringup'))/'launch/bringup.launch.py')),
            launch_arguments=args.items()),
        Node(package='nav2_map_server',executable='map_server',name='map_server',output='screen',
             parameters=[{'yaml_filename':str(root/'config/field.yaml'),'use_sim_time':False}]),
        Node(package='nav2_amcl',executable='amcl',name='amcl',output='screen',
             parameters=[str(root/'config/localization.yaml'),{'use_sim_time':False}]),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='auto_v2_localization',
             parameters=[{'autostart':True,'node_names':['map_server','amcl'],'use_sim_time':False}]),
    ])
