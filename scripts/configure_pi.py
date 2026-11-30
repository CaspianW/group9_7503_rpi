#!/usr/bin/env python3
"""Create site files once; redeployment preserves measured configuration."""
import argparse
from pathlib import Path
import shutil
import yaml

ROOT = Path(__file__).resolve().parents[1]


def configure(directory, serial, lidar):
    directory = Path(directory).expanduser().resolve()
    directory.mkdir(parents=True, exist_ok=True)
    sources = dict(field='jar_gazebo/config/field_config.yaml',
        mapping='jar_navigation/config/auto_mapping.yaml', mission='jar_mission_control/config/mission_params.yaml',
        camera='jar_bringup/config/camera.yaml', qr='jar_qr_scanner/config/params.yaml')
    cfg = dict(site_reviewed=False, serial_dev=serial, lidar_dev=lidar,
               runs=str(Path.home()/'jar_runs'), odom_params='')
    for key, source in sources.items():
        destination = directory/('auto_mapping.yaml' if key=='mapping' else key+'.yaml')
        if not destination.exists():
            shutil.copyfile(ROOT/'ros2_ws/src'/source, destination)
            if key == 'mission':
                data = yaml.safe_load(destination.read_text())
                field = yaml.safe_load(Path(cfg['field']).read_text())
                data['mission_control']['ros__parameters']['start_pose'] = [field['robot_spawn'][k] for k in ('x','y','yaw')]
                destination.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')
        cfg[key] = str(destination)
    target = directory/'pi.yaml'
    if target.exists():
        cfg.update(yaml.safe_load(target.read_text(encoding='utf-8')))
    cfg.update(serial_dev=serial, lidar_dev=lidar)
    temporary = target.with_suffix('.tmp')
    temporary.write_text('# Review physical site values before setting site_reviewed: true.\n'+yaml.safe_dump(cfg, sort_keys=False), encoding='utf-8')
    temporary.replace(target)
    print('Pi configuration:', target)
    print('Measured files preserved. Review site values; example coordinates are not physical calibration.')
    return target


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('serial_dev')
    parser.add_argument('lidar_dev')
    parser.add_argument('--directory', type=Path, default=Path.home()/'.config/jackandros')
    args = parser.parse_args()
    configure(args.directory, args.serial_dev, args.lidar_dev)
