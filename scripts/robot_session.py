#!/usr/bin/env python3
"""Pi session entry: mission, check, camera, calibration, or mapping maintenance."""
import argparse
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml

from auto_map import ROOT, stop_process, validate_config
from jar_navigation.self_filter import validate_profile


def read_yaml(path):
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


def load_config(path):
    cfg = read_yaml(path)
    for key in ('serial_dev', 'lidar_dev', 'field', 'mapping', 'mission', 'camera', 'qr', 'runs'):
        cfg[key] = str(Path(cfg[key]).expanduser().resolve())
    if cfg.get('odom_params'):
        cfg['odom_params'] = str(Path(cfg['odom_params']).expanduser().resolve())
        read_yaml(cfg['odom_params'])
    for key in ('field', 'mapping', 'mission', 'camera', 'qr'):
        read_yaml(cfg[key])
    mapping = read_yaml(cfg['mapping'])
    validate_config(mapping)
    mission = read_yaml(cfg['mission'])['mission_control']['ros__parameters']
    if (mission.get('lifter_up_angle'), mission.get('lifter_down_angle')) != (20, 160):
        raise ValueError('Hardware requires lifter_up_angle=20, lifter_down_angle=160')
    if mission.get('use_sim_time') or mission.get('sim_mode') or mission.get('online_slam'):
        raise ValueError('Pi saved-map mission must use real time and sim_mode/online_slam=false')
    return cfg


def checked_bundle(directory, cfg):
    directory = Path(directory).resolve()
    report = json.loads((directory/'mapping_report.json').read_text())
    if not report.get('success') or report.get('mode') != 'pi':
        raise ValueError('Select a successful REAL Pi map; simulated/failed maps are not accepted')
    inputs = json.loads((directory/'hardware_inputs.json').read_text())
    if inputs != hardware_inputs(cfg):
        raise ValueError('Mapping/odometry configuration changed; remap with the current calibration')
    for name in ('game.yaml', 'game.pgm', 'game.self_filter.yaml', 'frames.yaml'):
        if hashlib.sha256((directory/name).read_bytes()).hexdigest() != report['files'][name]:
            raise ValueError('Map bundle hash mismatch: '+name)
    mount = read_yaml(cfg['mapping'])
    validate_profile(read_yaml(directory/'game.self_filter.yaml'),
                     tuple(mount['laser_'+k] for k in ('x', 'y', 'z', 'yaw')))
    if read_yaml(directory/'field.yaml') != read_yaml(cfg['field']):
        raise ValueError('Surveyed field changed; remap before using this bundle')
    start = read_yaml(directory/'frames.yaml')['start_pose']
    mission = read_yaml(cfg['mission'])['mission_control']['ros__parameters']
    if any(abs(a-b) > 1e-6 for a,b in zip(start, mission['start_pose'])) or len(mission['start_pose']) != 3:
        raise ValueError('mission.start_pose must match saved frames.yaml; place robot at that physical mark')
    return directory


def hardware_inputs(cfg):
    return {key: hashlib.sha256(Path(cfg[key]).read_bytes()).hexdigest() if cfg.get(key) else None
            for key in ('field','mapping','odom_params')}


def bringup_command(cfg, profile=None):
    mount = read_yaml(cfg['mapping'])
    args = ['ros2', 'launch', 'jar_bringup', 'bringup.launch.py',
            'base_transport:=v8', 'serial_dev:='+cfg['serial_dev'], 'lidar_dev:='+cfg['lidar_dev'],
            'qr_scanner:=false', 'camera:='+str(profile is not None).lower(),
            'camera_params_file:='+cfg['camera'], 'self_filter_required:='+str(profile is not None).lower(),
            'self_filter_mode:='+('profile' if profile else 'geometry')]
    args += [key+':='+str(mount[key]) for key in ('laser_x','laser_y','laser_z','laser_yaw')]
    if profile:
        args += ['self_filter_profile:='+str(profile)]
    if cfg.get('odom_params'):
        args += ['odom_params_file:='+cfg['odom_params']]
    return args


def preflight(cfg, action):
    if action == 'camera':
        subprocess.run(['ros2','pkg','prefix','camera_ros'], check=True, capture_output=True, timeout=10)
        return
    if cfg.get('site_reviewed') is not True:
        raise ValueError('Review measured field/start/rack poses, laser/camera mount and lift travel; then set site_reviewed: true in pi.yaml')
    if os.environ.get('ROS_DISTRO') != 'jazzy':
        raise RuntimeError('Use robot.sh with the deployed Jazzy workspace')
    if Path(cfg['serial_dev']).resolve() == Path(cfg['lidar_dev']).resolve():
        raise ValueError('ESP32 and MS200 must be different serial devices')
    for key in ('serial_dev','lidar_dev'):
        device = Path(cfg[key])
        if not device.is_char_device() or not os.access(device, os.R_OK | os.W_OK):
            raise ValueError('Missing device or dialout permission: '+str(device))
        busy = subprocess.run(['fuser', str(device)], capture_output=True)
        if busy.returncode == 0:
            raise RuntimeError('Serial device already in use: '+str(device))
        if busy.returncode != 1:
            raise RuntimeError('Could not check serial ownership: '+str(device))
    packages = ['jar_bringup','jar_navigation','jar_mission_control','jar_qr_scanner','oradar_lidar']
    if action in ('mission','check'):
        packages += ['camera_ros']
    for package in packages:
        subprocess.run(['ros2','pkg','prefix',package], check=True, capture_output=True, timeout=10)
    nodes = subprocess.run(['ros2','node','list','--no-daemon'], capture_output=True, text=True, check=True, timeout=15).stdout
    if any(name in nodes for name in ('motion_supervisor','v8_serial_bridge','slam_toolbox','amcl','mission_control','prior_auto_mapper','controller_server')):
        raise RuntimeError('Control/localization nodes already running; stop the previous session first')


def wait_live(profile=None, lower=False, timeout=45.):
    """Require current sensor data; never publish a chassis command or fake QR."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan, Image, CameraInfo
    from std_msgs.msg import String, Int32
    rclpy.init()
    node = rclpy.create_node('pi_session_check')
    seen = {}
    def receive(key, valid, msg):
        if valid(msg):
            seen[key] = time.monotonic()
        else:
            seen.pop(key, None)
    def fresh(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        return 0 <= node.get_clock().now().nanoseconds/1e9-stamp < 1.
    required = ['odom', 'scan']
    node.create_subscription(Odometry, '/odom', lambda m: receive('odom', fresh, m), qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan_filtered', lambda m: receive('scan',
        lambda s: fresh(s) and sum(math.isfinite(v) and s.range_min <= v <= s.range_max for v in s.ranges) >= 10, m), qos_profile_sensor_data)
    if profile:
        required += ['image', 'camera_info', 'profile']
        node.create_subscription(Image, '/camera/image_raw', lambda m: receive('image',
            lambda v: fresh(v) and v.width > 0 and len(v.data) > 0, m), qos_profile_sensor_data)
        node.create_subscription(CameraInfo, '/camera/camera_info', lambda m: receive('camera_info',
            lambda v: fresh(v) and v.k[0] > 0 and v.k[4] > 0, m), qos_profile_sensor_data)
        digest = hashlib.sha256(Path(profile).read_bytes()).hexdigest()
        def filter_status(msg):
            try:
                data = json.loads(msg.data)
                receive('profile', lambda _: data.get('loaded') and data.get('sha256') == digest, msg)
            except (ValueError, TypeError):
                seen.pop('profile', None)
        node.create_subscription(String, '/self_filter_status', filter_status, 10)
    lift = node.create_publisher(Int32, '/lifter_command', 1)
    if lower:
        required += ['lift_down']
        node.create_subscription(Int32, '/lifter_state', lambda m: receive('lift_down', lambda v: v.data == 160, m), 10)
    deadline, last_lift = time.monotonic()+timeout, -1e9
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if lower and 'lift_down' not in seen and lift.get_subscription_count() and now-last_lift > 10:
                lift.publish(Int32(data=160)); last_lift = now
            missing = [key for key in required if now-seen.get(key, -1e9) > 1.]
            if not missing:
                for topic in ('/cmd_vel','/odom','/scan'):
                    if node.count_publishers(topic) != 1:
                        raise RuntimeError('Expected exactly one publisher: '+topic)
                return
        raise RuntimeError('Live preflight timed out; missing/stale: '+', '.join(missing))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def run(cfg, action, output=None, map_dir=None):
    import fcntl
    runs = Path(cfg['runs']); runs.mkdir(parents=True, exist_ok=True)
    lock = (runs/'session.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise RuntimeError('Mapping/calibration/mission already running')
    preflight(cfg, action)
    if action == 'check':
        print('Static device/package/config checks passed; live sensors and mechanics not yet verified.', flush=True)
        return 0
    bundle = None
    if action == 'mission':
        selected = map_dir or (runs/'active_map.txt').read_text().strip()
        bundle = checked_bundle(selected, cfg)
    out = Path(output).expanduser().resolve() if output else runs/(action+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    children, logs = [], []
    def launch(command, name, console=False):
        log = None if console else (out/(name+'.log')).open('w', encoding='utf-8')
        if log: logs.append(log)
        p = subprocess.Popen(command, stdout=log, stderr=None if console else subprocess.STDOUT, start_new_session=True)
        children.append(p)
        return p
    def wait(p):
        while p.poll() is None:
            if any(c is not p and c.poll() is not None for c in children):
                raise RuntimeError('A supporting process exited; see '+str(out))
            time.sleep(.2)
        if p.returncode:
            raise RuntimeError('Command failed; see '+str(out))
    print('Session: '+str(out), flush=True)
    try:
        if action == 'map':
            command = [sys.executable, str(ROOT/'scripts/auto_map.py'), '--mode','pi','--output',str(out),
                '--field',cfg['field'],'--config',cfg['mapping'],'--serial-dev',cfg['serial_dev'],'--lidar-dev',cfg['lidar_dev']]
            if cfg.get('odom_params'):
                command += ['--odom-params-file',cfg['odom_params']]
            wait(launch(command, 'mapping', console=True))
            (out/'hardware_inputs.json').write_text(json.dumps(hardware_inputs(cfg), indent=2))
            checked_bundle(out, cfg)
            temporary = runs/'active_map.tmp'
            temporary.write_text(str(out)+'\n'); temporary.replace(runs/'active_map.txt')
            print('Accepted map selected for mission: '+str(out), flush=True)
            return 0
        out.mkdir(parents=True, exist_ok=False)
        (out/'pi_config.yaml').write_text(yaml.safe_dump(cfg), encoding='utf-8')
        if action == 'camera':
            print('Camera only; chassis is not started. Ctrl+C after saving camera calibration.', flush=True)
            wait(launch(['ros2','run','camera_ros','camera_node','--ros-args','--params-file',cfg['camera'],
                '-r','__node:=camera','-r','~/image_raw:=/camera/image_raw',
                '-r','~/camera_info:=/camera/camera_info'], 'camera'))
            return 0
        profile = bundle/'game.self_filter.yaml' if bundle else None
        launch(bringup_command(cfg, profile), 'bringup')
        wait_live(profile, lower=action == 'calibrate')
        if action == 'calibrate':
            subprocess.run(['ros2', 'param', 'set', '/motion_supervisor',
                            'teleop_no_obstacle_check', 'true'], check=True, timeout=10)
            wait(launch([sys.executable,str(ROOT/'scripts/calibrate_odometry.py'),'--output',str(out/'odometry')], 'calibrate', console=True))
            accepted = list((out/'odometry').glob('*/final.yaml'))
            if len(accepted) != 1:
                raise RuntimeError('No accepted final odometry calibration; finish x/y/yaw checks and type final before quit')
            cfg['odom_params'] = str(accepted[0])
            print('Accepted odometry selected: '+cfg['odom_params']+'; rebuild the map after changing odometry.', flush=True)
            return 0
        launch(['ros2','launch','jar_qr_scanner','qr_scanner.launch.py','params_file:='+cfg['qr'],'use_sim_time:=false'], 'qr')
        launch(['ros2','launch','jar_navigation','navigation.launch.py','map:='+str(bundle/'game.yaml'),
                'controller_mode:=omni','lidar_mode:=full','use_sim_time:=false','rviz:=false'], 'navigation')
        params = read_yaml(cfg['mission'])
        params['mission_control']['ros__parameters'].update(report_path=str(out/'mission_result.json'))
        params['mission_control']['ros__parameters'].setdefault('boot_timeout_s',90.)
        mission_file = out/'mission.yaml'
        mission_file.write_text(yaml.safe_dump(params), encoding='utf-8')
        print('Starting mission; real START QR remains required. Space on remote takes manual control and cancels.', flush=True)
        wait(launch(['ros2','run','jar_mission_control','mission_node','--ros-args',
                    '--params-file',str(mission_file)], 'mission'))
        report = json.loads((out/'mission_result.json').read_text())
        if not report.get('success'):
            raise RuntimeError('Mission failed: '+str(report.get('reason')))
        return 0
    finally:
        for child in reversed(children):
            stop_process(child)
        for log in logs:
            log.close()
        lock.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['check','camera','calibrate','map','mission','saved-map-mission'])
    parser.add_argument('--config', type=Path,
                        default=Path(os.environ.get('JAR_PI_CONFIG',Path.home()/'.config/jackandros/pi.yaml')))
    parser.add_argument('--output')
    parser.add_argument('--map', dest='map_dir')
    args, launch_args = parser.parse_known_args()
    if args.action == 'mission':
        if args.output or args.map_dir:
            parser.error('mission uses start_mission.sh launch arguments; --map/--output belong to saved-map-mission maintenance')
        env = dict(os.environ, JAR_PI_CONFIG=str(args.config.expanduser().resolve()))
        os.execvpe('bash', ['bash', str(ROOT/'start_mission.sh'), *launch_args], env)
    if launch_args:
        parser.error('unrecognized arguments: '+' '.join(launch_args))
    def interrupted(signum, frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupted)
    try:
        cfg = load_config(args.config)
        action = 'mission' if args.action == 'saved-map-mission' else args.action
        result = run(cfg, action, args.output, args.map_dir)
        if args.action == 'calibrate' and result == 0:
            temporary = args.config.with_suffix('.tmp')
            temporary.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding='utf-8')
            temporary.replace(args.config)
        return result
    except (Exception, KeyboardInterrupt) as exc:
        print('Session stopped: '+(str(exc) or 'operator interruption'), file=sys.stderr, flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
