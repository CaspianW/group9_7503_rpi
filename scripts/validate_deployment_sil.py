#!/usr/bin/env python3
"""Run the production Pi bringup against PTY protocol models and Gazebo."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int32, String
import yaml

from auto_map import empty_world, stop_process
from validate_v8_sil import Board, ROOT


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ)
    env['GZ_SIM_RESOURCE_PATH'] = str(ROOT/'ros2_ws/src/jar_gazebo/models')
    world = out/'world.sdf'
    empty_world(ROOT/'ros2_ws/src/jar_gazebo/worlds/game_field.sdf', world)
    config = yaml.safe_load((ROOT/'ros2_ws/src/jar_gazebo/config/bridge.yaml').read_text())
    names = {'/cmd_vel':'/sil/actuated', '/odom':'/sil/plant_odom', '/scan':'/sil/raw_scan'}
    config = [item for item in config if item['ros_topic_name'] in names]
    for item in config:
        item['ros_topic_name'] = names[item['ros_topic_name']]
    (out/'bridge.yaml').write_text(yaml.safe_dump(config))
    sources = [Path(__file__), ROOT/'scripts/validate_v8_sil.py', ROOT/'scripts/install_ms200.sh']
    for package in ('jar_bringup', 'jar_navigation'):
        sources.extend((ROOT/'ros2_ws/src'/package).rglob('*.py'))
    (out/'source_manifest.json').write_text(json.dumps({str(p.relative_to(ROOT)):
        hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}, indent=2))
    processes, logs = [], []
    def launch(command, name):
        log = (out/(name+'.log')).open('w'); logs.append(log)
        proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                env=env, start_new_session=True)
        processes.append(proc)
        return proc

    rclpy.init()
    board = Board(out)
    state = {'status':'', 'scan':0, 'lift':None, 'cmd':0.}
    board.create_subscription(String, '/motion_status', lambda m: state.update(status=m.data), 10)
    board.create_subscription(Int32, '/lifter_state', lambda m: state.update(lift=m.data), 10)
    board.create_subscription(LaserScan, '/scan', lambda m: state.update(scan=state['scan']+1), 10)
    board.create_subscription(Twist, '/cmd_vel', lambda m: state.update(cmd=m.linear.x), 10)
    owner = board.create_publisher(String, '/motion_source', 10)
    velocity = board.create_publisher(Twist, '/cmd_vel_teleop', 10)
    lift = board.create_publisher(Int32, '/lifter_command', 10)
    estop = board.create_publisher(Bool, '/emergency_stop', 10)
    results, observations = {}, []

    def run(seconds, moving=False, emergency=False):
        until = time.monotonic()+seconds
        while time.monotonic()<until:
            owner.publish(String(data='teleop'))
            msg = Twist(); msg.linear.x = .02 if moving else 0.
            velocity.publish(msg)
            estop.publish(Bool(data=emergency))
            rclpy.spin_once(board, timeout_sec=.01)
        observations.append(dict(state, enabled=board.enabled, actual_vx=board.actual.linear.x))

    try:
        launch(['gz','sim','-s','-r',str(world)], 'gazebo')
        launch(['ros2','run','ros_gz_bridge','parameter_bridge','--ros-args',
                '-p','config_file:='+str(out/'bridge.yaml')], 'plant_bridge')
        bringup = launch(['ros2','launch','jar_bringup','bringup.launch.py',
            'serial_dev:='+str(board.device), 'lidar_dev:='+str(board.lidar_device),
            'camera:=false', 'qr_scanner:=false', 'self_filter_mode:=geometry',
            'laser_x:=0.10819', 'laser_y:=-0.0049', 'laser_z:=0.094'], 'bringup')
        deadline = time.monotonic()+40
        while time.monotonic()<deadline and not (state['scan']>5 and board.plant_seen and state['status']):
            run(.1)
        results['production_bringup'] = state['scan']>5 and board.plant_seen and bool(state['status'])
        lift.publish(Int32(data=200)); run(2.)
        results['lowered_feedback'] = state['lift']==200
        run(2., moving=True)
        results['supervised_motion'] = state['status']=='ready' and board.actual.linear.x>.005
        run(1., moving=True, emergency=True)
        results['emergency_stop'] = state['status']=='emergency_stop' and state['cmd']==0 and abs(board.actual.linear.x)<.005
        run(1., moving=True)
        results['estop_release_fresh_command'] = state['status']=='ready' and board.enabled
        board.lidar_drop=True; run(2., moving=True)
        results['lidar_loss_stops_base'] = state['status']=='sensor_timeout' and state['cmd']==0 and abs(board.actual.linear.x)<.005
        board.lidar_drop=False; run(3., moving=True)
        results['lidar_recovery'] = state['status']=='ready' and board.enabled
        board.drop=True; run(2., moving=True)
        results['base_feedback_loss_stops'] = not board.enabled and abs(board.actual.linear.x)<.005
        board.drop=False; run(3.)
        results['base_recovery_without_motion'] = state['cmd']==0 and abs(board.actual.linear.x)<.005
        run(1., moving=True)
        results['base_recovery_fresh_command'] = state['status']=='ready' and board.enabled
        lift.publish(Int32(data=25)); run(.5, moving=True)
        results['lift_motion_inhibit'] = not board.enabled
        run(5.)
        results['raised_feedback'] = state['lift']==25
        board.replug_lidar()
        run(5.)
        before = state['scan']; run(2.)
        results['lidar_usb_replug_recovers'] = state['scan']>before and state['status']=='ready'
        run(1., moving=True)
        # ros2 launch forwards SIGINT itself; avoid double-signalling its nodes.
        stop_process(bringup, leader_only=True); run(.5)
        results['shutdown_stops_base'] = not board.enabled and abs(board.actual.linear.x)<.005
        results['bringup_clean_shutdown'] = bringup.returncode == 0 and 'Traceback' not in (out/'bringup.log').read_text()
    finally:
        board.stop(); board.plant.publish(Twist())
        for proc in reversed(processes): stop_process(proc)
        for log in logs: log.close()
        (out/'report.json').write_text(json.dumps(dict(checks=results, observations=observations,
            scope='Production Pi launch on x86 Ubuntu; PTY board/lidar models; Gazebo chassis; geometry filter; no camera/SLAM mission or ARM/electrical validation'),indent=2))
        (out/'serial_commands.json').write_text(json.dumps(board.commands,indent=2))
        board.destroy_node(); rclpy.shutdown()
        for fd in (board.master, board.slave, board.lidar_master, board.lidar_slave): os.close(fd)
    return 0 if len(results)==15 and all(results.values()) else 1


if __name__=='__main__':
    raise SystemExit(main())
