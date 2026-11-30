#!/usr/bin/env python3
"""Live Gazebo emergency-stop and bridge-dropout checks; isolated ROS domain required."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from auto_map import stop_process


def main():
    out = Path('runs/sensor_faults')
    out.mkdir(parents=True, exist_ok=False)
    log = (out/'launch.log').open('w')
    proc = subprocess.Popen(['ros2','launch','jar_gazebo','sim_field.launch.py',
        'gui:=false','self_filter_mode:=geometry'], stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('fault_validation')
    state = {'status': '', 'commands': []}
    node.create_subscription(String, '/motion_status', lambda m: state.update(status=m.data), 10)
    node.create_subscription(Twist, '/cmd_vel', lambda m: state['commands'].append(
        (time.monotonic(), m.linear.x, m.linear.y, m.angular.z)), 10)
    owner = node.create_publisher(String, '/motion_source', 10)
    velocity = node.create_publisher(Twist, '/cmd_vel_teleop', 10)
    estop = node.create_publisher(Bool, '/emergency_stop', 10)
    results = {}
    bridge = None

    def sample(seconds, stopped=False):
        start = time.monotonic()
        while time.monotonic()-start < seconds:
            owner.publish(String(data='teleop'))
            cmd = Twist()
            cmd.linear.x = .02
            velocity.publish(cmd)
            estop.publish(Bool(data=stopped))
            rclpy.spin_once(node, timeout_sec=.02)
        return [v[1:] for v in state['commands'] if v[0] > start+.5]

    try:
        deadline = time.monotonic()+45
        while state['status'] not in ('ready', 'command_timeout') and time.monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        moving = sample(2.)
        results['baseline_motion'] = any(abs(v[0]) > .001 for v in moving)
        stopped = sample(2., True)
        results['emergency_stop'] = bool(stopped) and all(not any(v) for v in stopped) and state['status']=='emergency_stop'
        sample(1.)
        # Select only this test's bridge by its unique ROS domain environment.
        domain = ('ROS_DOMAIN_ID='+os.environ['ROS_DOMAIN_ID']).encode()
        for entry in Path('/proc').iterdir():
            try:
                if entry.name.isdigit() and b'parameter_bridge' in (entry/'cmdline').read_bytes() and domain in (entry/'environ').read_bytes().split(b'\0'):
                    bridge = int(entry.name)
                    break
            except (OSError, PermissionError):
                continue
        if bridge is None:
            raise RuntimeError('Cannot identify isolated bridge for fault injection')
        os.kill(bridge, signal.SIGSTOP)
        samples = sample(3.)
        results['sensor_dropout'] = bool(samples) and all(not any(v) for v in samples[-10:]) and state['status']=='sensor_timeout'
        os.kill(bridge, signal.SIGCONT)
        bridge = None
        results['sensor_recovery'] = any(abs(v[0])>.001 for v in sample(3.))
    finally:
        if bridge is not None:
            os.kill(bridge, signal.SIGCONT)
        velocity.publish(Twist())
        owner.publish(String(data='stop'))
        node.destroy_node()
        rclpy.shutdown()
        stop_process(proc)
        log.close()
        (out/'report.json').write_text(json.dumps(results, indent=2))
    return 0 if len(results)==4 and all(results.values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
