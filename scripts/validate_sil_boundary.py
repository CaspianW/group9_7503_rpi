#!/usr/bin/env python3
"""Measure whether the real base boundary is actually in the loop.

The point of ``sim_sil.launch.py`` is that Gazebo no longer publishes /odom or
odom->base_link: both come from the production bridge and supervisor.  This
script proves that, and measures how far the reported odometry is from the
Gazebo ground truth under the injected metrology errors.

Checks
  1. gated_odom             uncalibrated board -> no /odom, no odom->base_link TF
  2. calibration_release    /sil/calibrate -> /odom appears
  3. motion_reached_plant   the teleop command actually moved the robot
  4. scale_error_visible    odom displacement / ground-truth displacement
  5. yaw_error_visible      pure translation must leak yaw with per-wheel spread
  6. link_drop_silences     SIL link drop -> odom stops, supervisor times out
  7. link_recovery          undrop -> odom resumes

Usage (VM, headless):
    xvfb-run -a python3 scripts/validate_sil_boundary.py --output runs/sil_boundary
    # or against a stack the user already started with wipe_nvs:=true
    python3 scripts/validate_sil_boundary.py --output runs/sil_boundary --attach
"""

import argparse
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_of(quaternion):
    return math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1 - 2 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))


class Probe(Node):
    def __init__(self):
        super().__init__('sil_boundary_probe')
        self.odom = None
        self.gt = None
        self.odom_count = 0
        self.scan_count = 0
        self.status = ''
        self.v8 = ''
        self.statuses = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PoseStamped, '/sim_gt_pose', self.on_gt, 10)
        self.create_subscription(String, '/motion_status', self.on_status, 10)
        self.create_subscription(String, '/v8_status', lambda m: setattr(self, 'v8', m.data), 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.teleop = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.active = self.create_publisher(Bool, '/teleop_active', 10)
        self.fault = self.create_publisher(String, '/sil/fault', 10)
        self.calibrate_client = self.create_client(Trigger, '/sil/calibrate')

    def on_odom(self, msg):
        self.odom = msg
        self.odom_count += 1

    def on_gt(self, msg):
        self.gt = msg

    def on_scan(self, msg):
        self.scan_count += 1

    def on_status(self, msg):
        self.status = msg.data
        self.statuses[msg.data] = self.statuses.get(msg.data, 0) + 1

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_for(self, predicate, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def tf_available(self):
        try:
            self.buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
            return True
        except TransformException:
            return False

    def pose(self):
        if self.odom is None or self.gt is None:
            return None
        position, orientation = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        truth = self.gt.pose
        return ((position.x, position.y, yaw_of(orientation)),
                (truth.position.x, truth.position.y, yaw_of(truth.orientation)))

    def drive(self, seconds, twist):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.active.publish(Bool(data=True))
            self.teleop.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.teleop.publish(Twist())
        self.active.publish(Bool(data=False))
        self.spin(0.5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--attach', action='store_true',
                        help='Use an already running stack instead of launching one')
    parser.add_argument('--slip', default='0.03')
    parser.add_argument('--wheel-scale-spread', default='0.06')
    parser.add_argument('--keep-running', action='store_true',
                        help='Do not kill the launched stack at the end')
    args = parser.parse_args()
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=False)

    processes = []
    if not args.attach:
        command = ['ros2', 'launch', 'jar_gazebo', 'sim_sil.launch.py',
                   'gui:=false', 'rviz:=false', 'wipe_nvs:=true',
                   f'slip:={args.slip}', f'wheel_scale_spread:={args.wheel_scale_spread}',
                   'lag_tau:=0.06', 'quantum:=0.002']
        log = (out / 'launch.log').open('w')
        processes.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                          start_new_session=True))

    rclpy.init()
    probe = Probe()
    checks, measurements = {}, {}
    try:
        checks['plant_ready'] = probe.wait_for(
            lambda: probe.gt is not None and probe.scan_count > 5, 120.)

        # 1. the uncalibrated gate - the failure that hardware shows and
        #    Gazebo cannot: no bridge output means no odom and no TF at all.
        probe.spin(2.)
        before = probe.odom_count
        probe.spin(4.)
        checks['gated_odom'] = (probe.odom_count == before and not probe.tf_available())
        status = {}
        try:
            status = json.loads(probe.v8 or '{}')
        except ValueError:
            pass
        measurements['drive_ready_uncalibrated'] = status.get('drive_ready')
        measurements['calibrated_mask_uncalibrated'] = status.get('calibrated_mask')

        # 2. calibration releases the gate
        if probe.calibrate_client.wait_for_service(timeout_sec=10.):
            probe.calibrate_client.call_async(Trigger.Request())
        checks['calibration_release'] = probe.wait_for(lambda: probe.odom_count > 0, 30.)
        checks['tf_from_supervisor'] = probe.wait_for(probe.tf_available, 10.)

        # 4./5. drive straight and compare against Gazebo ground truth
        start = probe.pose()
        probe.drive(8., Twist(linear=Vector3(x=0.08)))
        probe.spin(0.5)
        end = probe.pose()
        if start and end:
            heading = start[1][2]
            odom_dx = ((end[0][0] - start[0][0]) * math.cos(heading)
                       + (end[0][1] - start[0][1]) * math.sin(heading))
            gt_dx = ((end[1][0] - start[1][0]) * math.cos(heading)
                     + (end[1][1] - start[1][1]) * math.sin(heading))
            measurements['odom_forward_m'] = round(odom_dx, 4)
            measurements['truth_forward_m'] = round(gt_dx, 4)
            measurements['scale_ratio'] = round(odom_dx / gt_dx, 4) if abs(gt_dx) > 0.05 else None
            measurements['odom_yaw_deg'] = round(math.degrees(end[0][2] - start[0][2]), 3)
            measurements['truth_yaw_deg'] = round(math.degrees(end[1][2] - start[1][2]), 3)
            checks['motion_reached_plant'] = abs(gt_dx) > 0.2
            expected = 1.0 / (1.0 - float(args.slip))
            checks['scale_error_visible'] = (
                measurements['scale_ratio'] is not None
                and abs(measurements['scale_ratio'] - expected) < 0.02)
            checks['yaw_error_visible'] = abs(
                measurements.get('odom_yaw_deg', 0.0)
                - measurements.get('truth_yaw_deg', 0.0)) > 0.2
        measurements['motion_status_counts'] = dict(probe.statuses)

        # 6./7. link drop and recovery
        before = probe.odom_count
        probe.fault.publish(String(data='drop'))
        probe.spin(1.5)
        checks['link_drop_silences'] = probe.odom_count == before
        checks['link_drop_trips_timeout'] = probe.wait_for(
            lambda: 'sensor_timeout' in probe.status, 3.)
        probe.fault.publish(String(data='undrop'))
        checks['link_recovery'] = probe.wait_for(lambda: probe.odom_count > before, 10.)
    finally:
        probe.destroy_node()
        rclpy.shutdown()
        if not args.keep_running:
            for process in processes:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except OSError:
                    pass

    failed = sorted(name for name, value in checks.items() if not value)
    (out / 'report.json').write_text(json.dumps(dict(
        checks=checks, measurements=measurements,
        scope='Gazebo plant + board model + production v8 bridge + motion_supervisor; '
              'no ESP32 firmware execution, no CP2102 electronics, no motor/encoder hardware',
    ), indent=2))
    for name, value in checks.items():
        print(f'{"PASS" if value else "FAIL"} {name}')
    print('measurements:', json.dumps(measurements, indent=2))
    return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
