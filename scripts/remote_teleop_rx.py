#!/usr/bin/env python3
"""Raspberry Pi ROS 2 receiver for Windows low-latency key-down/key-up teleop over SSH.

Adapted natively to the Group 9 (JackandRos / Yahboom v8) ROS 2 interface:
  - Velocity : /cmd_vel_teleop (Twist) + /teleop_active (Bool) -> motion_supervisor -> /cmd_vel
  - Lift     : /lifter_command (Int32: 20=UP, 160=DOWN by default)
  - E-Stop   : /emergency_stop (Bool)
  - Status   : /v8_status (String JSON), /lifter_state (Int32), /motion_status (String)
  - QR       : /terminal/qr_code & /qr_code (String) + /camera/image_raw (Image FPS)
"""

import argparse
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

_SCRIPTS_DIR = Path(__file__).resolve().parent
_WIN_DIR = _SCRIPTS_DIR / 'windows'
for _p in (str(_SCRIPTS_DIR), str(_WIN_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Int32, String

from auto_map import stop_process
from qr_display import QrSessionTracker
from terminal_remote import configure_teleop, ensure_hardware


class Group9RemoteTeleopRx(Node):
    WATCHDOG_S = 0.25

    def __init__(self, *, lift_up=20, lift_down=160):
        super().__init__('win_remote_teleop_rx')
        self.lift_up = int(lift_up)
        self.lift_down = int(lift_down)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_teleop', 1)
        self.owner_pub = self.create_publisher(Bool, '/teleop_active', 1)
        self.lift_pub = self.create_publisher(Int32, '/lifter_command', 1)
        self.estop_pub = self.create_publisher(Bool, '/emergency_stop', 1)

        self.create_subscription(String, '/v8_status', self.on_v8_status, 10)
        self.create_subscription(Int32, '/lifter_state', self.on_lift_state, 10)
        self.create_subscription(String, '/motion_status', self.on_motion_status, 10)
        self.create_subscription(String, '/terminal/qr_code', self.on_qr, 10)
        self.create_subscription(String, '/qr_code', self.on_qr, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_camera_image, qos_profile_sensor_data)

        self.active = False
        self.moving = False
        self.current_vel = (0.0, 0.0, 0.0)
        self.last_cmd_mono = 0.0
        self.last_status_printed = {}
        self.last_lift_state = None
        self.last_qr_seen = ('', 0.0)

        self.cam_frames = 0
        self._cam_fps_t0 = time.monotonic()
        self._cam_fps_n = 0
        self.cam_fps = 0.0

        self.qr_tracker = QrSessionTracker()
        self.qr_status = 'LIVE'
        self.qr_last_note = 'Point camera at QR code; single-frame decode updates automatically.'
        self._last_qr_emit = 0.0

    def _report_once(self, tag, text):
        if self.last_status_printed.get(tag) != text:
            self.last_status_printed[tag] = text
            print(f'[{tag}] {text}', flush=True)

    def on_motion_status(self, msg):
        self._report_once('MOTION', msg.data)

    def on_lift_state(self, msg):
        val = int(msg.data)
        if val != self.last_lift_state:
            self.last_lift_state = val
            print(f'[LIFT] settled angle = {val} deg', flush=True)

    def on_v8_status(self, msg):
        try:
            st = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(st, dict):
            return
        if st.get('motor_fault') or st.get('motor_fault_latched'):
            summary = f"MOTOR_FAULT: {st.get('motor_fault_detail') or st.get('motor_fault')}"
        elif st.get('lift_fault'):
            summary = f"LIFT_FAULT: {st['lift_fault']}"
        elif st.get('lift_state') in (2, 4, 7, 8):
            summary = f"LIFT_BUSY (state={st.get('lift_state')}, angle={st.get('angle')})"
        elif st.get('drive_ready'):
            summary = f"DRIVE_READY (angle={st.get('angle')}, armed={st.get('armed')})"
        else:
            summary = f"NOT_READY (inhibited={st.get('inhibited')}, lift_state={st.get('lift_state')}, cal={st.get('calibrated_mask')})"
        self._report_once('V8', summary)

    def on_camera_image(self, _msg):
        self.cam_frames += 1
        self._cam_fps_n += 1
        now = time.monotonic()
        dt = now - self._cam_fps_t0
        if dt >= 1.0:
            self.cam_fps = self._cam_fps_n / dt
            self._cam_fps_t0 = now
            self._cam_fps_n = 0
            self.emit_qr_state()

    def on_qr(self, msg):
        payload = (msg.data or '').strip()
        if not payload:
            return
        now = time.monotonic()
        if payload == self.last_qr_seen[0] and (now - self.last_qr_seen[1]) < 2.0:
            return
        self.last_qr_seen = (payload, now)
        entry, just_completed = self.qr_tracker.record(payload)
        self.qr_status = 'DECODED'
        self.qr_last_note = f"Last decoded: {entry['payload']} ({entry['point']})"
        print(self.qr_tracker.format_banner(entry), flush=True)
        if just_completed:
            print(self.qr_tracker.format_summary(), flush=True)
        self.emit_qr_state(force=True)

    def emit_qr_state(self, *, force=False, session_ended=False):
        now = time.monotonic()
        if not force and not session_ended and (now - self._last_qr_emit) < 0.4:
            return
        self._last_qr_emit = now
        elapsed = None
        start_clock = None
        if self.qr_tracker.start_mono is not None:
            elapsed = round(now - self.qr_tracker.start_mono, 1)
            start_entry = self.qr_tracker.slots.get('START')
            if start_entry:
                start_clock = start_entry.get('clock')
        payload = {
            'mode': 'Group 9 Manual Teleop (win_teleop)',
            'scanner_status': self.qr_status,
            'camera_frames': self.cam_frames,
            'camera_fps': round(self.cam_fps, 1),
            'last_note': self.qr_last_note,
            'elapsed_since_start_s': elapsed,
            'start_clock': start_clock,
            'slots': self.qr_tracker.slots,
            'records': self.qr_tracker.records,
            'summary_path': str(self.qr_tracker.summary_path) if self.qr_tracker.summary_path else None,
            'session_ended': bool(session_ended),
        }
        print('__QR_STATE__ ' + json.dumps(payload, ensure_ascii=True), flush=True)

    def _claim_teleop(self):
        self.active = True
        self.owner_pub.publish(Bool(data=True))

    def publish_vel(self, vx, vy, wz):
        self._claim_teleop()
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)
        self.current_vel = (float(vx), float(vy), float(wz))
        self.moving = any(abs(v) > 1e-4 for v in self.current_vel)
        self.last_cmd_mono = time.monotonic()

    def stop_motion(self):
        if self.active or self.moving:
            self.owner_pub.publish(Bool(data=True))
            self.cmd_pub.publish(Twist())
        self.current_vel = (0.0, 0.0, 0.0)
        self.moving = False

    def handle_line(self, line):
        parts = line.strip().split()
        if not parts:
            return True
        cmd = parts[0].upper()
        if cmd == 'V' and len(parts) == 4:
            try:
                vx, vy, wz = float(parts[1]), float(parts[2]), float(parts[3])
            except ValueError:
                return True
            if abs(vx) < 1e-4 and abs(vy) < 1e-4 and abs(wz) < 1e-4:
                self.stop_motion()
            else:
                self.publish_vel(vx, vy, wz)
        elif cmd == 'LIFT' and len(parts) == 2:
            self.stop_motion()
            arg = parts[1].upper()
            if arg in ('UP', '1'):
                angle = self.lift_up
            elif arg in ('DOWN', '0'):
                angle = self.lift_down
            else:
                try:
                    angle = int(arg)
                except ValueError:
                    return True
            if not (20 <= angle <= 160):
                print(f'[LIFT] Rejected angle {angle} deg (firmware allows 20..160).', flush=True)
                return True
            self._claim_teleop()
            self.lift_pub.publish(Int32(data=angle))
            print(f'[LIFT] Sent /lifter_command = {angle} deg (UP={self.lift_up}, DOWN={self.lift_down})', flush=True)
        elif cmd in ('ESTOP', 'DISARM'):
            self.stop_motion()
            self.estop_pub.publish(Bool(data=True))
            print('[ESTOP] Published /emergency_stop = True', flush=True)
        elif cmd in ('CLEAR_ESTOP', 'ARM'):
            self.estop_pub.publish(Bool(data=False))
            print('[ESTOP] Published /emergency_stop = False', flush=True)
        elif cmd == 'QR_SUMMARY':
            print(self.qr_tracker.format_summary(), flush=True)
            self.emit_qr_state(force=True)
        elif cmd == 'QUIT':
            self.stop_motion()
            return False
        return True

    def tick_watchdog(self):
        now = time.monotonic()
        if self.moving and (now - self.last_cmd_mono) > self.WATCHDOG_S:
            self.stop_motion()
        elif self.active and self.moving:
            self.owner_pub.publish(Bool(data=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--no-drivers', action='store_true',
                        help='Require existing v8_serial_bridge + motion_supervisor (do not spawn bringup)')
    parser.add_argument('--lift-up', type=int, default=20, help='Lift raised servo angle deg (default: 20)')
    parser.add_argument('--lift-down', type=int, default=160, help='Lift lowered servo angle deg (default: 160)')
    args = parser.parse_args()

    child = log = scanner = scanner_log = node = executor = None

    def _on_signal(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _on_signal)
    signal.signal(signal.SIGHUP, _on_signal)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = Group9RemoteTeleopRx(lift_up=args.lift_up, lift_down=args.lift_down)
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        child, log = ensure_hardware(node, teaching=args.no_drivers)
        configure_teleop(node)

        run_dir = _SCRIPTS_DIR.parent / 'run'
        run_dir.mkdir(exist_ok=True)
        scanner_log = (run_dir / f'win_teleop_qr_{time.strftime("%Y%m%d_%H%M%S")}.log').open('w', encoding='utf-8')
        scanner = subprocess.Popen(
            [
                'ros2', 'run', 'jar_qr_scanner', 'qr_scanner_node', '--ros-args',
                '-r', '__node:=terminal_qr_scanner',
                '-p', 'mission_gated:=false',
                '-p', 'identity_only:=true',
                '-p', 'camera_topic:=/camera/image_raw',
                '-p', 'stable_frames:=1',
                '-r', '/qr_code:=/terminal/qr_code',
                '-r', '/qr_observation:=/terminal/qr_observation',
                '-r', '/qr_status:=/terminal/qr_status',
            ],
            stdout=scanner_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

        print('TELEOP_READY', flush=True)
        node.emit_qr_state(force=True)

        stdin_fd = sys.stdin.fileno()
        buf = ''
        running = True
        while running and rclpy.ok():
            if child is not None and child.poll() is not None:
                raise RuntimeError(f'Hardware bringup exited unexpectedly; check {log.name}')
            if scanner is not None and scanner.poll() is not None:
                raise RuntimeError(f'QR scanner exited unexpectedly; check {scanner_log.name}')

            executor.spin_once(timeout_sec=0.01)
            rlist, _, _ = select.select([stdin_fd], [], [], 0.01)
            if rlist:
                chunk = os.read(stdin_fd, 4096)
                if not chunk:
                    break
                buf += chunk.decode('utf-8', errors='replace')
                while '\n' in buf:
                    line, buf = buf.split('\n', 1)
                    if not node.handle_line(line):
                        running = False
                        break
            node.tick_watchdog()
            node.emit_qr_state()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f'[ERROR] {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        if node is not None:
            try:
                node.stop_motion()
                if executor is not None and rclpy.ok():
                    for _ in range(3):
                        executor.spin_once(timeout_sec=0.02)
                node.emit_qr_state(force=True, session_ended=True)
            except Exception:
                pass
        if child is not None:
            stop_process(child)
        if scanner is not None:
            stop_process(scanner)
        if scanner_log is not None:
            scanner_log.close()
        if log is not None:
            log.close()
        if executor is not None:
            try:
                executor.shutdown()
            except Exception:
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
