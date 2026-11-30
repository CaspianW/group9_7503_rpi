#!/usr/bin/env python3
"""TTY key-repeat teleoperation with bounded commands and live QR display."""
import os
import json
from pathlib import Path
import select
import signal
import subprocess
import sys
import termios
import time
import tty

import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32, String

from robot_session import bringup_command, read_yaml
from auto_map import stop_process

MOVES = {'w': (.5, 0., 0.), 's': (-.5, 0., 0.),
         'a': (0., .5, 0.), 'd': (0., -.5, 0.),
         'q': (0., 0., .8), 'e': (0., 0., -.8)}
REPEAT_TIMEOUT = .25


class Controls:
    def __init__(self, node):
        self.node = node
        self.velocity = node.create_publisher(Twist, '/cmd_vel_teleop', 1)
        self.owner = node.create_publisher(Bool, '/teleop_active', 1)
        self.lift = node.create_publisher(Int32, '/lifter_command', 1)
        self.active = False
        self.move = (0., 0., 0.)
        self.until = 0.
        self.lift_key = ''
        self.lift_at = 0.
        self.last_qr = ('', 0.)
        self.last_status = {}
        node.create_subscription(String, '/terminal/qr_code', self.qr, 10)
        node.create_subscription(String, '/motion_status', self.motion_status, 10)
        node.create_subscription(String, '/v8_status', self.base_status, 10)

    def report(self, source, reason):
        if self.last_status.get(source) != reason:
            self.last_status[source] = reason
            print('['+source+'] '+reason, flush=True)

    def motion_status(self, msg):
        self.report('运动状态', msg.data)

    def base_status(self, msg):
        try:
            status = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(status, dict):
            return
        if status.get('motor_fault') or status.get('motor_fault_latched'):
            reason = '电机故障：'+str(status.get('motor_fault_detail') or status.get('motor_fault'))
        elif status.get('lift_fault'):
            reason = '升降故障：'+str(status['lift_fault'])
        elif status.get('lift_state') in (2, 4, 7, 8):
            reason = '升降忙；移动和新的升降请求暂不接受，请等待到位后重新按键'
        elif status.get('drive_ready'):
            reason = '底盘就绪'
        else:
            reason = '底盘未就绪：'+msg.data
        self.report('底盘状态', reason)

    def qr(self, msg):
        now = time.monotonic()
        if msg.data != self.last_qr[0] or now-self.last_qr[1] > 2.:
            print('[扫码成功] '+msg.data, flush=True)
            self.last_qr = (msg.data, now)

    def key(self, key, now):
        if key not in MOVES and key not in ('r', 'f', ' ', 'x'):
            return
        self.active = True
        self.owner.publish(Bool(data=True))
        self.move = MOVES.get(key, (0., 0., 0.))
        self.until = now+REPEAT_TIMEOUT if key in MOVES else 0.
        self.tick(now)
        if key in ('r', 'f'):
            # Key repeat must not restart the lift's settling timer.
            if key != self.lift_key or now-self.lift_at > .7:
                angle = 20 if key == 'r' else 160
                self.lift.publish(Int32(data=angle))
                print('[升降请求] '+str(angle)+'°（以反馈及实际机构为准）', flush=True)
            self.lift_key, self.lift_at = key, now

    def tick(self, now):
        if not self.active:
            return  # Opening the console must not alter autonomous ownership.
        self.owner.publish(Bool(data=True))
        cmd = Twist()
        if now < self.until:
            cmd.linear.x, cmd.linear.y, cmd.angular.z = self.move
        self.velocity.publish(cmd)

    def stop(self):
        if self.active:
            self.until = 0.
            self.tick(time.monotonic())


def configure_teleop(node):
    client = AsyncParameterClient(node, '/motion_supervisor')
    if not client.wait_for_services(timeout_sec=10.):
        raise RuntimeError('无法连接运动监督器，未能设置遥操避障策略')
    future = client.set_parameters([Parameter('teleop_no_obstacle_check', value=True)])
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
    if not future.done() or not future.result() or not all(r.successful for r in future.result().results):
        raise RuntimeError('设置遥操关闭避障失败')
    future = client.get_parameters(['teleop_no_obstacle_check'])
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
    if not future.done() or not future.result() or not future.result().values[0].bool_value:
        raise RuntimeError('遥操关闭避障未通过读回校验')
    print('[遥操] 避障检查已关闭；急停、通信超时和电机保护保留。', flush=True)


def ensure_hardware(node, *, teaching=False):
    deadline = time.monotonic()+1.5
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    names = node.get_node_names()
    if teaching and 'mission_control' in names:
        raise RuntimeError('任务正在运行，无法接入示教遥控')
    if 'v8_serial_bridge' in names and 'motion_supervisor' in names:
        print('[连接] 使用现有底盘与相机；首次按控制键才接管。', flush=True)
        return None, None
    if teaching:
        raise RuntimeError('示教底盘节点尚未就绪')
    if any(name in names for name in ('v8_serial_bridge', 'motion_supervisor', 'mission_control')):
        raise RuntimeError('现有机器人会话不完整；不启动第二套设备')
    cfg = read_yaml(Path(os.environ.get('JAR_PI_CONFIG', '~/.config/jackandros/pi.yaml')).expanduser())
    for key in ('serial_dev', 'lidar_dev', 'mapping', 'camera', 'odom_params'):
        if cfg.get(key): cfg[key] = str(Path(cfg[key]).expanduser())
    for key in ('serial_dev', 'lidar_dev'):
        device = Path(cfg[key])
        if not device.is_char_device(): raise RuntimeError('设备不存在：'+str(device))
        check = subprocess.run(['fuser', str(device)], capture_output=True)
        if check.returncode != 1: raise RuntimeError('串口正在使用或无法核查：'+str(device))
    command = bringup_command(cfg)
    command = [arg for arg in command if not arg.startswith(('camera:=','qr_scanner:='))]
    command += ['camera:=true', 'qr_scanner:=false']
    folder = Path(__file__).resolve().parents[1]/'run'
    folder.mkdir(exist_ok=True)
    log = (folder/('terminal_hardware_'+time.strftime('%Y%m%d_%H%M%S')+'.log')).open('w')
    try:
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    except Exception:
        log.close()
        raise
    print('[启动] 底盘、雷达、相机与自动扫码；日志：'+log.name, flush=True)
    return child, log


def main():
    if not sys.stdin.isatty():
        print('请使用交互终端；SSH 请加 -t。', file=sys.stderr)
        return 1
    child = log = scanner = scanner_log = controls = node = saved = None
    def interrupted(signum, frame): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)
    rclpy.init()
    try:
        node = rclpy.create_node('terminal_remote')
        controls = Controls(node)
        teaching = os.environ.get('JAR_TEACH_ONLY') == '1'
        child, log = ensure_hardware(node, teaching=teaching)
        if not teaching:
            configure_teleop(node)
            folder=Path(__file__).resolve().parents[1]/'run'
            folder.mkdir(exist_ok=True)
            scanner_log=(folder/('terminal_qr_'+time.strftime('%Y%m%d_%H%M%S')+'.log')).open('w')
            scanner=subprocess.Popen(['ros2','run','jar_qr_scanner','qr_scanner_node','--ros-args',
                '-r','__node:=terminal_qr_scanner','-p','mission_gated:=false','-p','identity_only:=true',
                '-p','camera_topic:=/camera/image_raw','-p','stable_frames:=1',
                '-r','/qr_code:=/terminal/qr_code','-r','/qr_observation:=/terminal/qr_observation',
                '-r','/qr_status:=/terminal/qr_status'],stdout=scanner_log,stderr=subprocess.STDOUT,
                start_new_session=True)
        print('按住 W/S 前后、A/D 平移 0.5 m/s，Q/E 转向 0.8 rad/s；R 上升20°，F 下降160°。\n'
              '空格/X 停车；Ctrl+C 退出。无需回车。扫码成功自动显示。\n'
              '终端无松键事件：靠按键重复续行，停止重复后最多0.25秒归零。', flush=True)
        saved = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if scanner is not None and scanner.poll() is not None:
                raise RuntimeError('扫码器退出；请检查 '+scanner_log.name)
            if child is not None and child.poll() is not None:
                raise RuntimeError('设备进程退出；请检查 '+log.name)
            rclpy.spin_once(node, timeout_sec=0.)
            if select.select([sys.stdin], [], [], .02)[0]:
                data = os.read(sys.stdin.fileno(), 1024)
                if not data: break
                # Discard queued repeats; old input must not extend motion.
                keys = data.decode('ascii', errors='ignore').lower()
                if '\x03' in keys: break
                if '\x1b' in keys: continue
                key = 'x' if any(k in keys for k in (' ', 'x')) else keys[-1:]
                controls.key(key, time.monotonic())
            controls.tick(time.monotonic())
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print('[退出] '+str(exc), file=sys.stderr)
        return 1
    finally:
        if controls is not None and rclpy.ok():
            controls.stop()
            for _ in range(3):
                rclpy.spin_once(node, timeout_sec=.02)
        if saved is not None: termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        if child is not None: stop_process(child)
        if scanner is not None: stop_process(scanner)
        if scanner_log is not None: scanner_log.close()
        if log is not None: log.close()
        if node is not None: node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
