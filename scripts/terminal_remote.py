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

from robot_session import read_yaml
from auto_map import stop_process

DEFAULT_SERIAL_CANDIDATES = (
    '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0',
    '/dev/serial/by-id/usb-Silicon_Labs_ea60_0001-if00-port0',
    '/dev/ttyUSB0',
    '/dev/ttyACM0',
)

MOVES = {'w': (.5, 0., 0.), 's': (-.5, 0., 0.),
         'a': (0., .5, 0.), 'd': (0., -.5, 0.),
         'q': (0., 0., .8), 'e': (0., 0., -.8)}
REPEAT_TIMEOUT = .25


class Controls:
    def __init__(self, node, *, use_supervisor=True):
        self.node = node
        self.use_supervisor = use_supervisor
        vel_topic = '/cmd_vel_teleop' if use_supervisor else '/cmd_vel'
        self.velocity = node.create_publisher(Twist, vel_topic, 1)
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
        if use_supervisor:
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
        elif status.get('calibrated_mask') not in (None, 15):
            reason = (f"底盘未就绪：ESP32 四轮未标定 (calibrated_mask={status.get('calibrated_mask')}, "
                      f"calibrating={status.get('calibrating')})；需先通过串口执行 CAL,1..4 + SAVE_CAL")
        elif status.get('inhibited'):
            reason = f"底盘未就绪：安全禁行中 (inhibited=1, lift_state={status.get('lift_state')})；请按 R/F 等待升降到位稳定"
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
                angle = 160 if key == 'r' else 20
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


def _resolve_serial_config():
    cfg_path = Path(os.environ.get('JAR_PI_CONFIG', '~/.config/jackandros/pi.yaml')).expanduser()
    cfg = read_yaml(cfg_path) if cfg_path.is_file() else {}
    if not isinstance(cfg, dict):
        cfg = {}
    serial_dev = os.environ.get('JAR_SERIAL_DEV') or cfg.get('serial_dev') or ''
    if serial_dev:
        serial_dev = str(Path(serial_dev).expanduser())
    else:
        for candidate in DEFAULT_SERIAL_CANDIDATES:
            if Path(candidate).is_char_device():
                serial_dev = candidate
                break
    odom_params = cfg.get('odom_params') or ''
    if odom_params:
        odom_params = str(Path(odom_params).expanduser())
        if not Path(odom_params).is_file():
            odom_params = ''
    serial_baud = int(os.environ.get('JAR_SERIAL_BAUD', cfg.get('serial_baud', 921600)))
    return serial_dev, serial_baud, odom_params


def _check_and_free_serial(device):
    def _run_fuser():
        try:
            return subprocess.run(['fuser', str(device)], capture_output=True, text=True)
        except OSError:
            return None

    check = _run_fuser()
    if check is None or check.returncode != 0:
        return  # Free (rc=1) or fuser unavailable/non-fatal; let bridge open directly.

    # Serial port is genuinely held: clean up any stale bridge/supervisor (including other ROS_DOMAIN_IDs).
    print(f'[清理] 串口 {device} 正被占用，正在自动清理残留的 v8_serial_bridge / motion_supervisor...', flush=True)
    subprocess.run(['pkill', '-f', 'v8_serial_bridge|motion_supervisor'], capture_output=True)
    for _ in range(10):
        time.sleep(0.15)
        check = _run_fuser()
        if check is None or check.returncode != 0:
            return

    # Still held by a non-bridge process; force-kill stale bridge if stuck, then report exact holder.
    subprocess.run(['pkill', '-9', '-f', 'v8_serial_bridge|motion_supervisor'], capture_output=True)
    time.sleep(0.3)
    check = _run_fuser()
    if check is None or check.returncode != 0:
        return

    detail = ''
    try:
        info = subprocess.run(['fuser', '-v', str(device)], capture_output=True, text=True)
        detail = (info.stderr or info.stdout or '').strip()
    except OSError:
        pass
    msg = f'ESP32 串口仍被其他进程占用：{device}'
    if detail:
        msg += '\n' + detail
    raise RuntimeError(msg)


def ensure_hardware(node, *, teaching=False):
    deadline = time.monotonic()+1.5
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    names = node.get_node_names()
    if teaching and 'mission_control' in names:
        raise RuntimeError('任务正在运行，无法接入示教遥控')
    if teaching:
        if 'v8_serial_bridge' in names and 'motion_supervisor' in names:
            print('[连接] 使用现有底盘与监督器（示教模式）。', flush=True)
            return None, None, True
        raise RuntimeError('示教底盘节点尚未就绪')
    if 'motion_supervisor' in names:
        print('[清理] 检测到残留 motion_supervisor，正在关闭以便直连底盘（不触发任何 timeout）...', flush=True)
        subprocess.run(['pkill', '-f', 'motion_supervisor'], capture_output=True)
        time.sleep(0.5)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=.05)
        names = node.get_node_names()
    if 'v8_serial_bridge' in names:
        print('[连接] 直连现有 v8_serial_bridge（绕过监督器，无传感器/遥控超时拦截）。', flush=True)
        return None, None, False
    serial_dev, serial_baud, odom_params = _resolve_serial_config()
    device = Path(serial_dev)
    if not serial_dev or not device.is_char_device():
        raise RuntimeError('ESP32 串口设备不存在：'+str(serial_dev or '(未找到)'))
    _check_and_free_serial(device)
    repo_root = Path(__file__).resolve().parents[1]
    bridge_src = str(repo_root / 'ros2_ws' / 'src' / 'jar_bringup')
    env = dict(os.environ)
    env['PYTHONPATH'] = bridge_src + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
    command = [
        sys.executable, '-u', '-c',
        'from jar_bringup.v8_serial_bridge import main; main()',
        '--ros-args',
    ]
    if odom_params:
        command += ['--params-file', odom_params]
    command += ['-p', f'serial_dev:={serial_dev}', '-p', f'serial_baud:={serial_baud}']
    folder = repo_root / 'run'
    folder.mkdir(exist_ok=True)
    log = (folder/('terminal_hardware_'+time.strftime('%Y%m%d_%H%M%S')+'.log')).open('w')
    try:
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
    except Exception:
        log.close()
        raise
    print('[启动] 直接从源码启动底盘串口桥 v8_serial_bridge（无需 colcon build，忽略所有传感器）；日志：'+log.name, flush=True)
    return child, log, False


def main():
    if not sys.stdin.isatty():
        print('请使用交互终端；SSH 请加 -t。', file=sys.stderr)
        return 1
    child = log = controls = node = saved = None
    def interrupted(signum, frame): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)
    rclpy.init()
    try:
        node = rclpy.create_node('terminal_remote')
        teaching = os.environ.get('JAR_TEACH_ONLY') == '1'
        child, log, use_supervisor = ensure_hardware(node, teaching=teaching)
        controls = Controls(node, use_supervisor=use_supervisor)
        if not teaching and use_supervisor:
            configure_teleop(node)
        print('按住 W/S 前后、A/D 平移 0.5 m/s，Q/E 转向 0.8 rad/s；R 上升160°，F 下降20°。\n'
              '空格/X 停车；Ctrl+C 退出。无需回车。已忽略雷达/相机等所有传感器检查。\n'
              '终端无松键事件：靠按键重复续行，停止重复后最多0.25秒归零。', flush=True)
        saved = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if child is not None and child.poll() is not None:
                tail = ''
                try:
                    tail = '\n' + Path(log.name).read_text(encoding='utf-8', errors='replace')[-800:].strip()
                except OSError:
                    pass
                raise RuntimeError('设备进程退出；请检查 '+log.name+tail)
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
        if log is not None: log.close()
        if node is not None: node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
