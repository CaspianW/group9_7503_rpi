"""Windows one-click real-time key-down / key-up teleop over SSH for Group 9 robot.

Uses Win32 GetAsyncKeyState at 100 Hz so releasing W/A/S/D/Q/E immediately sends (0, 0, 0)
without waiting for key-repeat timeout. Only captures keys while this console window is focused
(Alt-Tab auto-stops the robot) and opens a dedicated 2nd Windows QR Code Monitor window.
"""

import argparse
import ctypes
import json
import msvcrt
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import threading
import time


VK_SHIFT = 0x10
VK_ESCAPE = 0x1B
VK_SPACE = 0x20

DEFAULT_HOST = os.environ.get('GROUP9_PI_HOST', 'ubuntu@rsi-ac-09.local')
DEFAULT_REMOTE_DIR = os.environ.get('GROUP9_PI_DIR', '')


def _key_down(user32, vk):
    return bool(user32.GetAsyncKeyState(vk) & 0x8000)


def _drain_console_input():
    while msvcrt.kbhit():
        try:
            msvcrt.getwch()
        except Exception:
            break


def _window_title(user32, hwnd):
    if not hwnd:
        return ''
    buf = ctypes.create_unicode_buffer(512)
    length = user32.GetWindowTextW(hwnd, buf, len(buf))
    return buf.value[:length] if length > 0 else ''


def _write_qr_state(state_path, state):
    tmp = state_path.with_suffix('.tmp')
    try:
        tmp.write_text(json.dumps(state, ensure_ascii=True), encoding='utf-8')
        os.replace(tmp, state_path)
    except OSError:
        pass


def _launch_qr_window(state_path, initial_state):
    monitor_script = Path(__file__).resolve().with_name('win_qr_monitor.py')
    if not monitor_script.is_file():
        return None
    if not state_path.exists():
        _write_qr_state(state_path, initial_state)
    startupinfo = subprocess.STARTUPINFO()
    startupinfo.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startupinfo.wShowWindow = 4  # SW_SHOWNOACTIVATE: keep teleop window focused
    try:
        return subprocess.Popen(
            [sys.executable, str(monitor_script), '--state-file', str(state_path),
             '--mode', 'Group 9 Manual Teleop'],
            creationflags=subprocess.CREATE_NEW_CONSOLE,
            startupinfo=startupinfo,
        )
    except OSError:
        return None


def _remote_dir_resolver_shell(remote_dir):
    if remote_dir:
        if remote_dir == '~':
            return 'repo="$HOME"'
        if remote_dir.startswith('~/'):
            return 'repo="$HOME"/' + shlex.quote(remote_dir[2:])
        return 'repo=' + shlex.quote(remote_dir)
    return (
        'repo=""; '
        'for d in "$HOME/group9_7503_rpi" "$HOME/JackandRos" "$HOME/JackandRos_pi_20261124"; do '
        'if [ -f "$d/scripts/remote_teleop_rx.py" ]; then repo="$d"; break; fi; '
        'done; '
        'if [ -z "$repo" ]; then '
        'echo "[win-teleop] Could not find scripts/remote_teleop_rx.py in ~/group9_7503_rpi, ~/JackandRos, or ~/JackandRos_pi_20261124 (pass --remote-dir)." >&2; '
        'exit 2; fi'
    )


def build_remote_cmd(*, remote_dir='', no_drivers=False, lift_up=160, lift_down=20, ros_domain_id=None):
    rx_args = [f'--lift-up {int(lift_up)}', f'--lift-down {int(lift_down)}']
    if no_drivers:
        rx_args.append('--no-drivers')
    domain_expr = (
        f'export ROS_DOMAIN_ID={int(ros_domain_id)}; '
        if ros_domain_id is not None
        else 'export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"; '
    )
    inner = (
        'set -eo pipefail; '
        f'{_remote_dir_resolver_shell(remote_dir)}; '
        'set +u; '
        'source /opt/ros/jazzy/setup.bash; '
        'for s in "${JAR_DRIVERS_WORKSPACE:-$HOME/jar_drivers_ws}/install/setup.bash" '
        '"${JAR_CAMERA_WORKSPACE:-$HOME/camera_ws}/install/setup.bash" '
        '"$HOME/jar_camera_ws/install/setup.bash" '
        '"$repo/ros2_ws/install/setup.bash"; do '
        'if [ -f "$s" ]; then source "$s"; fi; done; '
        'if [ -f "$repo/scripts/camera_runtime.sh" ]; then source "$repo/scripts/camera_runtime.sh"; fi; '
        'set -u; '
        f'{domain_expr}'
        'export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"; '
        f'exec python3 -u "$repo/scripts/remote_teleop_rx.py" {" ".join(rx_args)}'
    )
    return f'bash -lc {shlex.quote(inner)}'


def main():
    if sys.platform != 'win32':
        print('win_teleop.py is intended for Windows (uses Win32 GetAsyncKeyState).', file=sys.stderr)
        return 2

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default=DEFAULT_HOST,
                        help=f'SSH target on Pi (default: {DEFAULT_HOST} or env GROUP9_PI_HOST)')
    parser.add_argument('--remote-dir', default=DEFAULT_REMOTE_DIR,
                        help='Repo directory on Pi (auto-detects ~/group9_7503_rpi, ~/JackandRos, ~/JackandRos_pi_20261124)')
    parser.add_argument('--linear', type=float, default=0.50,
                        help='Normal linear speed m/s (default: 0.50, matching AGENTS.md)')
    parser.add_argument('--turn', type=float, default=0.80,
                        help='Normal turn rate rad/s (default: 0.80, matching AGENTS.md)')
    parser.add_argument('--slow-scale', type=float, default=0.45,
                        help='Speed multiplier while holding Shift (default: 0.45)')
    parser.add_argument('--lift-up', type=int, default=160,
                        help='Lift raised servo angle deg (default: 160)')
    parser.add_argument('--lift-down', type=int, default=20,
                        help='Lift lowered servo angle deg (default: 20)')
    parser.add_argument('--ros-domain-id', type=int, default=None,
                        help='Override ROS_DOMAIN_ID on Pi (default: 0)')
    parser.add_argument('--no-drivers', action='store_true',
                        help='Attach to existing running v8_serial_bridge + motion_supervisor without spawning bringup')
    parser.add_argument('--no-focus-check', action='store_true',
                        help='Capture keys even if terminal focus detection fails')
    parser.add_argument('--no-qr-window', action='store_true',
                        help='Do not auto-open the separate QR Code Monitor terminal window')
    args = parser.parse_args()

    user32 = ctypes.windll.user32
    kernel32 = ctypes.windll.kernel32
    user32.GetForegroundWindow.restype = ctypes.c_void_p
    user32.GetWindowTextW.argtypes = [ctypes.c_void_p, ctypes.c_wchar_p, ctypes.c_int]
    user32.GetWindowTextW.restype = ctypes.c_int
    kernel32.GetConsoleWindow.restype = ctypes.c_void_p
    kernel32.SetConsoleTitleW.argtypes = [ctypes.c_wchar_p]
    kernel32.SetConsoleTitleW.restype = ctypes.c_bool
    user32.GetAsyncKeyState.argtypes = [ctypes.c_int]
    user32.GetAsyncKeyState.restype = ctypes.c_short

    title_tag = f'Group9 Teleop [{os.getpid()}]'
    kernel32.SetConsoleTitleW(title_tag)
    launch_fg = user32.GetForegroundWindow()
    console_hwnd = kernel32.GetConsoleWindow()
    target_hwnd = launch_fg or console_hwnd
    title_mode = bool(launch_fg) and (title_tag in _window_title(user32, launch_fg))

    remote_cmd = build_remote_cmd(
        remote_dir=args.remote_dir,
        no_drivers=args.no_drivers,
        lift_up=args.lift_up,
        lift_down=args.lift_down,
        ros_domain_id=args.ros_domain_id,
    )
    ssh_cmd = [
        'ssh', '-4', '-o', 'StrictHostKeyChecking=accept-new',
        '-o', 'Compression=no', '-o', 'ServerAliveInterval=5',
        '-o', 'ServerAliveCountMax=3', '-o', 'ConnectTimeout=10',
        args.host, remote_cmd,
    ]
    print(f'Connecting to {args.host} ... (enter SSH password if prompted)', flush=True)
    proc = subprocess.Popen(
        ssh_cmd,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        encoding='utf-8',
        errors='replace',
        bufsize=1,
    )

    ready = threading.Event()
    closed = threading.Event()
    qr_state_path = (
        None if args.no_qr_window else Path(tempfile.gettempdir()) / f'group9-qr-monitor-{os.getpid()}.json'
    )
    state_lock = threading.Lock()
    latest_qr_state = {
        'mode': 'Group 9 Manual Teleop',
        'scanner_status': 'WAITING FOR READY',
        'camera_frames': 0,
        'camera_fps': 0.0,
        'last_note': 'QR scanner runs automatically on Pi (/terminal/qr_code).',
        'slots': {},
        'records': [],
    }

    def _reader():
        try:
            for line in proc.stdout:
                text = line.rstrip('\r\n')
                if text == 'TELEOP_READY':
                    ready.set()
                elif text.startswith('__QR_STATE__ '):
                    try:
                        parsed = json.loads(text[len('__QR_STATE__ '):])
                    except ValueError:
                        continue
                    with state_lock:
                        latest_qr_state.clear()
                        latest_qr_state.update(parsed)
                        snapshot = dict(latest_qr_state)
                    if qr_state_path is not None:
                        _write_qr_state(qr_state_path, snapshot)
                elif text:
                    print(text, flush=True)
        finally:
            closed.set()

    reader_thread = threading.Thread(target=_reader, daemon=True)
    reader_thread.start()

    while not ready.is_set() and not closed.is_set():
        time.sleep(0.05)

    if not ready.is_set():
        print('Failed to connect or start scripts/remote_teleop_rx.py on Pi.', file=sys.stderr)
        return 1

    if qr_state_path is not None:
        with state_lock:
            snapshot = dict(latest_qr_state)
        if _launch_qr_window(qr_state_path, snapshot) is not None:
            print('[QR-WIN] Opened dedicated QR Code Monitor window.', flush=True)

    fg_check = user32.GetForegroundWindow()
    title_mode = title_mode or (bool(fg_check) and (title_tag in _window_title(user32, fg_check)))
    _drain_console_input()
    print(
        '\n=== Group 9 Real-Time Key-Up Teleop Active (ONLY when this window is focused) ===\n'
        f'  Hold W/S: forward/back ({args.linear:.2f} m/s)  |  Hold A/D: left/right ({args.linear:.2f} m/s)\n'
        f'  Hold Q/E: turn CCW/CW  ({args.turn:.2f} rad/s) |  Hold Shift: fine slow mode ({args.slow_scale:.2f}x)\n'
        '  RELEASE KEYS -> INSTANT STOP (0, 0, 0) within 10 ms\n'
        f'  R: lift UP ({args.lift_up} deg) | F: lift DOWN ({args.lift_down} deg) | X: E-STOP | G: clear E-STOP | P: QR summary | ESC: quit\n',
        flush=True,
    )

    def _send(line):
        if proc.poll() is not None:
            return False
        try:
            proc.stdin.write(line + '\n')
            proc.stdin.flush()
            return True
        except OSError:
            return False

    prev_vel = (0.0, 0.0, 0.0)
    last_send = 0.0
    action_keys = {
        ord('R'): f'LIFT {args.lift_up}',
        ord('F'): f'LIFT {args.lift_down}',
        ord('X'): 'ESTOP',
        ord('G'): 'CLEAR_ESTOP',
        ord('P'): 'QR_SUMMARY',
    }
    prev_action = {vk: False for vk in action_keys}

    was_focused = None
    try:
        while not closed.is_set() and proc.poll() is None:
            now = time.monotonic()
            fg = user32.GetForegroundWindow()
            fg_title = _window_title(user32, fg)
            has_title_focus = bool(fg) and (title_tag in fg_title)
            if has_title_focus:
                title_mode = True
            if msvcrt.kbhit():
                if not title_mode and fg and 'QR Code Monitor' not in fg_title:
                    target_hwnd = fg
                _drain_console_input()
            if args.no_focus_check:
                focused = True
            elif title_mode:
                focused = has_title_focus
            else:
                focused = bool(target_hwnd) and bool(fg) and (fg == target_hwnd)
            if focused != was_focused:
                was_focused = focused
                if focused:
                    print('[INPUT] Terminal focused -> keyboard ACTIVE (English IME recommended)', flush=True)
                else:
                    print('[INPUT] Focus lost -> robot STOPPED (click this terminal window to resume)', flush=True)
            if focused:
                _drain_console_input()
                if _key_down(user32, VK_ESCAPE):
                    break

                for vk, wire in action_keys.items():
                    down = _key_down(user32, vk)
                    if down and not prev_action[vk]:
                        if _send(wire):
                            print(f'[KEY] {chr(vk)} -> {wire}', flush=True)
                    prev_action[vk] = down

                if _key_down(user32, VK_SPACE):
                    vel = (0.0, 0.0, 0.0)
                else:
                    scale = args.slow_scale if _key_down(user32, VK_SHIFT) else 1.0
                    lin = args.linear * scale
                    trn = args.turn * scale
                    vx = (lin if _key_down(user32, ord('W')) else 0.0) - (lin if _key_down(user32, ord('S')) else 0.0)
                    vy = (lin if _key_down(user32, ord('A')) else 0.0) - (lin if _key_down(user32, ord('D')) else 0.0)
                    wz = (trn if _key_down(user32, ord('Q')) else 0.0) - (trn if _key_down(user32, ord('E')) else 0.0)
                    vel = (round(vx, 3), round(vy, 3), round(wz, 3))
            else:
                for vk in prev_action:
                    prev_action[vk] = False
                vel = (0.0, 0.0, 0.0)

            changed = vel != prev_vel
            moving = any(vel)
            if changed or (moving and now - last_send >= 0.04):
                if not _send(f'V {vel[0]:.3f} {vel[1]:.3f} {vel[2]:.3f}'):
                    break
                if changed:
                    if moving:
                        print(f'[DRIVE] vx={vel[0]:+.2f} vy={vel[1]:+.2f} wz={vel[2]:+.2f}', flush=True)
                    else:
                        print('[DRIVE] STOP (0, 0, 0)', flush=True)
                prev_vel = vel
                last_send = now

            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        _send('V 0.000 0.000 0.000')
        _send('QUIT')
        try:
            proc.stdin.close()
        except Exception:
            pass
        try:
            proc.wait(timeout=6.0)
        except subprocess.TimeoutExpired:
            proc.terminate()
        reader_thread.join(timeout=1.0)
        if qr_state_path is not None:
            with state_lock:
                latest_qr_state['session_ended'] = True
                snapshot = dict(latest_qr_state)
            _write_qr_state(qr_state_path, snapshot)
        _drain_console_input()
        print('\nGroup 9 teleop exited cleanly.', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
