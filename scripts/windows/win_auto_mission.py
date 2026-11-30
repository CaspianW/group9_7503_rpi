"""One-command Windows SSH launcher for Group 9 autonomous mission + live QR Monitor window."""

import argparse
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
import threading
import time

_HERE = str(Path(__file__).resolve().parent)
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from qr_display import QrSessionTracker


DEFAULT_HOST = os.environ.get('GROUP9_PI_HOST', 'pi@raspberrypi.local')
DEFAULT_REMOTE_DIR = os.environ.get('GROUP9_PI_DIR', '')

_QR_PATTERNS = (
    re.compile(r'\[扫码成功\]\s*(\S+)'),
    re.compile(r'QR code decoded:\s*(\S+)'),
    re.compile(r'QR_CONFIRMED[^\n]*?\b(START|END|RACK[A-D]_[A-Za-z0-9]+)\b'),
)


def extract_qr_payload(line):
    """Extract a decoded QR payload from Group 9 mission/bringup stdout lines, if present."""
    for pat in _QR_PATTERNS:
        m = pat.search(line)
        if m:
            return m.group(1).strip()
    return None


def _write_qr_state(state_path, state):
    tmp = state_path.with_suffix('.tmp')
    try:
        tmp.write_text(json.dumps(state, ensure_ascii=True), encoding='utf-8')
        os.replace(tmp, state_path)
    except OSError:
        pass


def _launch_qr_window(state_path, initial_state, mode_label):
    monitor_script = Path(__file__).resolve().with_name('win_qr_monitor.py')
    if not monitor_script.is_file():
        return None
    if not state_path.exists():
        _write_qr_state(state_path, initial_state)
    cmd = [
        sys.executable,
        str(monitor_script),
        '--state-file',
        str(state_path),
        '--mode',
        mode_label,
    ]
    popen_kwargs = {}
    if sys.platform == 'win32':
        startupinfo = subprocess.STARTUPINFO()
        startupinfo.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        startupinfo.wShowWindow = 4  # SW_SHOWNOACTIVATE: keep main launch terminal focused
        popen_kwargs['creationflags'] = subprocess.CREATE_NEW_CONSOLE
        popen_kwargs['startupinfo'] = startupinfo
    try:
        return subprocess.Popen(cmd, **popen_kwargs)
    except OSError:
        return None


def _remote_dir_resolver_shell(remote_dir, probe_rel):
    if remote_dir:
        if remote_dir == '~':
            return 'repo="$HOME"'
        if remote_dir.startswith('~/'):
            return 'repo="$HOME"/' + shlex.quote(remote_dir[2:])
        return 'repo=' + shlex.quote(remote_dir)
    return (
        'repo=""; '
        'for d in "$HOME/group9_7503_rpi" "$HOME/JackandRos" "$HOME/JackandRos_pi_20261124"; do '
        f'if [ -f "$d/{probe_rel}" ]; then repo="$d"; break; fi; '
        'done; '
        'if [ -z "$repo" ]; then '
        f'echo "[win-auto] Could not find {probe_rel} in ~/group9_7503_rpi, ~/JackandRos, or ~/JackandRos_pi_20261124 (pass --remote-dir)." >&2; '
        'exit 2; fi'
    )


def build_remote_cmd(*, mode='mission', remote_dir='', forwarded_args=None):
    extra = ' '.join(shlex.quote(arg) for arg in (forwarded_args or []))
    suffix = f' {extra}' if extra else ''
    if mode == 'mission':
        probe = 'start_mission.sh'
        run_expr = f'bash "$repo/start_mission.sh"{suffix}'
    elif mode == 'prepare':
        probe = 'prepare_online.sh'
        run_expr = f'bash "$repo/prepare_online.sh"{suffix}'
    elif mode == 'v2':
        probe = 'AutoMapV2/run_ros_v2.sh'
        run_expr = f'JAR_V2_PLATFORM="$repo" bash "$repo/AutoMapV2/run_ros_v2.sh" --execute{suffix}'
    elif mode == 'v2-observe':
        probe = 'AutoMapV2/run_ros_v2.sh'
        run_expr = f'JAR_V2_PLATFORM="$repo" bash "$repo/AutoMapV2/run_ros_v2.sh" --observe{suffix}'
    else:
        raise ValueError(f'Unsupported mode: {mode}')

    # Run inside a child process group and watch stdin for ABORT/EOF so Windows Ctrl+C
    # reliably triggers start_mission.sh / run_ros_v2.sh cleanup traps on the Pi.
    inner = (
        'set -eo pipefail; '
        f'{_remote_dir_resolver_shell(remote_dir, probe)}; '
        'echo "[win-auto] Pi repo: $repo"; '
        f'setsid {run_expr} & '
        'child=$!; '
        'trap \'kill -INT -- "-$child" 2>/dev/null || true\' INT TERM HUP; '
        '(while IFS= read -r _line; do '
        'if [ "$_line" = "ABORT" ]; then kill -INT -- "-$child" 2>/dev/null || true; break; fi; '
        'done; '
        'kill -INT -- "-$child" 2>/dev/null || true) & '
        'watcher=$!; '
        'rc=0; wait "$child" || rc=$?; '
        'kill "$watcher" 2>/dev/null || true; '
        'exit "$rc"'
    )
    return f'bash -lc {shlex.quote(inner)}'


def build_ssh_cmd(host, *, mode='mission', remote_dir='', forwarded_args=None):
    return [
        'ssh', '-4', '-o', 'StrictHostKeyChecking=accept-new',
        '-o', 'Compression=no', '-o', 'ServerAliveInterval=5',
        '-o', 'ServerAliveCountMax=3', '-o', 'ConnectTimeout=10',
        host,
        build_remote_cmd(mode=mode, remote_dir=remote_dir, forwarded_args=forwarded_args),
    ]


def _build_qr_snapshot(tracker, mode_label, scanner_status, last_note, *, session_ended=False):
    elapsed = None
    start_clock = None
    if tracker.start_mono is not None:
        elapsed = round(time.monotonic() - tracker.start_mono, 1)
        start_entry = tracker.slots.get('START')
        if start_entry:
            start_clock = start_entry.get('clock')
    return {
        'mode': mode_label,
        'scanner_status': scanner_status,
        'camera_frames': None,
        'camera_fps': 0.0,
        'last_note': last_note,
        'elapsed_since_start_s': elapsed,
        'start_clock': start_clock,
        'slots': tracker.slots,
        'records': tracker.records,
        'summary_path': str(tracker.summary_path) if tracker.summary_path else None,
        'session_ended': bool(session_ended),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default=DEFAULT_HOST,
                        help=f'SSH target on Pi (default: {DEFAULT_HOST} or env GROUP9_PI_HOST)')
    parser.add_argument('--remote-dir', default=DEFAULT_REMOTE_DIR,
                        help='Repo directory on Pi (auto-detects ~/group9_7503_rpi, ~/JackandRos, ~/JackandRos_pi_20261124)')
    parser.add_argument('--mode', choices=('mission', 'prepare', 'v2', 'v2-observe'), default='mission',
                        help='Pi launcher mode: mission (start_mission.sh), prepare (prepare_online.sh), v2 (AutoMapV2 --execute), v2-observe')
    parser.add_argument('--no-qr-window', action='store_true',
                        help='Do not auto-open the separate Windows QR Code Monitor terminal window')
    args, forwarded = parser.parse_known_args(argv)

    mode_label = f'Group 9 Auto Mission ({args.mode})'
    ssh_cmd = build_ssh_cmd(
        args.host, mode=args.mode, remote_dir=args.remote_dir, forwarded_args=forwarded,
    )
    print(f'Connecting to {args.host} ({mode_label}) ... (enter SSH password if prompted)', flush=True)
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

    connected = threading.Event()
    closed = threading.Event()
    qr_state_path = (
        None if args.no_qr_window
        else Path(tempfile.gettempdir()) / f'group9-auto-qr-{os.getpid()}.json'
    )
    tracker = QrSessionTracker(summary_path=None)
    state_lock = threading.Lock()
    state_meta = {
        'scanner_status': 'STARTING...',
        'last_note': f'Running {args.mode} on {args.host}...',
    }

    def _flush_qr_state(*, ended=False):
        if qr_state_path is None:
            return
        with state_lock:
            snap = _build_qr_snapshot(
                tracker, mode_label, state_meta['scanner_status'], state_meta['last_note'],
                session_ended=ended,
            )
        _write_qr_state(qr_state_path, snap)

    def _reader():
        try:
            for line in proc.stdout:
                text = line.rstrip('\r\n')
                if not text:
                    continue
                if text.startswith('[') or 'ROS' in text or 'PREPARED' in text:
                    connected.set()
                payload = extract_qr_payload(text)
                if payload:
                    connected.set()
                    with state_lock:
                        entry, _ = tracker.record(payload)
                        state_meta['scanner_status'] = 'DECODED'
                        state_meta['last_note'] = f"Last decoded: {entry['payload']} ({entry['point']})"
                    _flush_qr_state()
                elif '[完成]' in text or '[结束]' in text or '[未完成]' in text or 'PREPARED' in text:
                    with state_lock:
                        state_meta['last_note'] = text[:120]
                        if 'PREPARED' in text or '[自动开始]' in text:
                            state_meta['scanner_status'] = 'LIVE'
                    _flush_qr_state()
                print(text, flush=True)
        finally:
            closed.set()

    reader_thread = threading.Thread(target=_reader, daemon=True)
    reader_thread.start()

    rc = 1
    try:
        while not connected.is_set() and not closed.is_set():
            time.sleep(0.05)

        if qr_state_path is not None and connected.is_set():
            _flush_qr_state()
            with state_lock:
                snap = _build_qr_snapshot(
                    tracker, mode_label, state_meta['scanner_status'], state_meta['last_note'],
                )
            if _launch_qr_window(qr_state_path, snap, mode_label) is not None:
                print('[QR-WIN] Opened dedicated QR Code Monitor window.', flush=True)

        while not closed.is_set() and proc.poll() is None:
            if tracker.start_mono is not None:
                _flush_qr_state()
            time.sleep(0.25)
        rc = proc.wait()
        if not connected.is_set() and rc != 0:
            print(f'[win-auto] Remote SSH session ended before mission started (exit code {rc}).', flush=True)
    except KeyboardInterrupt:
        print('\n[win-auto] Ctrl+C received -> sending ABORT to stop robot and clean up Pi session...', flush=True)
        try:
            if proc.poll() is None and proc.stdin is not None:
                proc.stdin.write('ABORT\n')
                proc.stdin.flush()
                proc.stdin.close()
        except OSError:
            pass
        try:
            rc = proc.wait(timeout=12.0)
        except subprocess.TimeoutExpired:
            proc.terminate()
            rc = 130
    finally:
        if proc.poll() is None:
            try:
                proc.terminate()
            except OSError:
                pass
        reader_thread.join(timeout=1.0)
        _flush_qr_state(ended=True)
    return int(rc)


if __name__ == '__main__':
    raise SystemExit(main())
