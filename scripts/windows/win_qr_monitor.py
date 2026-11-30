"""Dedicated Windows terminal displaying live & final 6-point QR scan results."""

import argparse
import ctypes
import json
import os
from pathlib import Path
import sys
import time

_HERE = str(Path(__file__).resolve().parent)
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from qr_display import COMPETITION_LIMIT_S, EXPECTED_SLOTS, SLOT_LABELS


def render_qr_board(state):
    """Render a clean pure-ASCII grading board containing all QR scan results."""
    ended = bool(state.get('session_ended'))
    title = (
        'DASE7503 QR CODE SCAN MONITOR (FINAL - READY FOR SCREENSHOT)'
        if ended
        else 'DASE7503 QR CODE SCAN MONITOR (LIVE)'
    )
    frames = state.get('camera_frames')
    fps = float(state.get('camera_fps') or 0.0)
    if frames is None:
        cam_info = 'camera stream managed on Pi'
    elif int(frames) > 0:
        cam_info = f'camera live: {fps:.1f} Hz, {int(frames)} frames'
    else:
        cam_info = 'waiting for /camera/image_raw frames...'

    scanner_status = state.get('scanner_status', 'WAITING')
    slots = state.get('slots') or {}
    collected = sum(1 for s in EXPECTED_SLOTS if slots.get(s) is not None)
    elapsed = state.get('elapsed_since_start_s')
    start_clock = state.get('start_clock')
    timer_text = (
        f'+{float(elapsed):.1f}s / {COMPETITION_LIMIT_S:.1f}s (started {start_clock or "START"})'
        if elapsed is not None
        else '(starts when START QR is scanned)'
    )

    lines = [
        '=' * 66,
        f'  {title}',
        '=' * 66,
        f"  Mode    : {state.get('mode', 'Group 9 Robot')}",
        f'  Scanner : {scanner_status} | {cam_info}',
    ]
    note = state.get('last_note')
    if note:
        lines.append(f'  Note    : {note}')
    lines.append(f'  Timer   : {timer_text}')
    lines.extend([
        '',
        f'  OFFICIAL 6-POINT CHECKLIST ({collected} / {len(EXPECTED_SLOTS)} COLLECTED):',
    ])

    for slot in EXPECTED_SLOTS:
        label = SLOT_LABELS[slot]
        entry = slots.get(slot)
        if entry is not None:
            extras = []
            if entry.get('clock'):
                extras.append(entry['clock'])
            if entry.get('elapsed_since_start_s') is not None:
                extras.append(f"+{float(entry['elapsed_since_start_s']):.1f}s")
            if entry.get('code_id'):
                extras.append(f"ID={entry['code_id']}")
            suffix = f" ({', '.join(extras)})" if extras else ''
            lines.append(f"  [OK] {label:<6} : {entry.get('payload', ''):<16}{suffix}")
        else:
            lines.append(f'  [  ] {label:<6} : (not scanned yet)')

    lines.extend(['', '  DECODED HISTORY (chronological):'])
    records = state.get('records') or []
    if not records:
        lines.append('  (no QR codes decoded yet - waiting for Pi QR scanner)')
    else:
        for rec in records:
            extras = []
            if rec.get('code_id'):
                extras.append(f"ID={rec['code_id']}")
            if rec.get('elapsed_since_start_s') is not None:
                extras.append(f"+{float(rec['elapsed_since_start_s']):.1f}s")
            if rec.get('rescan'):
                extras.append('RESCAN')
            if not rec.get('valid_format', True):
                extras.append('UNEXPECTED')
            tag = f" ({', '.join(extras)})" if extras else ''
            lines.append(
                f"  #{rec.get('seq', 0):<2} {rec.get('clock', ''):<12} "
                f"[{rec.get('point', '?'):<6}] {rec.get('payload', '')}{tag}"
            )

    lines.extend(['', '  Pi Log  : ~/qr_captures/qr_log.txt'])
    if state.get('summary_path'):
        lines.append(f"  Summary : {state['summary_path']}")
    lines.append('=' * 66)
    if ended:
        lines.append('Session ended. Ready for screenshot.')
    return '\n'.join(lines)


def _clear_and_print(text):
    if sys.platform == 'win32':
        os.system('cls')
    else:
        print('\x1b[2J\x1b[H', end='', flush=True)
    print(text, flush=True)


def run_file_monitor(state_file, mode='Group 9 Robot'):
    if sys.platform == 'win32':
        try:
            ctypes.windll.kernel32.SetConsoleTitleW('DASE7503 Group 9 QR Code Monitor')
        except Exception:
            pass
    last_rendered = None
    last_state = {'mode': mode, 'scanner_status': 'CONNECTING...', 'camera_frames': None}
    while True:
        try:
            raw = state_file.read_text(encoding='utf-8')
            if raw.strip():
                last_state = json.loads(raw)
        except (OSError, ValueError):
            pass
        rendered = render_qr_board(last_state)
        if rendered != last_rendered:
            _clear_and_print(rendered)
            last_rendered = rendered
        if last_state.get('session_ended'):
            break
        time.sleep(0.15)
    try:
        input('\nPress Enter to close this QR monitor window...')
    except (EOFError, KeyboardInterrupt):
        pass
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state-file', type=Path, required=True,
                        help='Local JSON state file fed by win_teleop.py or win_auto_mission.py')
    parser.add_argument('--mode', default='Group 9 Robot',
                        help='Initial display mode label')
    args = parser.parse_args()
    return run_file_monitor(args.state_file, mode=args.mode)


if __name__ == '__main__':
    raise SystemExit(main())
