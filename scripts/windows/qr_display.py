"""Shared QR payload parser, session tracker, and ASCII terminal formatter."""

from datetime import datetime
import json
from pathlib import Path
import re
import time


EXPECTED_SLOTS = ('START', 'RACKA', 'RACKB', 'RACKC', 'RACKD', 'END')
SLOT_LABELS = {
    'START': 'START',
    'RACKA': 'RACK A',
    'RACKB': 'RACK B',
    'RACKC': 'RACK C',
    'RACKD': 'RACK D',
    'END': 'END',
}
COMPETITION_LIMIT_S = 180.0
DEFAULT_SUMMARY_PATH = Path.home() / 'qr_captures' / 'win_qr_summary.json'
_RACK_RE = re.compile(r'^RACK([A-D])_([A-Za-z0-9]+)$')


def parse_qr_payload(raw):
    """Parse an official DASE7503 QR string into slot, display point, and rack ID."""
    payload = (raw or '').strip()
    if payload == 'START':
        return {'payload': 'START', 'slot': 'START', 'point': 'START', 'code_id': None, 'valid_format': True}
    if payload == 'END':
        return {'payload': 'END', 'slot': 'END', 'point': 'END', 'code_id': None, 'valid_format': True}
    match = _RACK_RE.fullmatch(payload)
    if match:
        letter, code_id = match.groups()
        return {
            'payload': payload,
            'slot': f'RACK{letter}',
            'point': f'RACK {letter}',
            'code_id': code_id,
            'valid_format': True,
        }
    return {'payload': payload, 'slot': None, 'point': 'OTHER', 'code_id': None, 'valid_format': False}


class QrSessionTracker:
    """Track decoded QR payloads across the 6 course slots and persist a non-fatal JSON summary."""

    def __init__(self, summary_path=DEFAULT_SUMMARY_PATH):
        self.summary_path = Path(summary_path).expanduser() if summary_path is not None else None
        self.records = []
        self.slots = {slot: None for slot in EXPECTED_SLOTS}
        self.start_mono = None
        self._all_collected_announced = False
        self.last_save_error = None
        self._saved = False

    def collected_count(self):
        return sum(1 for value in self.slots.values() if value is not None)

    def missing_slots(self):
        return [slot for slot in EXPECTED_SLOTS if self.slots[slot] is None]

    def record(self, raw_payload, now_dt=None, now_mono=None):
        if now_dt is None:
            now_dt = datetime.now().astimezone()
        if now_mono is None:
            now_mono = time.monotonic()

        parsed = parse_qr_payload(raw_payload)
        slot = parsed['slot']
        rescan = bool(slot and self.slots[slot] is not None)
        timer_started = False
        if slot == 'START' and self.start_mono is None:
            self.start_mono = now_mono
            timer_started = True

        elapsed_s = round(now_mono - self.start_mono, 1) if self.start_mono is not None else None
        clock = f"{now_dt.strftime('%H:%M:%S')}.{now_dt.microsecond // 1000:03d}"
        entry = {
            'seq': len(self.records) + 1,
            'timestamp_iso': now_dt.isoformat(timespec='milliseconds'),
            'clock': clock,
            'elapsed_since_start_s': elapsed_s,
            'payload': parsed['payload'],
            'slot': slot,
            'point': parsed['point'],
            'code_id': parsed['code_id'],
            'valid_format': parsed['valid_format'],
            'rescan': rescan,
            'timer_started': timer_started,
        }
        self.records.append(entry)
        if slot is not None:
            self.slots[slot] = entry

        just_completed = self.collected_count() == len(EXPECTED_SLOTS) and not self._all_collected_announced
        if just_completed:
            self._all_collected_announced = True

        self._save_summary_nonfatal(now_dt)
        return entry, just_completed

    def _save_summary_nonfatal(self, now_dt):
        if self.summary_path is None:
            return
        data = {
            'updated_at': now_dt.isoformat(timespec='milliseconds'),
            'collected_count': self.collected_count(),
            'expected_count': len(EXPECTED_SLOTS),
            'missing_slots': self.missing_slots(),
            'slots': self.slots,
            'history': self.records,
        }
        try:
            self.summary_path.parent.mkdir(parents=True, exist_ok=True)
            self.summary_path.write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
            self.last_save_error = None
            self._saved = True
        except OSError as exc:
            self.last_save_error = str(exc)
            self._saved = False

    def format_banner(self, entry):
        collected = self.collected_count()
        total = len(EXPECTED_SLOTS)
        if entry['valid_format']:
            header = f"[QR DECODED {collected}/{total}] {entry['clock']}"
            if entry['elapsed_since_start_s'] is not None:
                header += f" (+{entry['elapsed_since_start_s']:.1f}s / {int(COMPETITION_LIMIT_S)}s)"
            if entry['rescan']:
                header += ' [RESCAN]'
        else:
            header = f"[QR DECODED (UNEXPECTED FORMAT)] {entry['clock']}"

        lines = [
            '',
            '======================================================',
            header,
            f"  Point   : {entry['point']}",
            f"  Payload : {entry['payload']}",
        ]
        if entry['code_id']:
            lines.append(f"  Code ID : {entry['code_id']}")
        if entry['timer_started']:
            lines.append(f"  Timer   : {int(COMPETITION_LIMIT_S)}s competition timer started")
        missing = self.missing_slots()
        missing_str = 'NONE (ALL 6/6 COLLECTED!)' if not missing else ', '.join(missing)
        lines.append(f'  Missing : {missing_str}')
        lines.append('======================================================')
        return '\n'.join(lines)

    def format_summary(self):
        collected = self.collected_count()
        total = len(EXPECTED_SLOTS)
        lines = [
            '',
            f'================ QR DECODED SUMMARY ({collected}/{total}) ================',
        ]
        for slot in EXPECTED_SLOTS:
            label = SLOT_LABELS[slot]
            entry = self.slots[slot]
            if entry is not None:
                timing = entry['clock']
                if entry['elapsed_since_start_s'] is not None:
                    timing += f", t=+{entry['elapsed_since_start_s']:.1f}s"
                lines.append(f"  [OK] {label:<6} : {entry['payload']:<16} ({timing})")
            else:
                lines.append(f'  [  ] {label:<6} : (not scanned)')

        other = [r['payload'] for r in self.records if not r['valid_format']]
        if other:
            lines.append(f"  Other   : {', '.join(other)}")
        lines.append('  Pi Log  : ~/qr_captures/qr_log.txt')
        if self._saved and self.last_save_error is None:
            lines.append(f'  Summary : {self.summary_path}')
        lines.append('==========================================================')
        return '\n'.join(lines)
