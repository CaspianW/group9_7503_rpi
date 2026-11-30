#!/usr/bin/env python3
"""汇总最近几轮自动任务：停在哪一步、程序给的原因、像哪一类问题。只读，不碰小车。

用法：python3 runs_summary.py [运行目录根，默认 ~/jar_runs] [-n 轮数，默认 5]
"""
import argparse
import datetime
import json
import re
from pathlib import Path

# bringup.log 里和供电/硬件相关的告警
HW_PATTERNS = (
    ('No fresh v8 STATUS', 'ESP32串口断续'),
    ('process has died', '有节点退出/崩溃'),
    ('Motor fault', '电机故障'),
    ('Lift command rejected', '升降指令被拒'),
    ('Serial device already in use', '串口被占用'),
)
MANUAL = ('Manual control requested',)
STOPPED = ('Interrupted', 'ROS shutdown', 'KeyboardInterrupt')
DEVICE = ('Stale', 'did not become ready', 'fresh map/scan required')
CONFIG_KEYS = ('rack_dock_require_live_clearance', 'rack_qr_face_on', 'rack_qr_require_expected',
               'lifter_up_angle', 'lifter_down_angle')


def read_text(path):
    try:
        return path.read_text(encoding='utf-8', errors='replace')
    except OSError:
        return ''


def read_config(trace):
    text = read_text(trace / 'mission.yaml')
    values = {}
    for key in CONFIG_KEYS:
        match = re.search(rf'^\s*{key}:\s*(\S+)', text, re.M)
        values[key] = match.group(1) if match else '未设置'
    return values


def classify(result, reason, mission_log):
    if result is None:
        if 'did not become ready' in mission_log:
            return '启动失败（Nav2/定位没就绪）'
        return '没有报告（启动中被停止、进程被杀或 SSH 断开）'
    if result.get('success') is True:
        return '成功'
    if any(word in reason for word in MANUAL):
        return '人工接管（遥控按了空格/X）'
    if reason in STOPPED or any(word in reason for word in STOPPED):
        return '人工停止（Ctrl+C 或终端断开）'
    if 'did not become ready' in reason:
        boot = [e for e in result.get('events', []) if e.get('state') == 'BOOT_WAIT']
        if boot and boot[-1].get('localization') is False:
            return '启动失败：90秒内 AMCL 一直没定位（先查雷达供电/USB、/scan 和 /odom 有没有数据）'
        return '启动失败：90秒内 Nav2 没就绪'
    if any(word in reason for word in DEVICE):
        return '设备/供电嫌疑（传感器或里程计数据断了）'
    return '程序判定失败（算法/参数/摆放）'


def progress(events):
    """最远走到哪：最后一个货架相关状态。"""
    last = '未出发'
    for event in events:
        state = event.get('state', '')
        rack = event.get('rack') or event.get('target') or ''
        if state in ('NAVIGATE', 'DIRECT_APPROACH', 'CONFIRM_QR', 'QR_CONFIRMED', 'DOCK', 'LIFT',
                     'RELEASE', 'DELIVERED', 'FINISH_SCAN', 'DONE', 'RACK_LIDAR_POSE'):
            last = f'{state} {rack}'.strip()
            if state == 'QR_CONFIRMED':
                last += ' ' + str(event.get('code', ''))
    return last


def stamp(seconds):
    return datetime.datetime.fromtimestamp(seconds).strftime('%m-%d %H:%M:%S')


def summarize(trace):
    lines = [f'== {trace.name}']
    result_path = trace / 'mission_result.json'
    result = None
    if result_path.exists():
        try:
            result = json.loads(read_text(result_path))
        except json.JSONDecodeError:
            result = None
    mission_log = read_text(trace / 'mission.log')
    bringup_log = read_text(trace / 'bringup.log')
    events = (result or {}).get('events', [])
    reason = str((result or {}).get('reason') or '')
    first = events[0]['time'] if events else trace.stat().st_mtime
    lines.append(f'开始时间: {stamp(first)}')
    config = read_config(trace)
    lines.append('配置: ' + ', '.join(f'{k}={v}' for k, v in config.items()))
    if result is None:
        tail = [line for line in mission_log.splitlines() if line.strip()][-3:]
        lines.append('结果: 没有 mission_result.json')
        lines.extend('  mission.log 末尾: ' + line[-160:] for line in tail)
    else:
        ok = result.get('success') is True
        lines.append(f"结果: {'成功' if ok else '失败'}  原因: {reason or '无'}")
        lines.append(f"已送达: {result.get('delivered') or '无'}  结束时载货: "
                     f"{'是' if result.get('carrying') else '否'}  最远: {progress(events)}")
        times = {}
        for event in events:
            times.setdefault(event.get('state'), event.get('time'))
        parts = []
        if 'PREPARED' in times:
            parts.append(f"开机到PREPARED {times['PREPARED'] - first:.1f}s")
        if 'START' in times:
            parts.append(f"开机到读到START {times['START'] - first:.1f}s")
            end = events[-1]['time']
            parts.append(f"START后运行 {end - times['START']:.1f}s")
        if parts:
            lines.append('耗时: ' + '；'.join(parts))
        retries = sum(1 for e in events if e.get('state') in ('NAV_RETRY', 'NAV_RIGHT_RECOVERY'))
        if retries:
            lines.append(f'导航重试/横移脱困次数: {retries}')
    category = classify(result, reason, mission_log)
    flags = []
    for pattern, label in HW_PATTERNS:
        count = bringup_log.count(pattern)
        if count:
            flags.append(f'{label}×{count}')
    if flags and category.startswith('程序判定'):
        category += '（同时有设备告警，要结合人工备注判断）'
    lines.append('分类: ' + category)
    lines.append('设备告警: ' + ('，'.join(flags) if flags else '无'))
    notes = read_text(trace / 'NOTES.txt').strip()
    lines.append('人工备注: ' + (notes.replace('\n', ' | ') if notes else '（没有，跑完请用 note_run.sh 补一条）'))
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='?', default=str(Path.home() / 'jar_runs'))
    parser.add_argument('-n', type=int, default=5)
    args = parser.parse_args()
    root = Path(args.runs).expanduser()
    traces = sorted((p for p in root.glob('motion_trace_*') if p.is_dir()),
                    key=lambda p: p.stat().st_mtime, reverse=True)[:args.n]
    if not traces:
        print(f'{root} 下没有 motion_trace_* 目录')
        return 1
    print('\n\n'.join(summarize(trace) for trace in traces))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
