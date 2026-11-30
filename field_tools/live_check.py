#!/usr/bin/env python3
"""在线检查：雷达 /scan、里程计 /odom、ESP32 /v8_status 是否有新鲜数据。

只订阅话题，不发布任何运动或升降指令。需要设备已经在运行
（open_terminal_remote.sh 或 prepare_online.sh 开着）。
用法：python3 live_check.py [秒数，默认 5]
"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

TOPICS = (
    ('/scan', LaserScan, 5.0, '雷达'),
    ('/odom', Odometry, 5.0, '里程计'),
    ('/v8_status', String, 2.0, 'ESP32状态'),
    ('/amcl_pose', PoseWithCovarianceStamped, None, 'AMCL定位（只在任务会话里有）'),
)


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    rclpy.init()
    node = rclpy.create_node('field_live_check')
    seen = {name: [] for name, *_ in TOPICS}
    last = {}

    def callback(name):
        def receive(msg):
            seen[name].append(time.monotonic())
            last[name] = msg
        return receive

    for name, kind, _, _ in TOPICS:
        node.create_subscription(kind, name, callback(name), qos_profile_sensor_data)
    end = time.monotonic() + seconds + 2.0  # 前 2 秒给 ROS 发现节点
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    failures = 0
    for name, _, minimum, label in TOPICS:
        stamps = seen[name]
        rate = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 2 else 0.0
        if minimum is None:
            print(f'[信息] {label} {name}: {len(stamps)} 条')
            continue
        if rate >= minimum:
            print(f'[通过] {label} {name}: {rate:.1f} Hz')
        else:
            failures += 1
            print(f'[失败] {label} {name}: {rate:.1f} Hz（要求 ≥ {minimum:g} Hz）')

    scan = last.get('/scan')
    if scan is not None:
        valid = [r for r in scan.ranges if math.isfinite(r) and scan.range_min <= r <= scan.range_max]
        share = len(valid) / max(1, len(scan.ranges))
        tag = '通过' if share >= 0.3 else '注意'
        print(f'[{tag}] 雷达有效点比例 {share:.0%}（太低说明被挡住或雷达没转稳）')

    status = last.get('/v8_status')
    if status is not None:
        try:
            s = json.loads(status.data)
        except (ValueError, TypeError):
            s = {}
        if s:
            print(f"[信息] ESP32: enabled={s.get('enabled')} inhibited={s.get('inhibited')} "
                  f"lift_state={s.get('lift_state')} 升降角={s.get('angle')} "
                  f"calibrated_mask={s.get('calibrated_mask')} calibrating={s.get('calibrating')}")
            if s.get('motor_fault') or s.get('motor_fault_latched'):
                failures += 1
                print(f"[失败] 电机故障 wheel={s.get('motor_fault_wheel')} detail={s.get('motor_fault_detail')}")
            if s.get('lift_fault'):
                failures += 1
                print('[失败] 升降故障 lift_fault=1')
            if s.get('calibrated_mask') not in (None, 15):
                print('[注意] calibrated_mask 不是 15：编码器校准未完成，自动模式可能拒绝开车')

    pose = last.get('/amcl_pose')
    if pose is not None:
        p = pose.pose.pose
        c = pose.pose.covariance
        yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        print(f'[信息] AMCL 位姿 x={p.position.x:.3f} y={p.position.y:.3f} yaw={math.degrees(yaw):.1f}° '
              f'σx={math.sqrt(max(c[0], 0)):.3f} σy={math.sqrt(max(c[7], 0)):.3f} '
              f'σyaw={math.degrees(math.sqrt(max(c[35], 0))):.1f}°')

    node.destroy_node()
    rclpy.try_shutdown()
    print('在线检查：' + ('全部通过' if failures == 0 else f'{failures} 项失败'))
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
