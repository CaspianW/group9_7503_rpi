"""Read only BlueRoute START confirmation from a stationary laser scan."""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
from types import SimpleNamespace
import time

import numpy as np
import yaml


def record(snapshot, laser):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node("blue_start_read_only_check")
    scans = []
    last_stamp = -1

    def receive(msg):
        nonlocal last_stamp
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = node.get_clock().now().nanoseconds - stamp
        if stamp > last_stamp and 0 <= age < 850_000_000:
            scans.append(msg)
            last_stamp = stamp

    subscription = node.create_subscription(LaserScan, "/scan", receive, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 8.0
        while len(scans) < 8 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.12)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if len(scans) < 5:
        raise RuntimeError(f"新鲜雷达帧不足（{len(scans)}）")
    geometry = [(m.angle_min, m.angle_increment, m.range_min, m.range_max) for m in scans]
    np.savez_compressed(snapshot, geometry=geometry, laser_in_base=np.asarray(laser),
                        **{f"scan_{i:02}": np.asarray(m.ranges,dtype=np.float32) for i,m in enumerate(scans)})
    print(f"已保存 {len(scans)} 帧静止雷达数据", flush=True)


def check(snapshot, route):
    from blue_start_check_fit import fit_start_observations

    model = json.loads(route.read_text(encoding="utf-8"))
    target = model.get("start_nominal")
    if target is None:
        spec = model["assumptions"]
        target = (*spec["start"], spec["read_start_end_yaw_rad"])
    p = np.load(snapshot)
    scans = [SimpleNamespace(angle_min=g[0],angle_increment=g[1],range_min=g[2],range_max=g[3],
                             ranges=p[f"scan_{i:02}"]) for i,g in enumerate(p["geometry"])]
    pose = fit_start_observations(scans, tuple(p["laser_in_base"]), target)
    distance = math.dist(pose[:2], target[:2])
    correction = math.remainder(target[2] - pose[2], math.tau)
    near_start = distance <= .18 and abs(correction) <= math.radians(15)
    within_route_tolerance = distance <= .025 and abs(correction) <= .045
    result = {"time": datetime.now().astimezone().isoformat(), "target": target, "measured": pose,
              "position_error_m": distance, "turn_deg_positive_left": math.degrees(correction),
              "near_start": near_start, "within_route_start_tolerance": within_route_tolerance}
    snapshot.with_suffix(".json").write_text(json.dumps(result, indent=2)+"\n",encoding="utf-8")
    print(f"实测 x={pose[0]:.3f} m，y={pose[1]:.3f} m，yaw={math.degrees(pose[2]):.1f}°",flush=True)
    print(f"距 START {distance*100:.1f} cm，"
          f"车头{'左' if correction >= 0 else '右'}转 {abs(math.degrees(correction)):.1f}° 对齐朝西",flush=True)
    print(f"固定路线起点容差（2.5 cm、约 2.6°）{'已达到' if within_route_tolerance else '未达到'}",flush=True)
    print("START_CHECK=" + json.dumps(result),flush=True)
    return 0 if within_route_tolerance else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    collect = commands.add_parser("capture")
    collect.add_argument("snapshot",type=Path)
    collect.add_argument("laser",nargs=3,type=float)
    evaluate = commands.add_parser("check")
    evaluate.add_argument("snapshot",type=Path)
    evaluate.add_argument("route",type=Path)
    args=parser.parse_args()
    try:
        if args.action=="capture":
            record(args.snapshot,args.laser)
            return 0
        return check(args.snapshot,args.route)
    except (OSError, ValueError, KeyError, RuntimeError, yaml.YAMLError) as exc:
        print(f"起点未核实，{exc}",flush=True)
        return 1


if __name__=="__main__":
    raise SystemExit(main())
