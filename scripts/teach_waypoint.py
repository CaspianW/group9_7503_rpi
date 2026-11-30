#!/usr/bin/env python3
"""Capture a stopped base_link pose and update one mission waypoint."""

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import statistics
import time

import yaml


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / "config" / "mission_real_20261124.yaml"
DIRECT_TARGETS = {
    "start": "start_pose",
    "end": "end_pose",
    "end-view": "end_view_pose",
}
PAIR_TARGETS = {
    "qr": "rack_qr_view_xy",
    "dock-view": "rack_dock_view_xy",
    "dock-refine": "rack_dock_refine_xy",
    "drop-stage": "drop_stage_xy",
}


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def parse_target(text, params):
    value = text.strip().lower()
    if value in DIRECT_TARGETS:
        return {"kind": "direct", "key": DIRECT_TARGETS[value], "slot": None, "name": value}
    for index, rack in enumerate(params["rack_names"]):
        rack = str(rack).lower()
        if value in (f"drop-{rack}", f"pickup-{rack}"):
            kind = value.split("-", 1)[0]
            return {"kind": kind, "key": kind, "slot": index, "name": value}
        for prefix, key in PAIR_TARGETS.items():
            if value == f"{prefix}-{rack}":
                return {"kind": "pair", "key": key, "slot": index, "name": value}
    choices = ", ".join(
        ["start", "end", "end-view"]
        + [f"{prefix}-{rack}" for rack in params["rack_names"] for prefix in (*PAIR_TARGETS, "pickup", "drop")]
    )
    raise ValueError("Unknown target. Use one of: " + choices)


def require_finite(values, label):
    if not all(isinstance(value, (int, float)) and math.isfinite(value) for value in values):
        raise ValueError(label + " must contain finite numbers")


def array_value(params, key, slot):
    values = params.get(key)
    if not isinstance(values, list) or len(values) != 2 * len(params["rack_names"]):
        raise ValueError(key + " must contain one x,y pair per rack")
    offset = 2 * slot
    return list(values[offset:offset + 2])


def pair_target_yaw(params, target, x, y):
    slot = target["slot"]
    if target["key"] == "rack_qr_view_xy":
        if params.get("rack_qr_face_on", False):
            return float(params["rack_yaw"][slot])
        return math.atan2(params["rack_y"][slot] - y, params["rack_x"][slot] - x)
    if target["key"] in ("rack_dock_view_xy", "rack_dock_refine_xy"):
        return float(params["rack_yaw"][slot])
    if target["key"] == "drop_stage_xy":
        return float(params["drop_yaw"][slot])
    raise ValueError("Unknown paired target")


def apply_pose(params, target, pose, yaw_tolerance):
    from jar_navigation.safety import SUPPORT_X, SUPPORT_Y

    x, y, yaw = map(float, pose)
    require_finite((x, y, yaw), "Measured pose")
    if target["kind"] == "direct":
        key = target["key"]
        old = list(params[key])
        params[key] = [x, y, yaw]
        return old, [x, y, yaw]

    if target["kind"] == "pair":
        key = target["key"]
        old = array_value(params, key, target["slot"])
        required_yaw = pair_target_yaw(params, target, x, y)
        error = wrap(yaw - required_yaw)
        if abs(error) > yaw_tolerance:
            raise ValueError(
                f"Measured yaw is {math.degrees(error):.2f} degrees from this target's "
                "automatic heading; rotate the robot to the required direction and recapture"
            )
        values = list(params[key])
        values[2 * target["slot"]:2 * target["slot"] + 2] = [x, y]
        params[key] = values
        return old, [x, y]

    if target["kind"] in ("drop", "pickup"):
        slot = target["slot"]
        prefix = "drop" if target["kind"] == "drop" else "rack"
        keys = tuple(f"{prefix}_{field}" for field in ("x", "y", "yaw"))
        old = [float(params[key][slot]) for key in keys]
        c, s = math.cos(yaw), math.sin(yaw)
        next_pose = [x + c * SUPPORT_X - s * SUPPORT_Y, y + s * SUPPORT_X + c * SUPPORT_Y, yaw]
        for key, value in zip(keys, next_pose):
            params[key][slot] = value
        return old, next_pose

    raise ValueError("Unknown target kind")


def write_json(path, value):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)


def write_config(path, data):
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    backup = path.with_name(path.name + ".before_teach_" + timestamp)
    backup.write_bytes(path.read_bytes())
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        yaml.safe_dump(data, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )
    temporary.replace(path)
    return backup


def circular_mean(values):
    return math.atan2(
        sum(math.sin(value) for value in values),
        sum(math.cos(value) for value in values),
    )


def summarize(samples):
    x = statistics.median(sample[0] for sample in samples)
    y = statistics.median(sample[1] for sample in samples)
    yaw = circular_mean([sample[2] for sample in samples])
    spread = (
        max(abs(sample[0] - x) for sample in samples),
        max(abs(sample[1] - y) for sample in samples),
        max(abs(wrap(sample[2] - yaw)) for sample in samples),
    )
    return (x, y, yaw), spread


def capture_pose(map_frame, seconds, maximum_position_spread, maximum_yaw_spread):
    import rclpy
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.node import Node
    from std_srvs.srv import Empty
    from tf2_ros import Buffer, TransformException, TransformListener

    class PoseTeacher(Node):
        def __init__(self):
            super().__init__("waypoint_pose_teacher")
            self.amcl = None
            self.amcl_at = None
            self.odom = None
            self.odom_at = None
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.update = self.create_client(Empty, "/request_nomotion_update")
            self.create_subscription(
                PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl, 10
            )
            self.create_subscription(Odometry, "/odom", self.on_odom, 10)

        def on_amcl(self, message):
            self.amcl = message
            self.amcl_at = time.monotonic()

        def on_odom(self, message):
            self.odom = message
            self.odom_at = time.monotonic()

        def spin_until(self, predicate, timeout, label):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                if predicate():
                    return
            raise RuntimeError("Timed out waiting for " + label)

        def refresh_amcl(self):
            if not self.update.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("AMCL update service is unavailable")
            sent = time.monotonic()
            future = self.update.call_async(Empty.Request())
            self.spin_until(future.done, 2.0, "AMCL update request")
            if future.exception() is not None:
                raise RuntimeError("AMCL update failed: " + str(future.exception()))
            self.spin_until(
                lambda: self.amcl_at is not None and self.amcl_at > sent,
                2.0,
                "fresh AMCL pose",
            )

        def fresh_transform(self):
            try:
                transform = self.tf.lookup_transform(
                    map_frame, "base_link", rclpy.time.Time()
                )
            except TransformException:
                return None
            stamp = rclpy.time.Time.from_msg(transform.header.stamp)
            age_ns = (self.get_clock().now() - stamp).nanoseconds
            return transform if 0 <= age_ns <= 750_000_000 else None

        def pose(self, transform):
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            yaw = math.atan2(
                2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z),
            )
            return translation.x, translation.y, yaw

    rclpy.init()
    node = PoseTeacher()
    try:
        node.spin_until(
            lambda: node.odom is not None and time.monotonic() - node.odom_at < 0.3,
            5.0,
            "live odometry",
        )
        node.refresh_amcl()
        node.spin_until(node.fresh_transform, 5.0, f"fresh {map_frame} -> base_link transform")
        samples = []
        last_stamp = None
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() - node.odom_at > 0.3:
                raise RuntimeError("Odometry became stale during capture")
            twist = node.odom.twist.twist
            if math.hypot(twist.linear.x, twist.linear.y) > 0.02:
                raise RuntimeError("Robot is still translating; stop and recapture")
            if abs(twist.angular.z) > 0.05:
                raise RuntimeError("Robot is still rotating; stop and recapture")
            transform = node.fresh_transform()
            if transform is None or transform.header.stamp == last_stamp:
                continue
            last_stamp = transform.header.stamp
            samples.append(node.pose(transform))
        if len(samples) < 3:
            raise RuntimeError("Too few fresh localization samples; stop and recapture")
        pose, spread = summarize(samples)
        if spread[0] > maximum_position_spread or spread[1] > maximum_position_spread:
            raise RuntimeError(
                f"Position spread is {spread[0]*1000:.1f}/{spread[1]*1000:.1f} mm; recapture after full stop"
            )
        if spread[2] > maximum_yaw_spread:
            raise RuntimeError(
                f"Yaw spread is {math.degrees(spread[2]):.2f} degrees; recapture after full stop"
            )
        covariance = [
            float(node.amcl.pose.covariance[index]) for index in (0, 7, 35)
        ]
        return samples, pose, spread, covariance
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def validate_test_pose(map_path, target, pose, covariance, params):
    import cv2
    import numpy as np
    from jar_navigation.safety import circle_overlay, grid_collision

    limits = [float(params.get("drop_max_xy_sigma_m", 0.03))] * 2
    limits.append(float(params.get("drop_max_yaw_sigma_rad", 0.08)))
    if not all(0 <= variance <= limit**2 for variance, limit in zip(covariance, limits)):
        raise ValueError("AMCL covariance exceeds the test calibration limit")

    spec = yaml.safe_load(map_path.read_text(encoding="utf-8"))
    image_path = map_path.parent / spec["image"]
    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if image is None or spec.get("mode", "trinary") != "trinary":
        raise ValueError("Cannot verify calibration against the prior occupancy map")
    probability = 1.0 - image.astype(float) / 255.0
    if spec.get("negate", 0):
        probability = 1.0 - probability
    data = np.flipud(np.where(
        probability > spec["occupied_thresh"],
        100,
        np.where(probability < spec["free_thresh"], 0, -1),
    ))
    height, width = data.shape
    resolution, origin = float(spec["resolution"]), tuple(spec["origin"])
    grid = data.ravel().tolist()
    for field in ("start_obstacle_circle", "exit_obstacle_circle"):
        circle = params.get(field)
        if circle and circle[2] > 0.0:
            if origin[2] != 0.0:
                raise ValueError("Fixed obstacle overlay requires the course map axes")
            grid = circle_overlay(grid, width, height, resolution, origin[:2], circle)
    loaded = target["kind"] == "drop" or target["key"] == "drop_stage_xy"
    if grid_collision(grid, width, height, resolution, origin, pose, 0.0, 0.0, 0.0, loaded):
        raise ValueError("Vehicle footprint intersects a wall, fixed obstacle, or unknown map area")

    if target["kind"] != "drop" or not params.get("release_in_region"):
        return
    from jar_navigation.safety import SUPPORT_X, SUPPORT_Y

    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    hx = max(.0735, params["rack_leg_x"] + params["rack_leg_radius"])
    hy = max(.183, params["rack_leg_y"] + params["rack_leg_radius"])
    x0, x1, y0, y1 = params["drop_region"]
    for a in (SUPPORT_X - hx, SUPPORT_X + hx):
        for b in (SUPPORT_Y - hy, SUPPORT_Y + hy):
            if not (x0 <= x + c*a - s*b <= x1 and y0 <= y + s*a + c*b <= y1):
                raise ValueError("Measured drop rack would extend outside the release area")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", required=True, help="start, end-view, pickup-A, drop-A, qr-A, dock-view-A, dock-refine-A, drop-stage-A")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--map-frame", default="map")
    parser.add_argument("--seconds", type=float, default=1.5)
    parser.add_argument("--max-position-spread-mm", type=float, default=10.0)
    parser.add_argument("--max-yaw-spread-deg", type=float, default=0.5)
    parser.add_argument("--yaw-tolerance-deg", type=float, default=4.5)
    parser.add_argument("--output-dir", type=Path, default=Path.home() / "jar_runs" / "waypoint_teach")
    parser.add_argument("--check-map", type=Path, help="Validate a test mark against the prior map")
    parser.add_argument("--write", action="store_true", help="Update the mission YAML after capture")
    args = parser.parse_args()

    config_path = args.config.expanduser().resolve()
    data = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    params = data["mission_control"]["ros__parameters"]
    target = parse_target(args.target, params)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output = args.output_dir.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    report_path = output / f"{target['name']}_{stamp}.json"
    try:
        samples, pose, spread, covariance = capture_pose(
            args.map_frame,
            args.seconds,
            args.max_position_spread_mm / 1000.0,
            math.radians(args.max_yaw_spread_deg),
        )
    except RuntimeError as error:
        if args.check_map is None:
            raise
        write_json(report_path, {
            "time": datetime.now().astimezone().isoformat(), "target": target["name"],
            "config": str(config_path), "config_written": False, "rejection": str(error),
        })
        print(f"report: {report_path}")
        raise SystemExit(str(error)) from error

    rejection = None
    old, new = None, None
    try:
        if args.check_map is not None:
            validate_test_pose(args.check_map, target, pose, covariance, params)
        old, new = apply_pose(params, target, pose, math.radians(args.yaw_tolerance_deg))
    except ValueError as error:
        if args.check_map is None:
            raise
        rejection = str(error)

    backup = write_config(config_path, data) if args.write and rejection is None else None
    report = {
        "time": datetime.now().astimezone().isoformat(),
        "target": target["name"],
        "map_frame": args.map_frame,
        "base_link_pose": dict(x=pose[0], y=pose[1], yaw=pose[2]),
        "spread": dict(
            x_mm=spread[0] * 1000.0,
            y_mm=spread[1] * 1000.0,
            yaw_deg=math.degrees(spread[2]),
        ),
        "covariance_xx_yy_yaw": covariance,
        "old_value": old,
        "new_value": new,
        "samples": [list(sample) for sample in samples],
        "config": str(config_path),
        "config_written": backup is not None,
        "backup": str(backup) if backup else None,
        "rejection": rejection,
    }
    write_json(report_path, report)

    print(f"target: {target['name']}")
    print(f"base_link: x={pose[0]:.6f}, y={pose[1]:.6f}, yaw={pose[2]:.6f} rad ({math.degrees(pose[2]):.3f} deg)")
    print(f"spread: x={spread[0]*1000:.2f} mm, y={spread[1]*1000:.2f} mm, yaw={math.degrees(spread[2]):.3f} deg")
    print(f"old: {old}")
    print(f"new: {new}")
    print(f"report: {report_path}")
    if rejection is not None:
        raise SystemExit(rejection)
    if backup:
        print(f"updated: {config_path}")
        print(f"backup: {backup}")
    else:
        print("dry run: mission YAML was not changed; add --write to apply")


if __name__ == "__main__":
    main()
