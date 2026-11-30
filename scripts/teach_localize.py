#!/usr/bin/env python3
"""Initialize AMCL at the confirmed START pose or verify existing localization."""
import argparse
from collections import Counter
import math
from pathlib import Path
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener
import yaml


def seed_message(stamp, map_frame, coordinates, xy_variance, yaw_variance):
    x, y, yaw = coordinates
    message = PoseWithCovarianceStamped()
    message.header.frame_id = map_frame
    message.header.stamp = stamp
    message.pose.pose.position.x = x
    message.pose.pose.position.y = y
    message.pose.pose.orientation.z = math.sin(yaw / 2.0)
    message.pose.pose.orientation.w = math.cos(yaw / 2.0)
    message.pose.covariance[0] = message.pose.covariance[7] = xy_variance
    message.pose.covariance[35] = yaw_variance
    return message


def heading(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def print_localized(transform):
    pose = transform.transform
    print(f"TEACH_LOCALIZED x={pose.translation.x:.4f} "
          f"y={pose.translation.y:.4f} yaw={heading(pose.rotation):.4f}", flush=True)


def localize_from_walls(node, buffer, publisher, read_amcl, map_frame, odom_frame, target):
    update = node.create_client(Empty, "/request_nomotion_update")
    counters = Counter()
    sent_at = sent_wall = None
    update_future = None
    deadline = time.monotonic() + 22.0
    next_update = request_at = 0.0
    last_pose_detail = ""

    def report_counters():
        return " ".join(f"{name}={count}" for name, count in sorted(counters.items()))

    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.10)
        now = node.get_clock().now()
        wall_time = time.monotonic()
        if sent_at is None:
            if not publisher.get_subscription_count():
                counters["no_initialpose_subscriber"] += 1
                continue
            try:
                odom = buffer.lookup_transform(odom_frame, "base_link", rclpy.time.Time())
            except TransformException:
                counters["missing_odom_tf"] += 1
                continue
            stamp = rclpy.time.Time.from_msg(odom.header.stamp)
            odom_age = (now - stamp).nanoseconds
            if stamp.nanoseconds == 0 or not 0 <= odom_age <= 250_000_000:
                counters["stale_odom_tf"] += 1
                continue
            initial = seed_message(odom.header.stamp, map_frame, target, 0.0004, 0.0025)
            sent_at = node.get_clock().now()
            sent_wall = time.monotonic()
            publisher.publish(initial)
            counters["seed_published"] += 1
            next_update = sent_wall + 0.25
            print(f"WALL_SEED_PUBLISHED odom_stamp_ns={stamp.nanoseconds} "
                  f"send_ros_stamp_ns={sent_at.nanoseconds} odom_age_ms={odom_age / 1e6:.1f}", flush=True)
            continue

        if update_future is not None:
            if update_future.done():
                if update_future.exception() is None:
                    counters["nomotion_acknowledged"] += 1
                else:
                    counters["nomotion_failed"] += 1
                update_future = None
            elif wall_time - request_at >= 1.5:
                update_future.cancel()
                update_future = None
                counters["nomotion_timed_out"] += 1

        if update_future is None and wall_time >= next_update and counters["nomotion_requested"] < 12:
            next_update = wall_time + 1.2
            if update.service_is_ready():
                update_future = update.call_async(Empty.Request())
                request_at = wall_time
                counters["nomotion_requested"] += 1
            else:
                counters["nomotion_service_unavailable"] += 1

        amcl, received_at = read_amcl()
        if amcl is None:
            counters["missing_amcl_pose"] += 1
            continue
        amcl_at = rclpy.time.Time.from_msg(amcl.header.stamp)
        if received_at <= sent_wall or amcl_at <= sent_at:
            counters["amcl_at_or_before_seed_send"] += 1
            continue
        if amcl.header.frame_id != map_frame:
            counters["amcl_frame_mismatch"] += 1
            continue
        if not 0 <= (now - amcl_at).nanoseconds <= 1_000_000_000:
            counters["stale_amcl_pose"] += 1
            continue
        try:
            fixed = buffer.lookup_transform(map_frame, "base_link", rclpy.time.Time())
        except TransformException:
            counters["missing_map_tf"] += 1
            continue
        fixed_at = rclpy.time.Time.from_msg(fixed.header.stamp)
        if fixed_at <= sent_at:
            counters["map_tf_at_or_before_seed_send"] += 1
            continue
        if not 0 <= (now - fixed_at).nanoseconds <= 750_000_000:
            counters["stale_map_tf"] += 1
            continue

        covariance = amcl.pose.covariance
        if any(not 0.0 <= covariance[index] <= limit * limit
               for index, limit in ((0, .03), (7, .03), (35, .08))):
            counters["amcl_covariance"] += 1
            last_pose_detail = f"var={covariance[0]:.5f},{covariance[7]:.5f},{covariance[35]:.5f}"
            continue
        pose = fixed.transform
        measured = amcl.pose.pose
        map_heading = heading(pose.rotation)
        amcl_heading = heading(measured.orientation)
        seed_xy = math.hypot(pose.translation.x - target[0], pose.translation.y - target[1])
        seed_yaw = abs(math.remainder(map_heading - target[2], math.tau))
        amcl_xy = math.hypot(measured.position.x - pose.translation.x, measured.position.y - pose.translation.y)
        amcl_yaw = abs(math.remainder(amcl_heading - map_heading, math.tau))
        if not (seed_xy <= .065 and seed_yaw <= .075 and amcl_xy <= .035 and amcl_yaw <= .075):
            counters["seed_or_amcl_tf_disagreement"] += 1
            last_pose_detail = f"seed_xy={seed_xy:.4f} seed_yaw={seed_yaw:.4f} amcl_xy={amcl_xy:.4f} amcl_yaw={amcl_yaw:.4f}"
            continue
        print(f"WALL_SEED_VERIFIED {report_counters()}", flush=True)
        print_localized(fixed)
        return
    raise RuntimeError(f"No fresh AMCL pose and map-to-base_link transform after wall seed ({report_counters()}) {last_pose_detail}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mission_config", type=Path)
    parser.add_argument("--verify-only", action="store_true")
    parser.add_argument("--coarse-start", action="store_true")
    parser.add_argument("--wall-seed", action="store_true")
    args = parser.parse_args()
    if args.wall_seed and (args.verify_only or args.coarse_start):
        parser.error("--wall-seed requires a measured initial pose")

    params = yaml.safe_load(args.mission_config.read_text(encoding="utf-8"))[
        "mission_control"]["ros__parameters"]
    map_frame = params.get("map_frame", "map")
    odom_frame = params.get("odom_frame", "odom")
    x, y, yaw = map(float, params["start_pose"])
    if not all(math.isfinite(value) for value in (x, y, yaw)):
        raise ValueError("Mission START pose must contain finite values")

    rclpy.init()
    node = rclpy.create_node("waypoint_teach_localization")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    amcl_pose = None
    amcl_received_at = None

    def observe_pose(message):
        nonlocal amcl_pose, amcl_received_at
        amcl_pose = message
        amcl_received_at = time.monotonic()

    publisher = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    subscription = node.create_subscription(
        PoseWithCovarianceStamped, "/amcl_pose", observe_pose, 10
    )
    deadline = time.monotonic() + 22.0
    next_publish = 0.0
    published = False
    try:
        if args.wall_seed:
            localize_from_walls(node, buffer, publisher, lambda: (amcl_pose, amcl_received_at),
                                map_frame, odom_frame, (x, y, yaw))
            return
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.15)
            now = node.get_clock().now()
            if (not args.verify_only and (not published or amcl_pose is None)
                    and publisher.get_subscription_count()
                    and time.monotonic() >= next_publish):
                publisher.publish(seed_message(now.to_msg(), map_frame, (x, y, yaw),
                                               0.0144 if args.coarse_start else 0.0025,
                                               0.0305 if args.coarse_start else 0.01))
                next_publish = time.monotonic() + 2.0
                published = True
            if amcl_pose is None or (not args.verify_only and not published):
                continue
            try:
                tf = buffer.lookup_transform(map_frame, "base_link", rclpy.time.Time())
            except TransformException:
                continue
            tf_at = rclpy.time.Time.from_msg(tf.header.stamp)
            amcl_at = rclpy.time.Time.from_msg(amcl_pose.header.stamp)
            if not (0 <= (now - tf_at).nanoseconds <= 750_000_000
                    and 0 <= (now - amcl_at).nanoseconds <= 1_000_000_000):
                continue
            print_localized(tf)
            return
        raise RuntimeError("No fresh AMCL pose and map-to-base_link transform")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
