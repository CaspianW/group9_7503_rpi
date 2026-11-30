#!/usr/bin/env python3
"""Correct a nearby BlueRoute START placement through the motion supervisor."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import signal
import sys
import time

import yaml


START_DISTANCE = 0.18
START_YAW = math.radians(15.0)
POSITION_TOLERANCE = 0.015
YAW_TOLERANCE = math.radians(2.0)
BLUE_ROUTE_POSITION_TOLERANCE = 0.025
BLUE_ROUTE_YAW_TOLERANCE = 0.045
MAX_TRANSLATION = 0.08
MAX_ROTATION = 0.25


def heading_error(target, current):
    return math.atan2(math.sin(target - current), math.cos(target - current))


def pose_error(target, current):
    return math.dist(target[:2], current[:2]), abs(heading_error(target[2], current[2]))


def correction_twist(target, current):
    dx, dy = target[0] - current[0], target[1] - current[1]
    distance = math.hypot(dx, dy)
    forward = left = rotation = 0.0
    if distance > POSITION_TOLERANCE:
        scale = min(MAX_TRANSLATION, max(0.025, 1.1 * distance)) / distance
        c, s = math.cos(current[2]), math.sin(current[2])
        forward, left = scale * (c * dx + s * dy), scale * (-s * dx + c * dy)
    yaw = heading_error(target[2], current[2])
    if abs(yaw) > YAW_TOLERANCE:
        rotation = math.copysign(min(MAX_ROTATION, max(0.05, 1.2 * abs(yaw))), yaw)
    return forward, left, rotation


def transform_pose(stamped):
    point, q = stamped.transform.translation, stamped.transform.rotation
    return point.x, point.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def carry_wall_pose(wall_pose, scan_pose, current_pose):
    """Apply recent TF motion to the independent pose at the scan timestamp."""
    correction = heading_error(wall_pose[2], scan_pose[2])
    c, s = math.cos(correction), math.sin(correction)
    dx, dy = current_pose[0] - scan_pose[0], current_pose[1] - scan_pose[1]
    return wall_pose[0] + c * dx - s * dy, wall_pose[1] + s * dx + c * dy, heading_error(current_pose[2] + correction, 0.0)


def fixed_route_grid(route_path, map_yaml, static_map, target):
    from blue_test_config import MAP_IMAGE_SHA256, MAP_YAML_SHA256
    from jar_mission_control.blue_fixed_route import load_blue_fixed_route, point_near_rectangle, same_pose

    image = map_yaml.parent / yaml.safe_load(map_yaml.read_text(encoding="utf-8"))["image"]
    if any(sha256(path.read_bytes()).hexdigest() != expected for path, expected in (
        (map_yaml, MAP_YAML_SHA256), (image, MAP_IMAGE_SHA256),
    )):
        raise ValueError("BlueRoute 地图与复标所用的地图不匹配")
    route = load_blue_fixed_route(route_path)
    if route.get("map_blocked_phases") != [] or not same_pose(route["start_nominal"], target):
        raise ValueError("BlueRoute 固定路线未通过栅格检查，或 START 与目标不一致")
    data, width, height, resolution, origin = static_map
    half = route["assumptions"]["physical_rack_half_extents_m"]
    inflation = route["assumptions"]["margin_m"] + resolution / math.sqrt(2.0)
    racks = route["initial_racks"].values()
    grid = list(data)
    for row in range(height):
        for col in range(width):
            point = (origin[0] + (col + 0.5) * resolution, origin[1] + (row + 0.5) * resolution)
            if any(point_near_rectangle(point, rack, half, inflation) for rack in racks):
                grid[row * width + col] = 100
    return (grid, width, height, resolution, origin), tuple(route["assumptions"]["chassis_bounds_base_link_m"])


def align_start(map_yaml, map_frame, target, *, fixed_route=None, validate_only=False):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rcl_interfaces.msg import ParameterType
    from rclpy.node import Node
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Empty
    from tf2_ros import Buffer, TransformException, TransformListener

    from blue_start_check_fit import verify_start_frame
    from blue_start_geometry import blue_start_sweep_clear, occupancy_map, validate_blue_start_pose
    from jar_navigation.safety import grid_collision

    static_map = occupancy_map(map_yaml)
    expected_grid, expected_width, expected_height, expected_resolution, expected_origin = static_map
    known_map, chassis_bounds = fixed_route_grid(fixed_route, map_yaml, static_map, target) if fixed_route else (None, None)

    class StartAligner(Node):
        def __init__(self):
            super().__init__("blue_start_aligner")
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.odom = self.amcl = self.scan = self.base = self.motion = None
            self.base_at = self.motion_at = self.update_at = -math.inf
            self.update_request = None
            self.wall_cache = None
            self.owner_taken = False
            self.stopped = False
            self.unsafe = None
            self.map_info = None
            self.velocity = self.owner = self.known_publisher = None
            self.refresh = self.create_client(Empty, "/request_nomotion_update")
            self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl, 10)
            self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(LaserScan, "/scan" if known_map else "/scan_filtered",
                                     self.on_scan, qos_profile_sensor_data)
            self.create_subscription(String, "/v8_status", self.on_base, 10)
            self.create_subscription(String, "/motion_status", self.on_motion, 10)
            self.create_subscription(Bool, "/emergency_stop", self.on_estop, 10)
            self.create_subscription(Bool, "/payload_loaded", self.on_payload, 10)

        def on_odom(self, message):
            self.odom = message

        def on_amcl(self, message):
            self.amcl = message

        def on_scan(self, message):
            self.scan = message

        def on_map(self, message):
            info = message.info
            q = info.origin.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            agrees = (message.header.frame_id == map_frame
                      and (info.width, info.height) == (expected_width, expected_height)
                      and abs(info.resolution - expected_resolution) <= 1e-6
                      and math.dist((info.origin.position.x, info.origin.position.y), expected_origin[:2]) <= 1e-6
                      and abs(heading_error(yaw, expected_origin[2])) <= 1e-6
                      and list(message.data) == expected_grid)
            self.map_info = info if agrees else None
            if not agrees:
                self.unsafe = "正在使用的 ROS 地图和 BlueRoute 地图不一致"

        def on_base(self, message):
            try:
                status = json.loads(message.data)
            except (TypeError, ValueError):
                return
            if isinstance(status, dict):
                self.base, self.base_at = status, time.monotonic()
                if status.get("motor_fault_latched") or status.get("motor_fault") or status.get("lift_fault"):
                    self.unsafe = "底盘电机或升降机构报告故障"

        def on_motion(self, message):
            self.motion, self.motion_at = message.data, time.monotonic()

        def on_estop(self, message):
            if message.data:
                self.unsafe = "急停已触发"

        def on_payload(self, message):
            if message.data:
                self.unsafe = "底盘正在载货"

        def spin(self, timeout=0.025):
            if self.stopped or not rclpy.ok():
                raise KeyboardInterrupt
            rclpy.spin_once(self, timeout_sec=timeout)
            if self.stopped or not rclpy.ok():
                raise KeyboardInterrupt
            if self.unsafe:
                raise RuntimeError(self.unsafe)

        def age(self, stamp):
            stamp_ns = Time.from_msg(stamp).nanoseconds
            return (self.get_clock().now().nanoseconds - stamp_ns) / 1e9 if stamp_ns else math.inf

        def keep_amcl_fresh(self):
            now = time.monotonic()
            if self.amcl is not None and self.age(self.amcl.header.stamp) < 0.35:
                return
            if now - self.update_at < 0.5 or (self.update_request is not None and not self.update_request.done()):
                return
            if self.refresh.service_is_ready():
                self.update_at = now
                self.update_request = self.refresh.call_async(Empty.Request())

        def current_pose(self, settling=False):
            now = time.monotonic()
            if self.map_info is None or self.base is None or now - self.base_at > 0.5 or now - self.motion_at > 0.4:
                return None
            if not self.base.get("drive_ready"):
                raise RuntimeError("底盘尚未就绪")
            if self.odom is None or not 0.0 <= self.age(self.odom.header.stamp) <= 0.25:
                return None
            if self.scan is None or not 0.0 <= self.age(self.scan.header.stamp) <= 0.25:
                return None
            if self.amcl is None:
                return None
            amcl_age = self.age(self.amcl.header.stamp)
            if not 0.0 <= amcl_age <= 0.90:
                return None
            if self.amcl.header.frame_id != map_frame:
                raise RuntimeError("AMCL 坐标系与 BlueRoute 地图不一致")
            cov = self.amcl.pose.covariance
            if not all(0.0 <= cov[index] <= limit * limit for index, limit in ((0, 0.03), (7, 0.03), (35, 0.08))):
                if settling:
                    return None
                raise RuntimeError("AMCL 定位协方差未通过检查")
            try:
                stamped = self.tf.lookup_transform(map_frame, "base_link", Time())
            except TransformException:
                return None
            if not 0.0 <= self.age(stamped.header.stamp) <= 0.35:
                return None
            pose = transform_pose(stamped)
            if not all(map(math.isfinite, pose)):
                raise RuntimeError("底盘定位包含无效数值")
            amcl_data = self.amcl.pose.pose
            q = amcl_data.orientation
            heading = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            amcl_position = (amcl_data.position.x, amcl_data.position.y, heading)
            xy_delta, yaw_delta = pose_error(pose, amcl_position)
            if not (xy_delta <= 0.04 + MAX_TRANSLATION * amcl_age and yaw_delta <= 0.08 + MAX_ROTATION * amcl_age):
                if settling:
                    return None
                raise RuntimeError("AMCL 最近的位姿与 map → base_link TF 不一致")
            return pose

        def stationary(self):
            v = self.odom.twist.twist
            return math.hypot(v.linear.x, v.linear.y) <= 0.01 and abs(v.angular.z) <= 0.03

        def verify_walls(self, pose):
            scan = self.scan
            stamp = Time.from_msg(scan.header.stamp)
            if self.wall_cache is None or self.wall_cache[0] != stamp:
                try:
                    mount = self.tf.lookup_transform("base_link", scan.header.frame_id, Time())
                    scan_base = self.tf.lookup_transform(map_frame, "base_link", stamp)
                except TransformException:
                    # The scan and its corresponding odometry TF can arrive in either order.
                    return None
                if Time.from_msg(mount.header.stamp).nanoseconds != 0:
                    raise RuntimeError("雷达到车体的变换不是静态外参")
                scan_pose = transform_pose(scan_base)
                laser_pose = transform_pose(mount)
                try:
                    measured = verify_start_frame(scan, laser_pose, scan_pose, target)
                except ValueError:
                    measured = validate_blue_start_pose(map_yaml, scan_pose, scan, laser_pose)
                if not all(self.sweep_clear(estimate, (0.0, 0.0, 0.0))
                           for estimate in (scan_pose, measured)):
                    raise RuntimeError("雷达或 AMCL 位姿下的车体与 BlueRoute 地图边界相交")
                self.wall_cache = stamp, scan_pose, measured
            _, scan_pose, measured = self.wall_cache
            xy, yaw = pose_error(pose, scan_pose)
            if not (xy <= 0.035 and yaw <= math.radians(5.0)):
                raise RuntimeError("实时位姿和雷达扫描时刻的位姿不一致")
            return carry_wall_pose(measured, scan_pose, pose)

        def verify_exclusive(self):
            if "mission_control" in self.get_node_names():
                raise RuntimeError("自动任务仍在运行，无法进行 START 对位")
            own = int(self.velocity is not None)
            manual = 0 if known_map else own
            if any(self.count_publishers(topic) != manual for topic in ("/cmd_vel_teleop", "/teleop_active")):
                raise RuntimeError("请先退出其他遥控程序，再运行 START 对位")
            if known_map and any(self.count_publishers(topic) != own for topic in (
                "/cmd_vel_dock", "/motion_source", "/known_obstacle_map",
            )):
                raise RuntimeError("发现其他固定地图或对位指令发布者")
            if known_map:
                outputs = self.get_publishers_info_by_topic("/cmd_vel")
                if len(outputs) != 1 or outputs[0].node_name != "motion_supervisor":
                    raise RuntimeError("底盘速度输出未由唯一的运动监督器发布")

        def enable_control(self):
            if known_map:
                self.velocity = self.create_publisher(Twist, "/cmd_vel_dock", 1)
                self.owner = self.create_publisher(String, "/motion_source", 10)
                self.known_publisher = self.create_publisher(
                    OccupancyGrid, "/known_obstacle_map",
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                )
            else:
                self.velocity = self.create_publisher(Twist, "/cmd_vel_teleop", 1)
                self.owner = self.create_publisher(Bool, "/teleop_active", 1)
            self.owner_taken = True

        def control_connected(self):
            publishers = [self.velocity, self.owner]
            if known_map:
                publishers.append(self.known_publisher)
            return all(pub.get_subscription_count() > 0 for pub in publishers)

        def sweep_clear(self, pose, speeds):
            if known_map:
                return not grid_collision(*known_map, pose, *speeds, chassis_bounds=chassis_bounds)
            return blue_start_sweep_clear(map_yaml, pose, speeds)

        def publish(self, speeds):
            if known_map:
                grid = OccupancyGrid()
                grid.header.frame_id = map_frame
                grid.header.stamp = self.get_clock().now().to_msg()
                grid.info = self.map_info
                grid.data = known_map[0]
                self.known_publisher.publish(grid)
                self.owner.publish(String(data="dock"))
            else:
                self.owner.publish(Bool(data=True))
            command = Twist()
            command.linear.x, command.linear.y, command.angular.z = speeds
            self.velocity.publish(command)

        def release(self):
            if self.owner_taken and rclpy.ok():
                for _ in range(3):
                    self.velocity.publish(Twist())
                    self.owner.publish(String(data="stop") if known_map else Bool(data=False))
                    rclpy.spin_once(self, timeout_sec=0.03)

    pending_stop = False

    def stop_requested(_signum, _frame):
        nonlocal pending_stop
        pending_stop = True
        if node is not None:
            node.stopped = True

    node = None
    old_handlers = {sig: signal.signal(sig, stop_requested) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = StartAligner()
        node.stopped = pending_stop
        supervisor = AsyncParameterClient(node, "/motion_supervisor")
        if not supervisor.wait_for_services(timeout_sec=3.0):
            raise RuntimeError("无法连接运动监督器")
        guards = ["teleop_no_obstacle_check"]
        if known_map:
            guards.extend(("known_obstacles_only", "chassis_bounds_json"))
        protection = supervisor.get_parameters(guards)
        deadline = time.monotonic() + 5.0
        initial = None
        stationary_since = stationary_pose = stationary_stamp = None
        while time.monotonic() < deadline:
            node.spin()
            node.keep_amcl_fresh()
            initial_amcl = node.current_pose(settling=True)
            if not (protection.done() and initial_amcl is not None and node.stationary()):
                stationary_since = None
                continue
            initial = node.verify_walls(initial_amcl)
            if initial is None:
                stationary_since = None
                continue
            if not (known_map or validate_only):
                break
            now = time.monotonic()
            stationary_delta = pose_error(initial, stationary_pose) if stationary_since is not None else None
            if stationary_delta is None or stationary_delta[0] > 0.012 or stationary_delta[1] > 0.025:
                stationary_since, stationary_pose, stationary_stamp = now, initial, node.wall_cache[0]
            elif now - stationary_since >= 0.4 and node.wall_cache[0] != stationary_stamp:
                break
        else:
            raise RuntimeError("未收到新鲜且静止的定位、里程计、雷达和底盘反馈")

        result = protection.result()
        expected_guards = (False, True) if known_map else (False,)
        if not result or len(result.values) != len(guards) or any(
            value.type != ParameterType.PARAMETER_BOOL or value.bool_value is not expected
            for value, expected in zip(result.values, expected_guards)
        ):
            raise RuntimeError("运动监督器的避障参数和对位模式不一致")
        if known_map and (result.values[-1].type != ParameterType.PARAMETER_STRING
                          or json.loads(result.values[-1].string_value) != list(chassis_bounds)):
            raise RuntimeError("运动监督器没有加载已核验的实测车身尺寸")
        node.verify_exclusive()
        distance, heading = pose_error(target, initial)
        if distance > START_DISTANCE or heading > START_YAW:
            raise RuntimeError(f"请把车先摆到 START 的 18 cm / 15° 内，当前偏差 {distance:.3f} m / {math.degrees(heading):.1f}°")
        if known_map and not all(node.sweep_clear(pose, (0.0, 0.0, 0.0)) for pose in (initial, initial_amcl, target)):
            raise RuntimeError("START 车位与已知货架或地图边界相交")
        if validate_only:
            return initial
        node.enable_control()
        begun = time.monotonic()
        best = distance + 0.20 * heading
        progress_at = last_wall_fix = next_command = begun
        ready_since = stable_since = stable_stamp = None
        previous_pose = initial
        while time.monotonic() - begun < 16.0:
            node.spin()
            now = time.monotonic()
            if now < next_command:
                continue
            next_command = now + 0.05
            node.keep_amcl_fresh()
            amcl_pose = node.current_pose()
            if amcl_pose is None:
                raise RuntimeError("对位中定位、雷达、里程计或底盘反馈过期")
            pose = node.verify_walls(amcl_pose)
            if pose is None:
                stable_since = None
                node.publish((0.0, 0.0, 0.0))
                if now - last_wall_fix > 0.35:
                    raise RuntimeError("缺少雷达外参或扫描时刻的定位")
                continue
            last_wall_fix = now
            node.verify_exclusive()
            if math.dist(pose[:2], initial[:2]) > 0.22 or pose_error(initial, pose)[1] > math.radians(18.0):
                raise RuntimeError("对位移动超出许可范围")
            step_distance, step_angle = pose_error(previous_pose, pose)
            if step_distance > 0.045 or step_angle > math.radians(5.0):
                raise RuntimeError("对位中定位出现跳变")
            previous_pose = pose

            if ready_since is None:
                node.publish((0.0, 0.0, 0.0))
                if node.motion == "ready" and node.motion_at >= begun and now - begun >= 0.15 and node.control_connected():
                    ready_since = now
                elif node.motion not in ("ready", "stopped", "command_timeout") or now - begun >= 1.0:
                    raise RuntimeError(f"运动监督器未就绪 {node.motion}")
                continue
            if node.motion != "ready":
                raise RuntimeError(f"运动监督器已停止对位 {node.motion}")
            distance, heading = pose_error(target, pose)
            within = distance <= POSITION_TOLERANCE and heading <= YAW_TOLERANCE
            if within and node.stationary():
                if stable_since is None:
                    stable_since = now
                    stable_stamp = node.wall_cache[0]
                elif now - stable_since >= 0.4 and node.wall_cache[0] != stable_stamp:
                    confirmed = node.verify_walls(amcl_pose)
                    final_distance, final_heading = pose_error(target, confirmed)
                    if final_distance <= POSITION_TOLERANCE and final_heading <= YAW_TOLERANCE:
                        map_distance, map_heading = pose_error(target, amcl_pose)
                        if map_distance > BLUE_ROUTE_POSITION_TOLERANCE or map_heading > BLUE_ROUTE_YAW_TOLERANCE:
                            raise RuntimeError(
                                f"雷达测量已到位，AMCL 尚未通过蓝线路 START 核验 "
                                f"{map_distance:.3f} m / {math.degrees(map_heading):.1f}°"
                            )
                        return confirmed
            else:
                stable_since = None
            progress = distance + 0.20 * heading
            if best - progress >= 0.003:
                best, progress_at = progress, now
            if not within and now - progress_at > 2.8:
                raise RuntimeError("START 对位未取得进展")
            speeds = correction_twist(target, pose)
            if any(speeds) and not all(node.sweep_clear(estimate, speeds) for estimate in (pose, amcl_pose)):
                raise RuntimeError("固定地图上的 START 对位通道有障碍")
            node.publish(speeds)
        raise RuntimeError("START 对位超过 16 秒")
    finally:
        try:
            if node is not None:
                try:
                    node.release()
                finally:
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()
            for sig, handler in old_handlers.items():
                signal.signal(sig, handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seed_yaml", type=Path)
    parser.add_argument("map_yaml", type=Path)
    parser.add_argument("--fixed-route", type=Path, metavar="PROFILE")
    parser.add_argument("--validate-only", action="store_true")
    args = parser.parse_args()
    try:
        params = yaml.safe_load(args.seed_yaml.read_text(encoding="utf-8"))["mission_control"]["ros__parameters"]
        target = tuple(float(value) for value in params["start_pose"])
        if len(target) != 3 or not all(map(math.isfinite, target)):
            raise ValueError("START 位姿须包含有效的 x、y、yaw")
        x, y, yaw = align_start(args.map_yaml.resolve(), params.get("map_frame", "map"), target,
                                fixed_route=args.fixed_route, validate_only=args.validate_only)
    except KeyboardInterrupt:
        print("[对位中止] 已请求停车", file=sys.stderr)
        return 130
    except (RuntimeError, OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        print(f"[对位未完成] {exc}", file=sys.stderr)
        return 1
    if args.validate_only:
        distance, heading = pose_error(target, (x, y, yaw))
        print(f"[静止验证通过] START x={x:.3f} m, y={y:.3f} m, yaw={math.degrees(yaw):.1f}°；"
              f"起点偏差 {distance:.3f} m / {math.degrees(heading):.1f}°，未发送运动指令")
    else:
        print(f"[对位完成] START x={x:.3f} m, y={y:.3f} m, yaw={math.degrees(yaw):.1f}°")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
