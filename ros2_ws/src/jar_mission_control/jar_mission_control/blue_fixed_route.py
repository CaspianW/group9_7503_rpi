"""Opt-in BlueRoute execution using the existing v8 motion supervisor."""

import json
import math
from pathlib import Path
import re
import time


ORDER = "ABCD"
PHASES = ("approach_scan", "scan_to_gate", "insert", "carry", "place", "withdraw", "clear")
FIELD = (3.02, 2.0)
END_REGION = (0., .30, .80, 1.70)
MIN_MARGIN = .025
MEASURED_CHASSIS = (-.140, .170, -.130, .130)


def wrap(value):
    return math.remainder(value, math.tau)


def vector(value, size):
    return isinstance(value, (list, tuple)) and len(value) == size and all(
        type(item) in (int, float) and math.isfinite(item) for item in value)


def route_require(condition, message):
    if not condition:
        raise ValueError("BlueRoute: " + message)


def same_pose(a, b):
    return math.dist(a[:2], b[:2]) <= 1e-6 and abs(wrap(a[2] - b[2])) <= 1e-6


def footprint_bounds(boxes, heading, margin):
    """Map-axis limits of base-relative box corners over an allowed yaw interval."""
    corners = [(x, y) for lo_x, hi_x, lo_y, hi_y in boxes
               for x in (lo_x, hi_x) for y in (lo_y, hi_y)]
    if heading is None:
        radius = max(math.hypot(x, y) for x, y in corners) + margin
        return -radius, radius, -radius, radius
    reference = heading["reference_yaw_rad"]
    low = reference + heading["min_offset_rad"]
    high = reference + heading["max_offset_rad"]
    limits = []
    for axis in (0, 1):
        values = []
        for x, y in corners:
            radius = math.hypot(x, y)
            peak = math.atan2(-y, x) if axis == 0 else math.atan2(x, y)
            values.extend(radius * math.cos(angle - peak) for angle in (low, high))
            for angle, value in ((peak, radius), (peak + math.pi, -radius)):
                if angle + math.ceil((low - angle) / math.tau) * math.tau <= high:
                    values.append(value)
        limits.extend((min(values) - margin, max(values) + margin))
    return limits


def load_blue_fixed_route(path):
    """Validate route structure and ordered stage occupancy without starting ROS."""
    try:
        model = json.loads(Path(path).expanduser().read_text(encoding="utf-8"))
        assumptions = model["assumptions"]
        route_require(model["field_order"] == ["START", *ORDER, "END"]
                      and not model["geometry_blockers"], "route order or geometry report")
        route_require(type(assumptions["margin_m"]) in (int, float)
                      and math.isfinite(assumptions["margin_m"])
                      and assumptions["margin_m"] >= MIN_MARGIN, "25 mm clearance required")
        chassis = assumptions["chassis_bounds_base_link_m"]
        route_require(vector(chassis, 4) and all(abs(a - b) <= 1e-6 for a, b in zip(chassis, MEASURED_CHASSIS)),
                      "measured 31 by 26 cm asymmetric chassis required")
        for key, minimum in (("loaded_half_extents_before_margin_m", (.152, .205)),
                             ("physical_rack_half_extents_m", (.091, .196))):
            values = assumptions[key]
            route_require(vector(values, 2) and all(v >= m for v, m in zip(values, minimum)), key)
        hx, hy = assumptions["loaded_half_extents_before_margin_m"]
        cargo = (-hx, hx, -hy, hy)
        route_require(vector(assumptions["leg_geometry_m"], 3)
                      and min(assumptions["leg_geometry_m"]) > 0., "rack leg geometry")
        leg_x, leg_y, leg_radius = assumptions["leg_geometry_m"]
        route_require(all(half + 1e-6 >= span + leg_radius for half, span in
                          zip(assumptions["physical_rack_half_extents_m"], (leg_x, leg_y))),
                      "rack enclosure must cover the measured legs")
        offset = assumptions["platform_offset_forward_m"]
        route_require(type(offset) in (int, float) and math.isfinite(offset)
                      and abs(offset - .042848375) <= .001, "platform offset")
        phase_names = [f"{rack}.{phase}" for rack in ORDER for phase in PHASES] + ["END.approach"]
        phases = model["phases"]
        route_require([phase["id"] for phase in phases] == phase_names, "required 29 phases")
        occupied = phases[0]["occupied"].copy()
        route_require(set(occupied) == set(ORDER) and all(vector(p, 3) for p in occupied.values()),
                      "initial rack positions")
        model["initial_racks"] = occupied.copy()
        previous = model["start_nominal"]
        route_require(vector(previous, 3) and vector(model["end_measured"], 3), "START or END pose")
        for phase in phases:
            name, kind = phase["id"].split(".")
            if kind == "carry":
                del occupied[name]
            elif kind == "withdraw":
                landed = model["stations"][name]["landed_rack"]
                route_require(vector(landed, 3), f"{name} landed pose")
                occupied[name] = landed
            route_require(phase["occupied"] == occupied, f"{phase['id']} rack state")
            start, end = phase["start_pose"], phase["end_pose"]
            points = phase["candidate_polyline_xy"]
            route_require(vector(start, 3) and vector(end, 3) and same_pose(previous, start)
                          and isinstance(points, list) and len(points) >= 2
                          and all(vector(p, 2) and 0. <= p[0] <= FIELD[0]
                                  and 0. <= p[1] <= FIELD[1] for p in points)
                          and math.dist(start[:2], points[0]) <= 1e-6
                          and math.dist(end[:2], points[-1]) <= 1e-6
                          and not phase["blockers"], f"{phase['id']} invalid path")
            route_require(phase["loaded"] is (kind in ("carry", "place"))
                          and phase["fixed_heading"] is (kind in ("insert", "place", "withdraw", "clear")),
                          f"{phase['id']} movement mode")
            constraint = phase["heading_constraint"]
            route_require(not phase["fixed_heading"] or constraint is not None,
                          f"{phase['id']} heading constraint")
            if constraint is not None:
                ref, lo, hi = (constraint[key] for key in
                               ("reference_yaw_rad", "min_offset_rad", "max_offset_rad"))
                route_require(vector((ref, lo, hi), 3) and -.25 <= lo <= hi <= .25
                              and all(lo - 1e-6 <= wrap(p[2] - ref) <= hi + 1e-6 for p in (start, end)),
                              f"{phase['id']} heading bounds")
            envelope = phase["planning_bounds_map_xy_m"]
            core = (chassis, cargo) if phase["loaded"] else (chassis,)
            needed = footprint_bounds(core, constraint, assumptions["margin_m"])
            route_require(vector(envelope, 4) and all(
                sign * (have - required) >= -1e-6 for sign, have, required in
                zip((-1, 1, -1, 1), envelope, needed)), f"{phase['id']} invalid clearance envelope")
            if phase["fixed_heading"]:
                direction = -1 if kind in ("withdraw", "clear") else 1
                c, s = math.cos(start[2]), math.sin(start[2])
                dx, dy = end[0] - start[0], end[1] - start[1]
                route_require(len(points) == 2 and direction * (c * dx + s * dy) > 0.
                              and abs(-s * dx + c * dy) < .002 and abs(wrap(end[2] - start[2])) < .005,
                              f"{phase['id']} not an aligned signed movement")
            previous = end
        route_require(same_pose(previous, model["end_measured"]), "END scanning pose")
        return model
    except (KeyError, TypeError, AttributeError, IndexError) as error:
        raise ValueError("BlueRoute: invalid candidate structure") from error


def validate_blue_route_start(node, model, mission_error):
    """Enforce the measured START before permitting the QR gate to open."""
    start = model["start_nominal"]
    supplied = node.p["start_pose"]
    if not vector(supplied, 3) or not same_pose(supplied, start):
        raise mission_error("BlueRoute: configured START mismatch")
    pose = node.pose()
    if (math.dist(pose[:2], start[:2]) > .025
            or abs(wrap(pose[2] - start[2])) > .045):
        raise mission_error("BlueRoute: START must be within 25 mm and 0.045 rad of the west-facing mark")


def projected_pose(pose, velocity, duration):
    x, y, yaw = pose
    vx, vy, omega = velocity
    half_angle = omega * duration / 2
    distance = duration * (math.sin(half_angle) / half_angle if abs(half_angle) > 1e-9 else 1.)
    c, s = math.cos(yaw + half_angle), math.sin(yaw + half_angle)
    return x + distance * (c * vx - s * vy), y + distance * (s * vx + c * vy), yaw + 2 * half_angle


def map_halves(half, yaw):
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    return half[0] * c + half[1] * s, half[0] * s + half[1] * c


def rectangles_touch(pose, half, other, other_half):
    for angle in (pose[2], pose[2] + math.pi / 2, other[2], other[2] + math.pi / 2):
        distance = abs((other[0] - pose[0]) * math.cos(angle) + (other[1] - pose[1]) * math.sin(angle))
        if distance > map_halves(half, pose[2] - angle)[0] + map_halves(other_half, other[2] - angle)[0]:
            return False
    return True


def local_point(point, pose):
    dx, dy = point[0] - pose[0], point[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy


def offset_pose(pose, relative):
    x, y, yaw = pose
    dx, dy, heading = relative
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * dx - s * dy, y + s * dx + c * dy, wrap(yaw + heading)


def point_near_rectangle(point, pose, half, radius=0.):
    x, y = local_point(point, pose)
    return math.hypot(max(abs(x) - half[0], 0.), max(abs(y) - half[1], 0.)) <= radius


def rack_legs(pose, dimensions):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx in (-dimensions[0], dimensions[0]) for dy in (-dimensions[1], dimensions[1])]


def within_region(pose, half, region):
    x, y, yaw = pose
    hx, hy = map_halves(half, yaw)
    return (region[0] < x - hx and x + hx < region[2]
            and region[1] < y - hy and y + hy < region[3])


def edge_distance(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    norm_sq = dx * dx + dy * dy
    t = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / norm_sq if norm_sq else 0.
    t = max(0., min(1., t))
    return math.hypot(point[0] - a[0] - t * dx, point[1] - a[1] - t * dy)


class BlueExecution:
    def __init__(self, node, model, fail):
        from geometry_msgs.msg import Twist

        self.node, self.model, self.fail = node, model, fail
        self.Twist = Twist
        spec = model["assumptions"]
        self.margin = spec["margin_m"]
        self.leg_geometry = spec["leg_geometry_m"]
        self.rack_half = spec["physical_rack_half_extents_m"]
        self.offset = spec["platform_offset_forward_m"]
        lo_x, hi_x, lo_y, hi_y = spec["chassis_bounds_base_link_m"]
        self.chassis = (((lo_x + hi_x) / 2., (lo_y + hi_y) / 2., 0.),
                        ((hi_x - lo_x) / 2., (hi_y - lo_y) / 2.))
        self.nominal_cargo = ((0., 0., 0.), spec["loaded_half_extents_before_margin_m"])
        self.carried_pose = None
        self.phases = {phase["id"]: phase for phase in model["phases"]}
        self.occupied = dict(model["initial_racks"])
        self.observed = {}

    def require(self, condition, message):
        if not condition:
            raise self.fail("BlueRoute: " + message)

    def heading_allowed(self, phase, yaw):
        interval = phase["heading_constraint"]
        if interval is None:
            return True
        offset = wrap(yaw - interval["reference_yaw_rad"])
        return interval["min_offset_rad"] <= offset <= interval["max_offset_rad"]

    def require_fresh_scan(self):
        scan = self.node.scan
        self.require(scan is not None, "missing laser scan")
        stamp = scan.header.stamp
        age = self.node.now() - stamp.sec - stamp.nanosec * 1e-9
        self.require(0. <= age <= .35, "stale laser scan")
        self.require(sum(not math.isnan(r) for r in scan.ranges) >= 10, "no usable laser coverage")

    def motion_boxes(self, loaded):
        if not loaded:
            return (self.chassis,)
        self.require(vector(self.carried_pose, 3), "missing verified carried rack pose")
        return self.chassis, self.nominal_cargo, (self.carried_pose, self.rack_half)

    def check_footprint(self, pose, boxes, padding, racks, legs, label):
        for local, half in boxes:
            box_pose = offset_pose(pose, local)
            padded = half[0] + padding, half[1] + padding
            self.require(within_region(box_pose, padded, (0., 0., *FIELD)), label + " wall clearance")
            for name, rack in racks:
                self.require(not rectangles_touch(box_pose, padded, rack, self.rack_half),
                             label + " clearance to rack " + name)
            self.require(not any(point_near_rectangle(leg, box_pose, padded, self.leg_geometry[2])
                                 for leg in legs), label + " target rack leg clearance")

    def check_motion(self, phase, pose, command, target=None, live_rack=None):
        node = self.node
        self.require(vector(pose, 3), phase["id"] + " missing localization")
        self.require_fresh_scan()
        actual = node.odom.twist.twist
        self.require(math.hypot(actual.linear.x, actual.linear.y) <= .12 and abs(actual.angular.z) <= .35,
                     phase["id"] + " measured speed exceeds the test bound")
        racks = [(key, value) for key, value in self.occupied.items() if key != target]
        legs = rack_legs(live_rack, self.leg_geometry) if live_rack is not None else []
        boxes = self.motion_boxes(phase["loaded"])
        radius = max(math.hypot(*local[:2]) + math.hypot(*half) for local, half in boxes)
        for twist in (command, actual):
            velocity = twist.linear.x, twist.linear.y, twist.angular.z
            self.require(vector(velocity, 3), phase["id"] + " nonfinite velocity")
            vx, vy, omega = velocity
            # Cover between samples as well as the observed and projected poses.
            padding = self.margin + .0125 * (math.hypot(vx, vy) + abs(omega) * radius)
            for step in range(19):
                projected = projected_pose(pose, velocity, step * .025)
                self.require(self.heading_allowed(phase, projected[2]), phase["id"] + " heading outside corridor")
                self.check_footprint(projected, boxes, padding, racks, legs, phase["id"])

    def follow(self, key, target=None, live_rack=None):
        node, phase = self.node, self.phases[key]
        self.require(node.loaded is phase["loaded"], key + " incorrect payload state")
        node.transition("BLUE_ROUTE_LEG", leg=key, loaded=node.loaded)
        node.set_source("dock")
        points, yaw = phase["candidate_polyline_xy"], phase["end_pose"][2]
        if key == "A.approach_scan":
            start_pose = node.pose()
            offset = math.dist(start_pose[:2], points[0])
            self.require(offset <= .025, "START moved outside the verified tolerance")
            if offset > .015:
                start, next_point = points[:2]
                length = math.dist(start, next_point)
                self.require(length >= .16, "START joining segment too short")
                join = tuple(a + .12 * (b - a) / length for a, b in zip(start, next_point))
                points = [start_pose[:2], join, *points[1:]]
                node.transition("BLUE_START_JOIN", x=join[0], y=join[1], offset_m=offset)
        fixed = phase["fixed_heading"]
        backward = key.endswith((".withdraw", ".clear"))
        speed = .08 if node.loaded else .10
        if fixed:
            speed = .035
        elif phase["heading_constraint"] is not None:
            speed = .07
        try:
            for a, b in zip(points, points[1:]):
                deadline = time.monotonic() + 10. + math.dist(a, b) / speed * 3.
                best, last_progress = math.inf, time.monotonic()
                while time.monotonic() < deadline:
                    node.spin()
                    pose = node.pose()
                    ex, ey = b[0] - pose[0], b[1] - pose[1]
                    distance, error = math.hypot(ex, ey), wrap(yaw - pose[2])
                    self.require(edge_distance(pose, a, b) <= .015, key + " left pinned path")
                    self.require(distance < 2., key + " implausible localization offset")
                    command = self.Twist()
                    if distance <= .006 and abs(error) <= .02:
                        self.check_motion(phase, pose, command, target, live_rack)
                        break
                    command.angular.z = max(-.16, min(.16, 1.8 * error)) if abs(error) > .015 else 0.
                    if distance > .006 and (not fixed or abs(error) <= .03):
                        dx, dy = local_point(b, pose)
                        magnitude = min(speed, 1.8 * distance)
                        command.linear.x = magnitude * dx / distance
                        if fixed:
                            self.require(command.linear.x < 0. if backward else command.linear.x > 0.,
                                         key + " cannot correct by reversing the prescribed direction")
                        else:
                            command.linear.y = magnitude * dy / distance
                    remaining = distance + .15 * abs(error)
                    now = time.monotonic()
                    if remaining < best - .002:
                        best, last_progress = remaining, now
                    self.require(now - last_progress < 4., key + " no progress: " + str(node.motion_status))
                    self.check_motion(phase, pose, command, target, live_rack)
                    node.cmd.publish(command)
                else:
                    raise self.fail("BlueRoute: " + key + " motion timeout")
                node.wait_dock_stopped()
                settled = node.pose()
                self.require(math.dist(settled[:2], b) <= .010 and abs(wrap(settled[2] - yaw)) <= .025,
                             key + " coasted beyond waypoint")
                self.check_motion(phase, settled, self.Twist(), target, live_rack)
        finally:
            node.stop()

    def rack_qr(self, rack):
        node = self.node
        index = ORDER.index(rack)
        exact = node.p["rack_codes"][index]
        if rack == "A":
            self.require(exact in ("", "RACKA_75CS"), "configured A code conflicts with field observation")
            exact = "RACKA_75CS"
        matcher = re.compile(f"RACK{rack}_[A-Za-z0-9]{{4}}")
        self.require(not exact or matcher.fullmatch(exact), rack + " invalid configured exact QR")
        self.require(exact or node.p.get("blue_allow_current_rack_prefixes") is True,
                     rack + " exact QR required")
        node.wait_dock_stopped()
        started = node.now()
        expected = exact or f"RACK{rack}_"
        node.transition("CONFIRM_QR", expected=expected)

        def matching():
            return [code for code, sample in node.qr.items()
                    if matcher.fullmatch(code) and (not exact or code == exact)
                    and sample[0] > started + .2 and node.seen(code)]

        node.wait(matching, node.p["qr_timeout_s"], "fresh BlueRoute QR " + expected)
        codes = matching()
        self.require(len(codes) == 1 and codes[0] not in self.observed.values(),
                     rack + " ambiguous or repeated QR")
        self.observed[rack] = node.confirmed_code = codes[0]
        node.transition("QR_CONFIRMED", code=codes[0], rack=rack)

    def insert_and_lift(self, rack):
        node = self.node
        key = rack + ".insert"
        phase = self.phases[key]
        node.transition("DOCK", rack=rack)
        measured = node.align_rack_lidar(f"RACK{rack}_", phase["start_pose"][2])
        measured_map = offset_pose(node.pose(), measured)
        expected = self.occupied[rack]
        self.require(math.dist(measured_map[:2], expected[:2]) <= .025
                     and abs(wrap(measured_map[2] - expected[2])) <= .06,
                     key + " live rack pose differs from candidate")
        self.occupied[rack] = measured_map
        self.require(not hasattr(node, "blue_dock_step_guard") or node.blue_dock_step_guard is None,
                     "existing docking guard")
        self.require(getattr(node, "blue_dock_guard_supported", False), "missing v8 docking guard hook")
        removed = node.rack_positions.pop(rack)
        node.publish_rack_map()

        def guard(prior, command):
            pose = node.pose()
            a, b = phase["candidate_polyline_xy"]
            self.require(edge_distance(pose, a, b) <= .015, key + " left pinned docking path")
            scale = min(1., .05 / max(math.hypot(command.linear.x, command.linear.y), 1e-9),
                        .16 / max(abs(command.angular.z), 1e-9))
            command.linear.x *= scale
            command.linear.y *= scale
            command.angular.z *= scale
            self.check_motion(phase, pose, command, rack, offset_pose(pose, prior))

        try:
            node.blue_dock_step_guard = guard
            node.dock_with_live_lidar(measured)
            final_pose = node.pose()
            end = phase["end_pose"]
            self.require(math.dist(final_pose[:2], end[:2]) <= .015
                         and abs(wrap(final_pose[2] - end[2])) <= .045,
                         key + " settled pose differs from candidate")
            final_fit = node.measure_rack_legs(
                (*local_point(measured_map, final_pose), wrap(measured_map[2] - final_pose[2])),
                timeout=4., tracking=True)
            guard(final_fit, self.Twist())
            offset_x, offset_y, rack_yaw = final_fit
            self.require(abs(offset_x - self.offset) < .008 and abs(offset_y - .00010579114) < .009
                         and abs(rack_yaw) < .045, key + " lift not centered on rack")
            lifted = offset_pose(final_pose, final_fit)
            self.require(math.dist(lifted[:2], expected[:2]) <= .025, key + " lift pose differs from rack fit")
            self.occupied.pop(rack)
            self.carried_pose = final_fit
            self.check_footprint(final_pose, self.motion_boxes(True), self.margin,
                                 self.occupied.items(), (), rack + " loaded footprint")
            node.transition("LIFT", rack=rack, rack_in_base=final_fit, feedback="settled v8 servo estimate")
            # Retain the conservative carrying state if lift feedback is interrupted.
            node.loaded = True
            node.heartbeat()
            node.set_lift(20)
        finally:
            node.blue_dock_step_guard = None
            if not node.loaded:
                self.carried_pose = None
                node.rack_positions[rack] = removed
                self.occupied[rack] = measured_map
                node.publish_rack_map()

    def lower_and_withdraw(self, rack):
        node = self.node
        node.wait_dock_stopped(linear_limit=.005, angular_limit=.01)
        self.require(node.drop_localization_quality()["ok"], rack + " unloading localization")
        pose = node.pose()
        self.require(vector(self.carried_pose, 3), rack + " missing verified carried rack pose")
        landed = offset_pose(pose, self.carried_pose)
        planned = self.model["stations"][rack]["landed_rack"]
        self.require(math.dist(landed[:2], planned[:2]) <= .022
                     and abs(wrap(landed[2] - planned[2])) <= .055,
                     rack + " landed rack differs from planned pose")
        self.require(within_region(landed, self.rack_half, END_REGION), rack + " rack outside release zone")
        self.require(all(not rectangles_touch(landed, tuple(v + self.margin for v in self.rack_half),
                                              other, self.rack_half) for other in self.occupied.values()),
                     rack + " release clearance to another rack")
        # Enclose each reverse leg with the signed chassis extents over its permitted yaw.
        landed_occupancy = {**self.occupied, rack: landed}
        self.require_fresh_scan()
        for suffix in ("withdraw", "clear"):
            leg = self.phases[f"{rack}.{suffix}"]
            start, finish = leg["candidate_polyline_xy"]
            begin = pose[:2] if suffix == "withdraw" else start
            if suffix == "withdraw":
                self.require(self.heading_allowed(leg, pose[2]), rack + " release yaw outside exit corridor")
            lo_x, hi_x, lo_y, hi_y = leg["planning_bounds_map_xy_m"]
            lo_x += min(begin[0], start[0], finish[0])
            hi_x += max(begin[0], start[0], finish[0])
            lo_y += min(begin[1], start[1], finish[1])
            hi_y += max(begin[1], start[1], finish[1])
            center = ((lo_x + hi_x) / 2, (lo_y + hi_y) / 2, 0.)
            half = ((hi_x - lo_x) / 2, (hi_y - lo_y) / 2)
            self.require(within_region(center, half, (0., 0., *FIELD)), rack + " exit wall clearance")
            for name, other in landed_occupancy.items():
                if name == rack and suffix == "withdraw":
                    self.require(not any(point_near_rectangle(point, center, half, self.leg_geometry[2])
                                         for point in rack_legs(landed, self.leg_geometry)),
                                 rack + " exit clearance to deposited rack legs")
                else:
                    self.require(not rectangles_touch(center, half, other, self.rack_half),
                                 rack + " exit clearance to rack " + name)
        self.check_motion(self.phases[rack + ".withdraw"], pose, self.Twist(), rack, landed)
        node.transition("RELEASE", rack=rack, feedback="settled v8 servo estimate")
        node.set_lift(160)
        node.loaded = False
        self.carried_pose = None
        self.occupied[rack] = landed
        node.heartbeat()
        node.exiting_rack = rack
        node.rack_positions[rack] = landed
        node.publish_rack_map()
        try:
            self.follow(rack + ".withdraw", rack, landed)
        finally:
            node.exiting_rack = None
            node.exiting_rack_odom = None
            node.publish_rack_map()
        self.follow(rack + ".clear")
        node.delivered.append(rack)
        node.transition("DELIVERED", rack=rack)

    def run(self):
        node = self.node
        config = node.p
        self.require(config["rack_names"] == list(ORDER) and not node.loaded and not node.delivered
                     and config["lidar_mode"] == "full" and config["rack_docking_source"] == "lidar"
                     and config["rack_lidar_closed_loop"] and config["rack_dock_require_live_clearance"]
                     and not config["rack_dock_use_odom_finish"] and config["require_lift_feedback"]
                     and (config["lifter_up_angle"], config["lifter_down_angle"]) == (20, 160)
                     and not config["sim_mode"] and not config["online_slam"],
                     "unsafe or incompatible task parameters")
        self.require(all(abs(config[key] - expected) <= 1e-6 for key, expected in zip(
            ("rack_leg_x", "rack_leg_y", "rack_leg_radius"), self.leg_geometry)),
            "mission and candidate rack legs differ")
        self.require(node.game_start is not None, "no verified START scan")
        self.require(getattr(node, "blue_dock_guard_supported", False), "missing v8 docking guard hook")
        validate_blue_route_start(node, self.model, self.fail)
        pose = node.pose()
        start = self.model["start_nominal"]
        self.require(math.dist(pose[:2], start[:2]) <= .025 and abs(wrap(pose[2] - start[2])) <= .045,
                     "START position or west heading changed")
        node.rack_positions = dict(self.occupied)
        node.publish_rack_map()
        for rack in ORDER:
            self.follow(rack + ".approach_scan")
            self.rack_qr(rack)
            self.follow(rack + ".scan_to_gate")
            self.insert_and_lift(rack)
            self.follow(rack + ".carry")
            self.follow(rack + ".place")
            self.lower_and_withdraw(rack)
        from std_msgs.msg import Bool

        self.follow("END.approach")
        node.transition("FINISH_SCAN", delivered=node.delivered)
        node.end_gate.publish(Bool(data=True))
        node.confirm_qr("END", None)
        node.transition("DONE", delivered=node.delivered)


def execute_blue_fixed_route(node, model, mission_error):
    BlueExecution(node, model, mission_error).run()
