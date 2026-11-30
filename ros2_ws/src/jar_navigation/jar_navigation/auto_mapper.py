"""Closed-loop prior-guided field survey, with measured-map acceptance gates."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Int32, Bool
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster

from .mapping_plan import SurveyPlan, align_frames, inverse, transform, survey_velocity
from .safety import wrap, swept_collision, translation_observed
from .self_filter import validate_profile
from slam_toolbox.srv import Reset


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class AutoMapper(Node):
    def __init__(self, field, config, output):
        super().__init__('prior_auto_mapper')
        self.cfg, self.out = config, output
        self.sim_mode=self.get_parameter('use_sim_time').value
        self.lifter_down_angle = self.declare_parameter('lifter_down_angle', 0).value
        self.plan = SurveyPlan(field, config['resolution'], config['clearance'], config['waypoint_spacing'])
        self.started = time.monotonic()
        self.events = []
        self.map = None
        self.map_at = self.odom_at = self.scan_at = self.status_at = self.lift_at = -1e9
        self.scan_stamp = self.odom_stamp = -1e9
        self.rotation = 0.
        self.previous_yaw = None
        self.scan = None
        self.recovery_count = 0
        self.lift = None
        self.last_lift_request = -1e9
        self.lift_command = self.create_publisher(Int32, '/lifter_command', 10)
        self.loaded = False
        self.calibration, self.filter_status = {}, {}
        self.status = ''
        self.claimed = False
        self.command = Twist()
        self.owner_lost = False
        self.frame = None
        self.odom_anchor = None
        self.odom_pose = None
        self.calibrating = True
        self.map_version, self.applied_version = 0, -1
        self.last_grid = -1e9
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.reset_slam = self.create_client(Reset, '/slam_toolbox/reset')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.events_pub=self.create_publisher(String,'/mission_state',latched)
        self.owner = self.create_publisher(String, '/motion_source', 10)
        self.velocity = self.create_publisher(Twist, '/cmd_vel_mapping', 10)
        self.guard = self.create_publisher(OccupancyGrid, '/mapping_safety_map', latched)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/motion_status', self.on_status, 10)
        self.create_subscription(Int32, '/lifter_state', self.on_lift, 10)
        self.create_subscription(Bool, '/payload_loaded', lambda m: setattr(self, 'loaded', m.data), 10)
        self.create_subscription(String, '/motion_source', self.on_owner, 10)
        self.create_subscription(String, '/self_filter_calibration',
                                 lambda m: setattr(self, 'calibration', json.loads(m.data)), latched)
        self.create_subscription(String, '/self_filter_status',
                                 lambda m: setattr(self, 'filter_status', json.loads(m.data)), latched)

    def on_owner(self, msg):
        if self.claimed and msg.data != 'mapping':
            self.owner_lost = True

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    def on_map(self, msg):
        if msg.header.frame_id != 'map':
            raise RuntimeError('Automatic survey requires SLAM frame map')
        self.map = dict(width=msg.info.width, height=msg.info.height, resolution=msg.info.resolution,
                        origin=(msg.info.origin.position.x, msg.info.origin.position.y, yaw(msg.info.origin.orientation)),
                        data=list(msg.data))
        self.map_at = time.monotonic()
        self.map_version += 1

    def on_scan(self, msg):
        self.scan = msg
        self.scan_at, self.scan_stamp = time.monotonic(), self.stamp(msg)

    def on_odom(self, msg):
        a = yaw(msg.pose.pose.orientation)
        if self.previous_yaw is not None:
            self.rotation += wrap(a-self.previous_yaw)
        self.previous_yaw = a
        self.odom_pose=(msg.pose.pose.position.x,msg.pose.pose.position.y,a)
        self.odom_at, self.odom_stamp = time.monotonic(), self.stamp(msg)

    def on_status(self, msg):
        self.status, self.status_at = msg.data, time.monotonic()

    def on_lift(self, msg):
        self.lift, self.lift_at = msg.data, time.monotonic()

    def event(self, name, **values):
        item = dict(event=name, elapsed=time.monotonic()-self.started, **values)
        self.events.append(item)
        self.get_logger().info(json.dumps(item))
        state={'CALIBRATE':'START','SURVEY_COMPLETE':'DONE'}.get(name,name)
        self.events_pub.publish(String(data=json.dumps(dict(state=state,time=self.now(),stage='mapping',**values))))

    def measured_pose(self):
        t = self.buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        age = self.now()-self.stamp(t)
        if not -.1 <= age <= 1.:
            raise RuntimeError('Stale map-to-base transform')
        p, q = t.transform.translation, t.transform.rotation
        pose = (p.x, p.y, yaw(q))
        if not all(math.isfinite(v) for v in pose):
            raise RuntimeError('Non-finite localization')
        return pose

    def pose(self):
        return transform(self.odom_pose, inverse(self.odom_anchor))

    def healthy(self):
        now = time.monotonic()
        scale=10. if getattr(self,'sim_mode',False) else 1.
        if self.scan is None or not any(math.isfinite(r) and self.scan.range_min <= r <= self.scan.range_max
                                        for r in self.scan.ranges):
            raise RuntimeError('Mapping requires finite lidar returns; check sensor rendering/data')
        if self.owner_lost:
            raise RuntimeError('Motion ownership changed; survey cancelled')
        if self.loaded or self.lift is None or abs(self.lift - self.lifter_down_angle) > 2 or now-self.lift_at > scale:
            raise RuntimeError('Mapping requires fresh lift-down feedback and no payload')
        stale = [name for name, stamp, limit in (
            ('map', self.map_at, 5.), ('scan', self.scan_at, .6),
            ('odometry', self.odom_at, .6), ('supervisor', self.status_at, .6))
            if now - stamp > limit * scale]
        if stale:
            raise RuntimeError('Timed out: ' + ', '.join(stale))
        if not all(-.1 <= self.now()-s <= .6 for s in (self.scan_stamp, self.odom_stamp)):
            raise RuntimeError('Stale sensor stamps or simulation clock stopped')
        if self.status in ('emergency_stop', 'invalid_command', 'profile_invalid', 'sensor_timeout', 'no_valid_scan'):
            raise RuntimeError('Supervisor stopped mapping: '+self.status)
        if now-self.started > self.cfg['total_timeout']:
            raise RuntimeError('Total survey timeout')

    def pump(self, command=None):
        # Drain all sensor callbacks; one spin per command would starve odometry
        # when lidar, feedback and status together exceed the command frequency.
        until = time.monotonic()+.05
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=.002)
        self.healthy()
        self.frame=align_frames(self.pose(),self.measured_pose())
        if self.map_version != self.applied_version:
            self.plan.update(None if self.calibrating else self.map, self.frame)
            self.applied_version = self.map_version
        if time.monotonic()-self.last_grid > .2:
            safety = self.plan.safety_grid()
            grid = OccupancyGrid()
            grid.header.frame_id = 'mapping_prior'
            grid.header.stamp = self.get_clock().now().to_msg()
            grid.info.resolution = safety['resolution']
            grid.info.width, grid.info.height = safety['width'], safety['height']
            x,y,a = safety['origin']
            grid.info.origin.position.x, grid.info.origin.position.y = x,y
            grid.info.origin.orientation.z, grid.info.origin.orientation.w = math.sin(a/2),math.cos(a/2)
            grid.data = safety['data']
            self.guard.publish(grid)
            self.last_grid = time.monotonic()
        self.owner.publish(String(data='mapping'))
        self.velocity.publish(self.command if command is None else command)

    def dwell(self, seconds):
        self.command = Twist()
        end = self.now()+seconds
        deadline = time.monotonic()+max(15., seconds*10)
        while self.now() < end:
            if time.monotonic() > deadline:
                raise RuntimeError('Clock stalled during settling')
            self.pump()

    def recover_obstacle(self):
        """Bounded translation; supervisor remains the final authority."""
        if self.status not in ('obstacle', 'rotation_map_obstacle'):
            return False
        self.command = Twist()
        if self.recovery_count >= 3:
            raise RuntimeError('Obstacle recovery exhausted; inspect scan/profile and surroundings')
        self.recovery_count += 1
        start = self.pose()
        started = self.now()
        deadline = time.monotonic() + (50. if self.sim_mode else 5.)
        chosen = None
        while self.now() - started < 4. and time.monotonic() < deadline:
            self.pump()
            scan = self.scan
            if scan is None:
                raise RuntimeError('Recovery requires a fresh scan')
            points = []
            for i, r in enumerate(scan.ranges):
                if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                    a = scan.angle_min + i*scan.angle_increment + self.cfg['laser_yaw']
                    points.append((self.cfg['laser_x']+r*math.cos(a),
                                   self.cfg['laser_y']+r*math.sin(a)))
            pose = self.pose()
            traveled = math.dist(start[:2], pose[:2])
            if traveled >= .10:
                break
            horizon = (.10 - traveled) / .03
            candidates = [chosen] if chosen is not None else [
                (.03*math.cos(a), .03*math.sin(a)) for a in
                (0., math.pi, math.pi/2, -math.pi/2)]
            rejected = []
            for vx, vy in candidates:
                endpoint = (start[0]+(vx*math.cos(start[2])-vy*math.sin(start[2]))*(.10/.03),
                            start[1]+(vx*math.sin(start[2])+vy*math.cos(start[2]))*(.10/.03))
                checks = dict(
                    observed=translation_observed(scan.ranges, scan.angle_min, scan.angle_increment,
                        vx, vy, self.cfg['laser_yaw'], check_forward=True),
                    scan_clear=not swept_collision(points, vx, vy, 0., horizon=horizon),
                    map_clear=self.plan.line_free(pose[:2], endpoint))
                rejected.append(dict(vx=vx, vy=vy, **checks))
                if all(checks.values()):
                    chosen = vx, vy
                    cmd = Twist()
                    cmd.linear.x, cmd.linear.y = chosen
                    self.command = cmd
                    break
            else:
                self.event('RECOVERY_BLOCKED', candidates=rejected)
                raise RuntimeError('No observed collision-free recovery direction; inspect self returns')
        self.command = Twist()
        self.dwell(.4)
        moved = math.dist(start[:2], self.pose()[:2])
        self.event('OBSTACLE_RECOVERY', distance=moved, attempt=self.recovery_count)
        if moved < .02:
            raise RuntimeError('Recovery made no progress; supervisor remains blocking')
        return True

    def rotate(self, full=False, heading=None):
        origin = self.rotation
        deadline = time.monotonic()+self.cfg['leg_timeout']
        while True:
            self.pump()
            if self.recover_obstacle():
                continue
            pose = self.pose()
            error = 2*math.pi-(self.rotation-origin) if full else wrap(heading-pose[2])
            if (full and error <= .025) or (not full and abs(error) <= .025):
                break
            if time.monotonic() > deadline:
                raise RuntimeError('Rotation blocked or timed out: '+self.status)
            if not self.plan.free(pose[:2]):
                raise RuntimeError('Insufficient mapped/prior clearance for rotation')
            cmd = Twist()
            cmd.angular.z = max(-self.cfg['angular_speed'], min(self.cfg['angular_speed'], error))
            self.command = cmd
        self.dwell(.4)

    def goto(self, target, survey=False):
        requested = target
        target_version = -1
        deadline = time.monotonic()+self.cfg['leg_timeout']
        while True:
            self.pump()
            if self.recover_obstacle():
                continue
            p = self.pose()
            if survey and self.plan.free(p[:2]) and target_version != self.applied_version:
                target = self.plan.observation_target(p[:2], requested, .5*self.cfg['waypoint_spacing'])
                target_version = self.applied_version
                if target != requested:
                    self.event('SURVEY_TARGET_ADJUSTED', requested=requested, selected=target)
            distance = math.dist(p[:2], target)
            if distance <= self.cfg['position_tolerance']:
                break
            if time.monotonic() > deadline:
                raise RuntimeError('Travel blocked or timed out: '+self.status)
            cmd = Twist()
            if not self.plan.free(p[:2]):
                endpoint = self.plan.start_connector(p)
                dx, dy = endpoint[0]-p[0], endpoint[1]-p[1]
                speed = min(.03, math.hypot(dx, dy))
                heading = math.atan2(dy, dx)-p[2]
                cmd.linear.x, cmd.linear.y = speed*math.cos(heading), speed*math.sin(heading)
            else:
                route = self.plan.path(p[:2], target)
                cmd.linear.x, cmd.linear.y, cmd.angular.z = survey_velocity(
                    p, route[1], distance, self.cfg['linear_speed'], self.cfg['angular_speed'])
            self.command = cmd
        self.dwell(.5)

    def return_to_start(self):
        self.pump(Twist())
        goal = self.plan.start
        tolerance = self.cfg['position_tolerance']
        approach,target = self.plan.terminal_connector(goal,tolerance)
        self.event('RETURN_APPROACH', approach=approach, target=target, requested=goal)
        self.goto(approach)
        self.rotate(heading=goal[2])
        deadline = time.monotonic()+self.cfg['leg_timeout']
        while True:
            self.pump()
            pose = self.pose()
            distance = math.dist(pose[:2],target[:2])
            if distance <= .25*tolerance:
                break
            if time.monotonic()>deadline or not self.plan.translation_clear(pose,target[:2]):
                raise RuntimeError('Terminal approach blocked or timed out: '+self.status)
            heading = math.atan2(target[1]-pose[1],target[0]-pose[0])-pose[2]
            cmd = Twist()
            speed = min(.03,.7*distance)
            cmd.linear.x,cmd.linear.y = speed*math.cos(heading),speed*math.sin(heading)
            # Complete the final segment without requiring space for an in-place turn.
            self.command = cmd
        self.dwell(.5)
        pose = self.pose()
        if math.dist(pose[:2],goal[:2])>tolerance or abs(wrap(pose[2]-goal[2]))>.025:
            raise RuntimeError('Original return position/heading tolerance not met')

    def run(self):
        deadline = time.monotonic()+self.cfg['startup_timeout']
        while True:
            rclpy.spin_once(self, timeout_sec=.1)
            now = time.monotonic()
            if (not self.sim_mode and not self.loaded
                    and self.lift_command.get_subscription_count() > 0
                    and now - self.last_lift_request >= 10.
                    and (self.lift is None or abs(self.lift - self.lifter_down_angle) > 2)):
                self.lift_command.publish(Int32(data=self.lifter_down_angle))
                self.last_lift_request = now
            try:
                self.healthy()
                measured = self.measured_pose()
                break
            except Exception as exc:
                if time.monotonic() > deadline:
                    raise RuntimeError(f'Startup failed: {exc}; lift={self.lift}, expected={self.lifter_down_angle}') from exc
        self.frame = align_frames(self.plan.start, measured)
        self.odom_anchor=align_frames(self.plan.start,self.odom_pose)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'odom', 'mapping_prior'
        t.transform.translation.x, t.transform.translation.y = self.odom_anchor[:2]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.odom_anchor[2]/2), math.cos(self.odom_anchor[2]/2)
        self.static_tf.sendTransform(t)
        self.owner.publish(String(data='mapping'))
        self.claimed = True
        self.dwell(1.)
        self.event('CALIBRATE', prior_to_map=self.frame)
        self.rotate(full=True)
        self.goto(self.plan.calibration_point())
        self.rotate(full=True)
        self.dwell(2.)
        if self.calibration.get('state') != 'SAVED' or not self.filter_status.get('loaded'):
            raise RuntimeError('Self-return calibration was not saved/reloaded')
        profile = self.out/'game.self_filter.yaml'
        validate_profile(yaml.safe_load(profile.read_text()), tuple(self.cfg['laser_'+k] for k in ('x','y','z','yaw')))
        digest = hashlib.sha256(profile.read_bytes()).hexdigest()
        if self.filter_status.get('sha256') != digest:
            raise RuntimeError('Supervisor is not using this run\'s calibration')
        # Discard map contamination collected before the new self-return gates.
        if not self.reset_slam.wait_for_service(timeout_sec=10.):
            raise RuntimeError('SLAM reset service unavailable')
        future=self.reset_slam.call_async(Reset.Request())
        deadline=time.monotonic()+15
        while not future.done():
            self.pump(Twist())
            if time.monotonic()>deadline:raise RuntimeError('SLAM reset timeout')
        if future.result().result!=0:raise RuntimeError('SLAM reset failed')
        self.dwell(3.)
        self.calibrating=False
        self.applied_version=-1
        self.event('SURVEY', waypoints=len(self.plan.waypoints), profile_sha256=digest)
        for i, p in enumerate(self.plan.waypoints):
            self.goto(p, survey=True)
            # Different sensor origins and complete angular views uncover body shadows.
            coverage=self.plan.coverage(self.map,self.frame)
            if (i % 4 == 0 and coverage['known_fraction']<self.cfg['known_fraction']) or i == len(self.plan.waypoints)-1:
                self.rotate(full=True)
            self.event('WAYPOINT', index=i, pose=self.pose())
        for i in range(int(self.cfg['extra_views'])+1):
            self.dwell(2.)
            cov = self.plan.coverage(self.map, self.frame)
            if cov['known_fraction'] >= self.cfg['known_fraction'] and cov['free_fraction'] >= self.cfg['free_fraction']:
                break
            if i == int(self.cfg['extra_views']) or not cov['unknown']:
                raise RuntimeError('Measured SLAM coverage failed: '+str({k:v for k,v in cov.items() if k!='unknown'}))
            unknown = cov['unknown'][len(cov['unknown'])//2]
            target = self.plan.point(self.plan.nearest(unknown))
            self.event('EXTRA_VIEW', target=target)
            self.goto(target, survey=True)
            self.rotate(full=True)
        self.event('RETURN_START')
        self.return_to_start()
        self.dwell(3.)
        cov = self.plan.coverage(self.map, self.frame)
        if cov['known_fraction'] < self.cfg['known_fraction'] or cov['free_fraction'] < self.cfg['free_fraction']:
            raise RuntimeError('Coverage degraded after closing the survey loop')
        if sum(v >= 65 for v in self.map['data']) < 20:
            raise RuntimeError('SLAM map lacks obstacle observations')
        self.event('SURVEY_COMPLETE', coverage={k:v for k,v in cov.items() if k!='unknown'})
        (self.out/'slam_snapshot.json').write_text(json.dumps(self.map), encoding='utf-8')
        return dict(success=True, coverage={k:v for k,v in cov.items() if k!='unknown'},
                    prior_to_map=list(self.frame), start_pose_map=transform(self.plan.start, self.frame),
                    final_pose_prior=self.pose(), profile_sha256=digest)

    def stop(self):
        self.velocity.publish(Twist())
        if self.claimed:
            self.owner.publish(String(data='stop'))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--field', required=True)
    parser.add_argument('--config', required=True)
    parser.add_argument('--output', required=True)
    args, ros_args = parser.parse_known_args()
    out = Path(args.output)
    rclpy.init(args=ros_args)
    node = None
    result = dict(success=False)
    try:
        node = AutoMapper(yaml.safe_load(Path(args.field).read_text()),
                          yaml.safe_load(Path(args.config).read_text()), out)
        result = node.run()
    except (Exception, KeyboardInterrupt) as exc:
        result['error'] = str(exc) or type(exc).__name__
        if node is not None and node.map is not None:
            (out/'failure_map.json').write_text(json.dumps(node.map), encoding='utf-8')
            try:
                result['failure_pose_prior'] = node.pose()
                result['prior_to_map'] = node.frame
                result['motion_status'] = node.status
            except Exception:
                pass
    finally:
        if node is not None:
            node.stop()
            result['events'] = node.events
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        (out/'survey.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    raise SystemExit(0 if result['success'] else 1)
