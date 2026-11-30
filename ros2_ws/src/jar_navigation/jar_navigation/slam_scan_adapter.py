"""Keep the raw/obstacle scans intact and publish fixed geometry for SLAM."""
import json
import math
import random
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from .scan_geometry import normalize_scan, mask_rack_returns


class SlamScanAdapter(Node):
    def __init__(self):
        super().__init__('slam_scan_adapter')
        self.declare_parameter('rack_mission_params','')
        params = self.get_parameter('rack_mission_params').value
        self.field = yaml.safe_load(Path(params).read_text())['mission_control']['ros__parameters'] if params else None
        self.racks = None
        self.has_map_tf = False
        self.tf = Buffer()
        self.listener = TransformListener(self.tf,self)
        self.create_subscription(String,'/slam_rack_masks',self.on_racks,10)
        self.publisher = self.create_publisher(LaserScan, '/scan_slam', qos_profile_sensor_data)
        self.drop_rate = self.declare_parameter('turn_scan_drop_rate', 0.0).value
        if not 0 <= self.drop_rate <= 1 or (self.drop_rate and not self.get_parameter('use_sim_time').value):
            raise ValueError('Turn scan loss requires simulation time and a probability in [0, 1]')
        self.drop_rng = random.Random(self.declare_parameter('turn_scan_drop_seed', 0).value)
        self.turn_samples = []
        self.dropped = 0
        if self.drop_rate:
            self.create_subscription(Odometry, '/sim/odom_nominal', self.on_nominal, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)

    def on_nominal(self, msg):
        stamp = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        if self.turn_samples and stamp < self.turn_samples[-1][0]:
            self.turn_samples.clear()
        self.turn_samples.append((stamp, abs(msg.twist.twist.angular.z) >= 0.30))
        self.turn_samples = self.turn_samples[-100:]

    def on_scan(self, msg):
        if self.drop_rate:
            stamp = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
            turning = next((turn for time, turn in reversed(self.turn_samples)
                            if 0 <= stamp - time <= 200_000_000), False)
            if turning and self.drop_rng.random() < self.drop_rate:
                self.dropped += 1
                if self.dropped == 1 or self.dropped % 10 == 0:
                    self.get_logger().info(f'Turn scan loss: dropped {self.dropped} SLAM frames')
                return
        try:
            if self.field is not None:
                stamp = rclpy.time.Time.from_msg(msg.header.stamp)
                if self.racks is None:
                    # Fresh SLAM starts at its first odometric pose. Anchor
                    # surveyed racks before the first scan enters that graph.
                    base = self.tf.lookup_transform('odom','base_link',stamp)
                    x,y,yaw = self.pose(base)
                    sx,sy,sa = self.field['start_pose']
                    c,s = math.cos(yaw-sa),math.sin(yaw-sa)
                    self.racks = [(x+c*(rx-sx)-s*(ry-sy),y+s*(rx-sx)+c*(ry-sy),ra+yaw-sa)
                        for rx,ry,ra in zip(self.field['rack_x'],self.field['rack_y'],self.field['rack_yaw'])]
                pose = self.rack_mask_pose(msg.header.frame_id, stamp)
                if pose is not None:
                    msg = mask_rack_returns(msg, pose, self.racks)
                else:
                    self.get_logger().warning('Rack mask deferred until localization recovers',
                                              throttle_duration_sec=5.)
            self.publisher.publish(normalize_scan(msg))
        except (ValueError,TransformException) as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.)

    def rack_mask_pose(self, frame, stamp):
        try:
            transform = self.tf.lookup_transform('map', frame, stamp)
        except TransformException:
            pass
        else:
            self.has_map_tf = True
            return self.pose(transform)

        # SLAM needs these scans to refresh map -> odom after a gap. Use the
        # recent correction only for masking; never require it to feed SLAM.
        try:
            odom_pose = self.pose(self.tf.lookup_transform('odom', frame, stamp))
        except TransformException:
            return None
        try:
            correction = self.tf.lookup_transform('map', 'odom', rclpy.time.Time())
        except TransformException:
            return None if self.has_map_tf else odom_pose
        self.has_map_tf = True
        age = (stamp - rclpy.time.Time.from_msg(correction.header.stamp)).nanoseconds
        if not 0 <= age <= 750_000_000:
            return None
        x, y, yaw = odom_pose
        dx, dy, angle = self.pose(correction)
        c, s = math.cos(angle), math.sin(angle)
        return dx + c*x - s*y, dy + s*x + c*y, angle + yaw

    @staticmethod
    def pose(transform):
        p,q = transform.transform.translation,transform.transform.rotation
        return p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

    def on_racks(self,msg):
        if self.field is None:return
        try:
            racks = json.loads(msg.data)
            if not isinstance(racks,list) or not all(isinstance(p,list) and len(p)==3
                    and all(isinstance(v,(int,float)) and math.isfinite(v) for v in p) for p in racks):
                raise ValueError('Invalid rack masks')
            self.racks = racks
        except (ValueError,TypeError) as exc:
            self.get_logger().error(str(exc))


def main(args=None):
    rclpy.init(args=args)
    node = SlamScanAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
