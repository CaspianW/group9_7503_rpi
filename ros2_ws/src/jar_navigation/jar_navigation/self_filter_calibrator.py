"""Mapping-only learner. No calibration node is launched during a mission."""
import json
import math
import os
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool
from .self_filter import SelfReturnLearner


class Calibrator(Node):
    def __init__(self):
        super().__init__('self_filter_calibrator')
        for name, value in dict(profile_path='~/.config/jackandros/self_filter.yaml', laser_x=.105,
                                laser_y=0., laser_z=.1567, laser_yaw=0.,range_tolerance=.006,range_padding=.008).items():
            self.declare_parameter(name, value)
        mount=[self.get_parameter('laser_'+k).value for k in ('x','y','z','yaw')]
        self.learner=SelfReturnLearner(mount,range_tolerance=self.get_parameter('range_tolerance').value,
                                      range_padding=self.get_parameter('range_padding').value)
        self.pose=None;self.odom_time=-1.;self.loaded=False;self.done=False
        self.path=Path(os.path.expanduser(self.get_parameter('profile_path').value))
        self.status=self.create_publisher(String,'/self_filter_calibration',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(Bool,'/payload_loaded',lambda m:setattr(self,'loaded',m.data),10)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.status.publish(String(data=json.dumps(dict(state='LEARNING',path=str(self.path)))))

    def on_odom(self, msg):
        p=msg.pose.pose;q=p.orientation
        self.pose=(p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        self.odom_time=self.get_clock().now().nanoseconds*1e-9

    def on_scan(self, msg):
        if self.done or self.loaded or self.pose is None or self.get_clock().now().nanoseconds*1e-9-self.odom_time>.5:return
        if not self.learner.observe(msg.ranges,msg.angle_min,msg.angle_increment,self.pose):return
        try:profile=self.learner.profile(msg.header.frame_id)
        except ValueError:return
        self.path.parent.mkdir(parents=True,exist_ok=True)
        temporary=self.path.with_suffix('.yaml.tmp')
        temporary.write_text(yaml.safe_dump(profile,sort_keys=False),encoding='utf-8')
        temporary.replace(self.path)
        self.done=True
        result=dict(state='SAVED',path=str(self.path),masked_bins=len(profile['masks']),samples=profile['samples'])
        self.status.publish(String(data=json.dumps(result)))
        self.get_logger().info(json.dumps(result))


def main():
    rclpy.init();node=Calibrator()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
