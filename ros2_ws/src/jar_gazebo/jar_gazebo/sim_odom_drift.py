"""Publish one consistent biased /odom and odom -> base_link TF in Gazebo."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

from .odom_drift import DriftProfile, drift_step


class SimOdomDrift(Node):
    def __init__(self):
        super().__init__('sim_odom_drift')
        self.scale=self.declare_parameter('linear_scale',1.012).value
        self.yaw_per_meter=self.declare_parameter('yaw_bias_rad_per_m',.018).value
        self.angular_scale=self.declare_parameter('angular_scale',1.0).value
        seed = self.declare_parameter('drift_seed', 0).value
        scale_jitter = self.declare_parameter('linear_scale_jitter', 0.0).value
        yaw_jitter = self.declare_parameter('yaw_jitter_rad_per_m', 0.0).value
        if (not 0.5 <= self.angular_scale <= 1.5
                or not 0.0 <= scale_jitter <= 0.2 or not 0.0 <= yaw_jitter <= 0.3
                or not 0.8 <= self.scale - scale_jitter <= self.scale + scale_jitter <= 1.2
                or not abs(self.yaw_per_meter) + yaw_jitter <= 0.3):
            raise ValueError('Drift parameters outside the supported simulation envelope')
        self.profile = DriftProfile(self.scale, self.yaw_per_meter, seed, scale_jitter, yaw_jitter)
        self.distance_m = 0.0
        self.previous=None
        self.previous_stamp=None
        self.biased=None
        self.publisher=self.create_publisher(Odometry,'/odom',10)
        self.tf=TransformBroadcaster(self)
        self.create_subscription(Odometry,'/sim/odom_nominal',self.on_odometry,qos_profile_sensor_data)

    def on_odometry(self,msg):
        if (msg.header.frame_id,msg.child_frame_id)!=('odom','base_link'):
            self.get_logger().error('Expected odom -> base_link from the simulation bridge',
                                    throttle_duration_sec=5.)
            return
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        pose=(p.x,p.y,yaw)
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if not all(math.isfinite(v) for v in pose):
            return
        if self.previous_stamp is not None and stamp<=self.previous_stamp:
            return
        speed=0.
        scale, yaw_per_meter = self.profile.at(self.distance_m)
        if self.previous is None:
            self.biased=pose
        else:
            dt=(stamp-self.previous_stamp)*1e-9
            distance = math.dist(pose[:2], self.previous[:2])
            speed = distance / dt
            scale, yaw_per_meter = self.profile.at(self.distance_m + distance / 2)
            self.distance_m += distance
            self.biased=drift_step(self.previous,pose,self.biased,scale,yaw_per_meter,self.angular_scale)
        self.previous,self.previous_stamp=pose,stamp
        p.x,p.y,yaw=self.biased
        q.x=q.y=0.
        q.z,q.w=math.sin(yaw/2),math.cos(yaw/2)
        msg.twist.twist.linear.x*=scale
        msg.twist.twist.linear.y*=scale
        msg.twist.twist.angular.z=msg.twist.twist.angular.z*self.angular_scale+yaw_per_meter*speed
        transform=TransformStamped()
        transform.header=msg.header
        transform.child_frame_id=msg.child_frame_id
        transform.transform.translation.x=p.x
        transform.transform.translation.y=p.y
        transform.transform.translation.z=p.z
        transform.transform.rotation=q
        self.publisher.publish(msg)
        self.tf.sendTransform(transform)


def main():
    rclpy.init()
    node=SimOdomDrift()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
