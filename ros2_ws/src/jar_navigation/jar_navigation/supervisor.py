"""Single actuator writer, scan masking, command ownership and watchdogs."""
import copy
import math
import time
import os
import json
import hashlib
from pathlib import Path
import yaml

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, Polygon, Point32, TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool
from tf2_ros import TransformBroadcaster, Buffer, TransformListener, TransformException
from .safety import filter_ranges, swept_collision, grid_collision, footprint_vertices, translation_observed
from .self_filter import validate_profile, apply_profile


class Supervisor(Node):
    def __init__(self):
        super().__init__('motion_supervisor')
        self.declare_parameter('lidar_mode','full')
        self.declare_parameter('allow_lateral_motion',True)
        self.declare_parameter('teleop_no_obstacle_check',False)
        # Autonomous Nav2 commands: the map-grid check turns wall/pillar cells
        # (and the 3.5 cm cell margin) into a stop even when the planner already
        # cleared the path. Mask it per source instead of editing the geometry.
        self.declare_parameter('nav_map_check',True)
        self.declare_parameter('nav_scan_check',True)
        self.declare_parameter('dock_map_fallback',False)
        self.known_obstacles_only=self.declare_parameter('known_obstacles_only',False).value
        self.odom_position=None; self.shadow_anchor=None
        self.declare_parameter('front_lateral_speed',.12)
        self.declare_parameter('publish_odom_tf',False)
        self.declare_parameter('laser_x',.105)
        self.declare_parameter('laser_y',0.)
        self.declare_parameter('laser_yaw',0.)
        self.declare_parameter('laser_z',.1567)
        self.rack_leg_geometry=tuple(self.declare_parameter(k,v).value for k,v in
                                    (('rack_leg_x',.057),('rack_leg_y',.153),('rack_leg_radius',.008)))
        if not all(math.isfinite(v) and v>0 for v in self.rack_leg_geometry):
            raise ValueError('Rack leg dimensions must be finite and positive')
        self.declare_parameter('self_filter_profile','~/.config/jackandros/self_filter.yaml')
        self.declare_parameter('self_filter_required',False)
        self.filter_mode=self.declare_parameter('self_filter_mode','profile').value
        if self.filter_mode not in ('profile','geometry'):
            raise ValueError('self_filter_mode must be profile or geometry')
        bounds_text = self.declare_parameter('chassis_bounds_json','').value
        self.chassis_bounds = None
        if bounds_text:
            bounds = json.loads(bounds_text)
            if (self.filter_mode != 'geometry' or not isinstance(bounds, list) or len(bounds) != 4
                    or not all(type(value) in (float, int) and math.isfinite(value) for value in bounds)
                    or not bounds[0] < 0 < bounds[1] or not bounds[2] < 0 < bounds[3]):
                raise ValueError('Measured chassis bounds require geometry filtering and [xmin,xmax,ymin,ymax] around base_link')
            self.chassis_bounds = tuple(bounds)
        if self.filter_mode=='geometry' and self.get_parameter('self_filter_required').value:
            raise ValueError('Geometry-only filtering cannot require a learned self-filter profile')
        self.profile_path=Path(os.path.expanduser(self.get_parameter('self_filter_profile').value))
        self.profile_masks={};self.profile_loaded=False;self.profile_error='';self.profile_mtime=None
        self.profile_hits=0;self.profile_sha='';self.scan_frame='laser'
        self.lx=self.get_parameter('laser_x').value
        self.ly=self.get_parameter('laser_y').value
        self.la=self.get_parameter('laser_yaw').value
        self.mode=self.get_parameter('lidar_mode').value
        if self.mode not in ('full','front120'): raise ValueError('Invalid lidar_mode')
        self.source='nav'; self.loaded=False; self.scan=None
        self.manual=False
        self.manual_at=-1e9
        self.scan_at=self.odom_at=-1e9; self.commands={}; self.estop=False
        self.pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.filtered=self.create_publisher(LaserScan,'/scan_filtered',qos_profile_sensor_data)
        self.status=self.create_publisher(String,'/motion_status',10)
        self.filter_status=self.create_publisher(String,'/self_filter_status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.fp=[self.create_publisher(Polygon,'/'+name+'/footprint',10) for name in ('local_costmap','global_costmap')]
        self.tf=TransformBroadcaster(self)
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        self.grid=None;self.grid_at=-1e9
        self.mapping_grid=None;self.mapping_grid_at=-1e9
        self.known_grid=None;self.known_grid_at=-1e9
        self.create_subscription(OccupancyGrid,'/known_obstacle_map',self.on_known_grid,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',self.on_grid,qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/mapping_safety_map',self.on_mapping_grid,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(String,'/motion_source',self.on_source,10)
        self.create_subscription(Bool,'/teleop_active',self.on_manual,10)
        self.create_subscription(Bool,'/payload_loaded',lambda m:setattr(self,'loaded',m.data),10)
        self.create_subscription(Bool,'/emergency_stop',lambda m:setattr(self,'estop',m.data),10)
        for source,topic in [('nav','/cmd_vel_smoothed'),('dock','/cmd_vel_dock'),('teleop','/cmd_vel_teleop'),('mapping','/cmd_vel_mapping')]:
            self.create_subscription(Twist,topic,lambda m,s=source:self.commands.update({s:(m,self.now())}),10)
        self.clock_value=self.now(); self.clock_changed_at=time.monotonic()
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(.5,self.footprint)
        self.create_timer(1.,self.reload_profile)
        self.reload_profile()

    def reload_profile(self):
        if self.filter_mode=='geometry':
            self.filter_status.publish(String(data=json.dumps(dict(mode='geometry',loaded=False,
                error='',masked_bins=0,masked_returns=self.profile_hits))))
            return
        try:
            modified=self.profile_path.stat().st_mtime_ns
            if modified!=self.profile_mtime:
                raw=self.profile_path.read_bytes()
                mount=(self.lx,self.ly,self.get_parameter('laser_z').value,self.la)
                self.profile_masks=validate_profile(yaml.safe_load(raw),mount,self.scan_frame)
                self.profile_loaded=True;self.profile_error='';self.profile_mtime=modified
                self.profile_sha=hashlib.sha256(raw).hexdigest()
        except FileNotFoundError:
            self.profile_loaded=False;self.profile_masks={};self.profile_mtime=None
            self.profile_sha=''
            self.profile_error='profile_missing' if self.get_parameter('self_filter_required').value else ''
        except (ValueError,KeyError,TypeError,yaml.YAMLError,OSError) as exc:
            self.profile_loaded=False;self.profile_masks={};self.profile_error='profile_invalid'
            self.profile_mtime=None;self.profile_sha=''
            self.get_logger().error(str(exc),throttle_duration_sec=10.)
        self.filter_status.publish(String(data=json.dumps(dict(mode='profile',loaded=self.profile_loaded,
            error=self.profile_error,path=str(self.profile_path),sha256=self.profile_sha,
            masked_bins=len(self.profile_masks),masked_returns=self.profile_hits))))

    def on_source(self,msg):
        if self.manual:
            return
        if msg.data in ('nav','dock','teleop','mapping','stop') and msg.data!=self.source:
            self.source=msg.data; self.commands.clear(); self.pub.publish(Twist())
            self.shadow_anchor=None

    def on_manual(self,msg):
        self.manual_at=self.now()
        if msg.data != self.manual:
            self.manual=msg.data
            self.source='teleop' if self.manual else 'stop'
            self.commands.clear()
            self.pub.publish(Twist())

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_grid(self,msg): self.grid=msg;self.grid_at=self.now()

    def on_known_grid(self,msg): self.known_grid=msg;self.known_grid_at=self.now()

    def on_mapping_grid(self,msg): self.mapping_grid=msg;self.mapping_grid_at=self.now()

    def rotation_map_status(self,cmd):
        mapping=self.source=='mapping'
        g=self.mapping_grid if mapping else self.grid
        stamp=self.mapping_grid_at if mapping else self.grid_at
        if getattr(self,'known_obstacles_only',False) and self.source in ('nav','dock'):
            g=self.known_grid;stamp=self.known_grid_at
        if g is None or self.now()-stamp>2.: return 'rotation_map_unavailable'
        try:
            t=self.buffer.lookup_transform(g.header.frame_id,'base_link',rclpy.time.Time())
        except TransformException: return 'rotation_transform_unavailable'
        if mapping:
            age=self.now()-(t.header.stamp.sec+t.header.stamp.nanosec*1e-9)
            if not -.1<=age<=1.:return 'rotation_transform_unavailable'
        q=t.transform.rotation;p=t.transform.translation
        a=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        o=g.info.origin.orientation
        origin_yaw=math.atan2(2*(o.w*o.z+o.x*o.y),1-2*(o.y*o.y+o.z*o.z))
        if grid_collision(g.data,g.info.width,g.info.height,g.info.resolution,
                          (g.info.origin.position.x,g.info.origin.position.y,origin_yaw),(p.x,p.y,a),
                          cmd.linear.x,cmd.linear.y,cmd.angular.z,self.loaded,
                          chassis_bounds=getattr(self,'chassis_bounds',None)): return 'rotation_map_obstacle'
        return 'ready'

    def on_odom(self,msg):
        self.odom_at=self.now()
        self.odom_position=(msg.pose.pose.position.x,msg.pose.pose.position.y)
        if self.get_parameter('publish_odom_tf').value:
            t=TransformStamped(); t.header=msg.header; t.child_frame_id=msg.child_frame_id
            t.transform.translation.x=msg.pose.pose.position.x
            t.transform.translation.y=msg.pose.pose.position.y
            t.transform.translation.z=msg.pose.pose.position.z
            t.transform.rotation=msg.pose.pose.orientation; self.tf.sendTransform(t)

    def shadowed_dock_is_mapped(self,cmd):
        speed=math.hypot(cmd.linear.x,cmd.linear.y)
        if (self.source!='dock' or not self.get_parameter('dock_map_fallback').value
                or speed>.04 or abs(cmd.angular.z)>.2 or self.odom_position is None):
            return False
        if self.shadow_anchor is None:self.shadow_anchor=self.odom_position
        if math.dist(self.odom_position,self.shadow_anchor)+speed*.45>.03:
            return False
        return self.rotation_map_status(cmd)=='ready'

    def on_scan(self,msg):
        self.scan_at=self.now()
        if msg.header.frame_id!=self.scan_frame:
            self.scan_frame=msg.header.frame_id;self.profile_mtime=None;self.reload_profile()
        out=copy.deepcopy(msg)
        ranges=apply_profile(msg.ranges,msg.angle_min,msg.angle_increment,self.profile_masks)
        out.ranges=filter_ranges(ranges,msg.angle_min,msg.angle_increment,self.mode,self.loaded,
                                 self.lx,self.ly,self.la,geometry_only=self.filter_mode=='geometry',
                                 rack_leg_geometry=self.rack_leg_geometry,
                                 chassis_bounds=getattr(self,'chassis_bounds',None))
        masked=out.ranges if self.filter_mode=='geometry' else ranges
        self.profile_hits+=sum(math.isfinite(a) and math.isnan(b) for a,b in zip(msg.ranges,masked))
        self.scan=out; self.filtered.publish(out)

    def footprint(self):
        vertices=footprint_vertices(self.loaded,getattr(self,'chassis_bounds',None))
        p=Polygon(points=[Point32(x=float(x),y=float(y),z=0.) for x,y in vertices])
        for pub in self.fp: pub.publish(p)

    def tick(self):
        now=self.now(); cmd,stamp=self.commands.get(self.source,(Twist(),-1e9))
        wall=time.monotonic()
        if now != self.clock_value:
            self.clock_value=now; self.clock_changed_at=wall
        reason='ready'; out=copy.deepcopy(cmd)
        teleop_bypass=self.source=='teleop' and bool(self.get_parameter('teleop_no_obstacle_check').value)
        known_only=getattr(self,'known_obstacles_only',False) and self.source in ('nav','dock')
        scan_check=not known_only and (self.source!='nav' or self.get_parameter('nav_scan_check').value)
        map_check=known_only or self.source!='nav' or self.get_parameter('nav_map_check').value
        if getattr(self,'profile_error','') and not teleop_bypass:reason=self.profile_error
        elif self.estop: reason='emergency_stop'
        elif not teleop_bypass and wall-self.clock_changed_at>2.: reason='sensor_timeout'
        elif not teleop_bypass and self.manual and now-self.manual_at>.35: reason='teleop_timeout'
        elif not teleop_bypass and (now-self.scan_at>.6 or now-self.odom_at>.6): reason='sensor_timeout'
        elif not teleop_bypass and now-stamp>.35: reason='command_timeout'
        elif self.source=='stop': reason='stopped'
        elif not all(math.isfinite(v) for v in (cmd.linear.x,cmd.linear.y,cmd.angular.z)): reason='invalid_command'
        elif not teleop_bypass and self.mode=='front120' and cmd.linear.x < -.001: reason='blind_reverse'
        elif abs(cmd.linear.y)>.001 and not self.get_parameter('allow_lateral_motion').value: reason='lateral_disabled'
        elif scan_check and self.scan is not None and not teleop_bypass:
            points=[]; valid=0
            for i,r in enumerate(self.scan.ranges):
                a=self.scan.angle_min+i*self.scan.angle_increment+self.la
                if not math.isnan(r): valid+=1
                if math.isfinite(r) and self.scan.range_min<=r<=self.scan.range_max:
                    points.append((self.lx+r*math.cos(a),self.ly+r*math.sin(a)))
            if valid < 10: reason='no_valid_scan'
            elif self.mode=='full' and not translation_observed(self.scan.ranges,self.scan.angle_min,self.scan.angle_increment,
                                          cmd.linear.x,cmd.linear.y,self.la):
                if not self.shadowed_dock_is_mapped(cmd):reason='travel_direction_unobserved'
            if reason=='ready' and swept_collision(points,cmd.linear.x,cmd.linear.y,cmd.angular.z,self.loaded,
                                                   chassis_bounds=getattr(self,'chassis_bounds',None)): reason='obstacle'
        # Native/full scanning still has lift-column and support shadows.
        # Autonomous side/rear sweeps require a known free map in either mode.
        # Autonomous mapping supplies its own prior + measured-obstacle grid;
        # check EVERY mapping command, including forward translation.
        map_required=(self.mode=='front120' or self.source in ('nav','dock','mapping')) and not teleop_bypass
        if reason=='ready' and map_check and map_required and (known_only or self.source=='mapping' or abs(cmd.linear.y)>.001 or cmd.linear.x<-.001 or (abs(cmd.angular.z)>.05 and abs(cmd.linear.x)<.01)):
            reason=self.rotation_map_status(cmd)
        if self.mode=='front120':
            limit=max(0.,min(.12,self.get_parameter('front_lateral_speed').value))
            out.linear.y=max(-limit,min(limit,out.linear.y))
        if reason!='ready': out=Twist()
        self.pub.publish(out)
        self.status.publish(String(data=reason))


def main(args=None):
    rclpy.init(args=args); n=Supervisor()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    except RCLError:
        if rclpy.ok(): raise
    finally:
        if rclpy.ok(): n.pub.publish(Twist())
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
