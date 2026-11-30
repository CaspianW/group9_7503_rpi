"""Independent physical outcome evaluator; no controller input from truth."""
import json
import math
import os
from pathlib import Path
import hashlib
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from std_msgs.msg import String, Int32
from sensor_msgs.msg import CameraInfo, Image, JointState
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
import cv2
from tf2_ros import Buffer, TransformListener, TransformException


def corners(p,hx,hy):
    q=p.orientation; a=2*math.atan2(q.z,q.w); c,s=math.cos(a),math.sin(a)
    return [(p.position.x+c*x-s*y,p.position.y+s*x+c*y) for x,y in [(hx,hy),(-hx,hy),(-hx,-hy),(hx,-hy)]]


def lowest_leg(p):
    q=p.orientation
    r20=2*(q.x*q.z-q.w*q.y);r21=2*(q.y*q.z+q.w*q.x)
    return min(p.position.z+r20*x+r21*y for x in (-.057,.057) for y in (-.153,.153))


from jar_navigation.safety import SUPPORT_X, SUPPORT_Y, SUPPORT_HALF_X, SUPPORT_HALF_Y


class EvalMission(Node):
    def __init__(self):
        super().__init__('eval_mission')
        self.declare_parameter('duration_s',240.)
        self.declare_parameter('report_path','~/physical_result.json')
        self.declare_parameter('trace_directory','~')
        self.declare_parameter('min_carry_wall_clearance_m',0.)
        self.declare_parameter('save_map_snapshots', False)
        self.trace_directory=Path(self.get_parameter('trace_directory').value).expanduser()
        self.map_directory = self.trace_directory / 'maps' if self.get_parameter('save_map_snapshots').value else None
        if self.map_directory is not None:
            self.map_directory.mkdir(exist_ok=True)
        self.map_checkpoints = iter((0, 10, 30, 60, 90, 120, 150, 180))
        self.next_map_checkpoint = next(self.map_checkpoints)
        self.last_map = None
        self.poses={}; self.attached={}; self.picked=set(); self.touches=set(); self.wall_hits=set(); self.qrs=set()
        self.start=None; self.end=None; self.terminal=None; self.speed=0.; self.robot=None; self.last_tick=None
        self.carry_wall_clearance={}
        self.finished=False; self.min_clearance={}; self.last_poses={}; self.events=[]
        self.self_filter={}
        self.support_stats={}; self.support_failures=set()
        self.accel=(0.,0.); self.last_velocity=None
        self.end_scans=0;self.end_before_delivery=False
        self.create_subscription(String,'/self_filter_status',lambda m:setattr(self,'self_filter',json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.overview=None; self.bridge=CvBridge()
        self.trace={}; self.trace_file=(self.trace_directory/'motion_trace.jsonl').open('w')
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.grid=None;self.saved_block=None
        self.static_map=None
        self.create_subscription(OccupancyGrid,'/map',self.static_map_cb,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda m:setattr(self,'grid',m),qos_profile_sensor_data)
        for topic,typ in [('/odom',Odometry),('/amcl_pose',PoseWithCovarianceStamped),('/motion_status',String),('/cmd_vel',Twist),('/cmd_vel_dock',Twist),('/cmd_vel_smoothed',Twist),('/joint_states',JointState),('/lifter_state',Int32)]:
            self.create_subscription(typ,topic,lambda m,t=topic:self.trace.update({t:m}),qos_profile_sensor_data)
        self.create_subscription(Image,'/overview',self.image_cb,qos_profile_sensor_data)
        self.camera_info_sub = self.create_subscription(CameraInfo, '/camera/camera_info',
                                                        self.save_camera_info, qos_profile_sensor_data)
        for r in ['rack_'+c for c in 'abcd']:
            self.create_subscription(PoseStamped,'/sim/'+r+'_pose',lambda m,r=r:self.pose_cb(m,r),10)
            self.create_subscription(String,'/sim/'+r+'_attached',lambda m,r=r:self.state_cb(m,r),10)
        self.create_subscription(PoseStamped,'/sim_gt_pose',self.robot_cb,10)
        self.create_subscription(Odometry,'/odom',lambda m:setattr(self,'speed',math.hypot(m.twist.twist.linear.x,m.twist.twist.linear.y)),10)
        self.create_subscription(String,'/mission_state',self.mission_cb,QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.2,self.tick)

    def now(self): return self.get_clock().now().nanoseconds*1e-9
    def image_cb(self,msg):
        self.overview=self.bridge.imgmsg_to_cv2(msg,'bgr8')
    def save_camera_info(self, msg):
        if not msg.k[0]:
            return
        data = dict(width=msg.width, height=msg.height, frame_id=msg.header.frame_id,
                    k=list(msg.k), d=list(msg.d), distortion_model=msg.distortion_model)
        (self.trace_directory / 'camera_info.json').write_text(json.dumps(data, indent=2))
        self.destroy_subscription(self.camera_info_sub)
    def wall(self,name,p,hx,hy):
        if self.start is None: return
        if any(x<=.001 or x>=3.019 or y<=.001 or y>=1.999 for x,y in corners(p,hx,hy)):
            self.wall_hits.add(name)
    def robot_cb(self,msg):
        self.robot=msg.pose; self.wall('robot',msg.pose,.1425,.128)
    def state_cb(self,msg,r):
        self.attached[r]=msg.data=='attached'
        if self.start is not None and self.attached[r]: self.picked.add(r)
    def static_map_cb(self,msg):
        self.static_map=dict(width=msg.info.width,height=msg.info.height,resolution=msg.info.resolution,
            origin=[msg.info.origin.position.x,msg.info.origin.position.y],
            cells_sha256=hashlib.sha256(bytes(v+1 for v in msg.data)).hexdigest())
        self.last_map = msg

    def save_map(self, name):
        if self.map_directory is None or self.last_map is None:
            return
        msg = self.last_map
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        q = msg.info.origin.orientation
        snapshot = dict(self.static_map, data=list(msg.data), map_stamp=stamp,
                        time=self.now(), mission_start=self.start,
                        origin_yaw=2 * math.atan2(q.z, q.w))
        (self.map_directory / f'{name}.json').write_text(json.dumps(snapshot))

    def pose_cb(self,msg,r):
        p=msg.pose; self.poses[r]=p; self.wall(r,p,.147/2,.366/2)
        if self.start is not None and self.attached.get(r) and p.position.z>.005:
            clearance=min(min(x,3.02-x,y,2.0-y) for x,y in corners(p,.147/2,.366/2))
            if r not in self.carry_wall_clearance or clearance<self.carry_wall_clearance[r]['clearance_m']:
                self.carry_wall_clearance[r]=dict(clearance_m=clearance,time=self.now())
        now=self.now(); previous=self.last_poses.get(r)
        speed=0.
        if previous and now>previous[0]: speed=math.hypot(p.position.x-previous[1],p.position.y-previous[2])/(now-previous[0])
        self.last_poses[r]=(now,p.position.x,p.position.y)
        if self.start is not None and r in self.picked and self.attached.get(r) and speed>.02:
            # Model origin is the leg bottom. Height above floor must stay >5 mm.
            clearance=lowest_leg(p)
            self.min_clearance[r]=min(self.min_clearance.get(r,100),clearance)
            if clearance<.005: self.touches.add(r)
            if self.robot is not None:
                q=self.robot.orientation
                yaw=2*math.atan2(q.z,q.w);c,s=math.cos(yaw),math.sin(yaw)
                dx=p.position.x-self.robot.position.x;dy=p.position.y-self.robot.position.y
                ex=c*dx+s*dy-SUPPORT_X;ey=-s*dx+c*dy-SUPPORT_Y
                tilt=math.acos(max(-1.,min(1.,1-2*(p.orientation.x**2+p.orientation.y**2))))
                margin=min(SUPPORT_HALF_X-abs(ex),SUPPORT_HALF_Y-abs(ey))-.001
                # Conservative load-line envelope, using measured acceleration.
                # 0.15 m exceeds |uniform rack COM - bearing plane| in this model.
                ax,ay=self.accel
                dynamic_margin=min(SUPPORT_HALF_X-abs(ex)-.15*abs(ax)/9.81,
                    SUPPORT_HALF_Y-abs(ey)-.15*abs(ay)/9.81)-.001
                stats=self.support_stats.setdefault(r,dict(samples=0,max_abs_x_m=0.,max_abs_y_m=0.,max_tilt_rad=0.,min_static_support_margin_m=1.,min_acceleration_support_margin_m=1.,max_acceleration_mps2=0.))
                stats['samples']+=1
                stats['max_abs_x_m']=max(stats['max_abs_x_m'],abs(ex))
                stats['max_abs_y_m']=max(stats['max_abs_y_m'],abs(ey))
                stats['max_tilt_rad']=max(stats['max_tilt_rad'],tilt)
                stats['min_static_support_margin_m']=min(stats['min_static_support_margin_m'],margin)
                stats['min_acceleration_support_margin_m']=min(stats['min_acceleration_support_margin_m'],dynamic_margin)
                stats['max_acceleration_mps2']=max(stats['max_acceleration_mps2'],math.hypot(ax,ay))
                if margin<.025 or dynamic_margin<.015 or tilt>math.radians(5):self.support_failures.add(r)

    def mission_cb(self,msg):
        event=json.loads(msg.data); self.events.append(event)
        if event['state'] in ('START','DELIVERED','DONE','FAILED') and self.overview is not None:
            cv2.imwrite(str(self.trace_directory/f'overview_{len(self.events)}_{event["state"]}.png'),self.overview)
        if event['state']=='START': self.start=event.get('camera_stamp',event['time'])
        if event['state']=='QR_CONFIRMED':
            self.qrs.add(event['code'])
            if event['code']=='END':
                self.end_scans+=1
                ready=len(self.poses)==4 and len(self.picked)==4 and all(
                    not self.attached.get(r,True) and abs(p.position.z)<.01 and
                    all(2.2<=x<=2.99 and .3<=y<=1.7 for x,y in corners(p,.147/2,.366/2)) for r,p in self.poses.items())
                if not ready:self.end_before_delivery=True
        if event['state'] in ('DONE','FAILED'):
            self.terminal=event['state']; self.end=self.now()
    def tick(self):
        now=self.now()
        if self.finished: return
        if (self.map_directory is not None and self.last_map is not None and self.start is not None
                and self.next_map_checkpoint is not None and now >= self.start + self.next_map_checkpoint):
            self.save_map(f'{self.next_map_checkpoint:03d}s')
            self.next_map_checkpoint = next(self.map_checkpoints, None)
        row={'time':now}
        odom=self.trace.get('/odom')
        if odom is not None:
            velocity=odom.twist.twist
            vx,vy,w=velocity.linear.x,velocity.linear.y,velocity.angular.z
            if self.last_velocity is not None:
                at,px,py=self.last_velocity;dt=now-at
                if .1<dt<1.:
                    self.accel=((vx-px)/dt-w*vy,(vy-py)/dt+w*vx)
            self.last_velocity=(now,vx,vy)
        row['acceleration_base_mps2']=self.accel
        row['racks']={name:[p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]
            for name,p in self.poses.items()}
        row['attached']=dict(self.attached)
        try:
            t=self.tf.lookup_transform('map','base_link',rclpy.time.Time()).transform
            q=t.rotation
            row['estimate']=[t.translation.x,t.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
        except TransformException:pass
        if self.events:row['mission_state']=self.events[-1]['state']
        for name,m in list(self.trace.items())+[('truth',self.robot)]:
            if m is None: continue
            if isinstance(m,(String,Int32)): row[name]=m.data
            elif isinstance(m,JointState): row[name]=list(m.position)
            elif isinstance(m,Twist): row[name]=[m.linear.x,m.linear.y,m.angular.z]
            else:
                p=m if name=='truth' else m.pose.pose
                row[name]=[p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w)]
        self.trace_file.write(json.dumps(row)+'\n'); self.trace_file.flush()
        if row.get('/motion_status')=='rotation_map_obstacle' and self.grid is not None and self.saved_block!=len(self.events):
            self.saved_block=len(self.events);g=self.grid
            snapshot=dict(trace=row,width=g.info.width,height=g.info.height,resolution=g.info.resolution,
                origin=[g.info.origin.position.x,g.info.origin.position.y],data=list(g.data))
            with (self.trace_directory/f'blocked_costmap_{len(self.events)}.json').open('w') as f:json.dump(snapshot,f)
        if self.end is not None and now-self.end>.8: self.finish()
        elif self.start is not None and now-self.start>self.get_parameter('duration_s').value: self.finish()
    def finish(self):
        self.finished=True; delivered=[]; rows={}
        self.save_map('final')
        for r,p in self.poses.items():
            inside=all(2.2<=x<=2.99 and .3<=y<=1.7 for x,y in corners(p,.147/2,.366/2))
            ok=inside and r in self.picked and not self.attached.get(r,True) and abs(p.position.z)<.01
            if ok: delivered.append(r)
            rows[r]=dict(x=p.position.x,y=p.position.y,z=p.position.z,delivered=ok,attached=self.attached.get(r),min_transport_clearance=self.min_clearance.get(r))
        elapsed=None if self.start is None else (self.end or self.now())-self.start
        qr_ok=all(any(code.startswith('RACK'+c+'_') for code in self.qrs) for c in 'ABCD') and 'END' in self.qrs
        success=(not self.support_failures and len(self.support_stats)==4 and all(s['samples']>=20 for s in self.support_stats.values()) and self.terminal=='DONE' and len(delivered)==4 and not self.touches and not self.wall_hits and elapsed is not None and elapsed<=180 and qr_ok and self.end_scans==1 and not self.end_before_delivery)
        report=dict(success=success,terminal=self.terminal,elapsed_s=elapsed,delivered=delivered,wall_contacts=sorted(self.wall_hits),floor_touches=sorted(self.touches),confirmed_qr=sorted(self.qrs),racks=rows,
                    support_geometry=self.support_stats,support_failures=sorted(self.support_failures),support_check_scope="Uniform simulated rack COM projection inside STEP bearing envelope; fixed attachment does not validate friction, payload distribution or real tipping dynamics",end_scan_count=self.end_scans,end_before_delivery=self.end_before_delivery,self_filter=self.self_filter,static_map=self.static_map)
        min_clearance=self.get_parameter('min_carry_wall_clearance_m').value
        report['min_carry_wall_clearance_m']=min_clearance
        report['carry_wall_clearance']=self.carry_wall_clearance
        if min_clearance>0:
            report['wall_clearance_pass']=len(self.carry_wall_clearance)==4 and all(
                item['clearance_m']>=min_clearance for item in self.carry_wall_clearance.values())
            report['success']=success and report['wall_clearance_pass']
        path=os.path.expanduser(self.get_parameter('report_path').value)
        with open(path,'w') as f: json.dump(report,f,indent=2)
        if rclpy.ok(): self.get_logger().info('PHYSICAL_RESULT '+json.dumps(report))


def main(args=None):
    rclpy.init(args=args); n=EvalMission()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    except RCLError:
        if rclpy.ok(): raise
    finally:
        if not n.finished: n.finish()
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
