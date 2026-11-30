"""Opt-in ROS2/V8 adapter. Default observe mode never publishes actuator commands.

This module is imported only when explicitly requested, not by offline tools.
"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import time

from .geometry import Pose,Velocity,Box,boxes_touch,integrate,wrap,scan_point_in_map
from .feedback import lift_complete,lift_settled,qr_matches,localization_covariance_ok,LIFT_UP,LIFT_DOWN
from .world import World
from .near_field import NearBodyEchoGate


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=Path(__file__).resolve().parents[1]/'config')
    parser.add_argument('--output',type=Path,default=Path.home()/'jar_runs/auto_v2')
    parser.add_argument('--execute',action='store_true',help='Opt in to future real hardware operation; never used by offline validation')
    parser.add_argument('--test-stage',choices=['prepare','start','rack_a','full'],default='full',help='Limit an explicitly enabled hardware test')
    parser.add_argument('--watch-pid',type=int,action='append',default=[],help='Owned platform/recorder process; fail if it exits')
    args=parser.parse_args(argv)
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.time import Time
        from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
        from geometry_msgs.msg import Twist,PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry,OccupancyGrid
        from sensor_msgs.msg import LaserScan,Image
        from std_msgs.msg import Bool,Int32,String
        from std_srvs.srv import Trigger,Empty
        from tf2_ros import Buffer,TransformListener
    except ImportError as exc:
        raise SystemExit('ROS 2 Jazzy environment is unavailable. Use offline --plan/--simulate on this computer.') from exc
    from .hardware.rack_fit import fit_rack
    from .hardware.start_fit import fit_start_observations
    from .mission import Mission

    world=World(args.config)
    echo_gate=NearBodyEchoGate.from_file(args.config/'near_body_echo_gate.json')
    args.output.mkdir(parents=True,exist_ok=True)

    class Adapter(Node):
        mode='hardware'
        def __init__(self):
            super().__init__('auto_v2_control')
            self.execute=args.execute;self.odom=None;self.odom_at=-math.inf
            self.scan=None;self.scan_at=-math.inf;self.raw=deque(maxlen=8)
            self.sample={};self.sample_at=-math.inf;self.camera_at=-math.inf
            self.amcl=None;self.amcl_at=-math.inf;self.wall_map=None
            self.estop=False;self.manual=False;self.ready=False;self.entered=None
            self.loaded=False;self.carried=None;self.obstacles=dict(world.initial);self.leg_only=None
            self.qr={};self.active=False;self.last_command=Velocity();self.map_cache=None
            self.rack_acquired=False;self.update_future=None;self.next_update=0.
            self.localization_seeded=False;self.lifter_state=(None,-math.inf)
            self.tf=Buffer();self.listener=TransformListener(self.tf,self)
            self.cmd=self.create_publisher(Twist,'/cmd_vel_dock',10)
            self.owner=self.create_publisher(String,'/motion_source',10)
            self.payload=self.create_publisher(Bool,'/payload_loaded',10)
            self.lifter=self.create_publisher(Int32,'/lifter_command',10)
            latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.initial=self.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
            self.state_pub=self.create_publisher(String,'/mission_state',QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.end_gate=self.create_publisher(Bool,'/qr_end_enabled',latched)
            self.known=self.create_publisher(OccupancyGrid,'/known_obstacle_map',latched)
            self.nomotion=self.create_client(Empty,'/request_nomotion_update')
            self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
            self.create_subscription(LaserScan,'/scan_filtered',self.on_scan,qos_profile_sensor_data)
            self.create_subscription(LaserScan,'/scan',self.on_raw,qos_profile_sensor_data)
            self.create_subscription(Image,'/camera/image_raw',lambda msg:setattr(self,'camera_at',time.monotonic()),qos_profile_sensor_data)
            self.create_subscription(String,'/v8_status',self.on_status,10)
            self.create_subscription(Int32,'/lifter_state',lambda m:setattr(self,'lifter_state',(int(m.data),self.now())),10)
            self.create_subscription(String,'/qr_observation',self.on_qr,10)
            self.create_subscription(Bool,'/emergency_stop',lambda m:setattr(self,'estop',m.data),10)
            self.create_subscription(Bool,'/teleop_active',lambda m:setattr(self,'manual',self.manual or m.data),10)
            self.create_subscription(OccupancyGrid,'/map',lambda m:setattr(self,'wall_map',m),latched)
            self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',self.on_amcl,latched)
            if self.execute:self.create_service(Trigger,'/auto_v2/enter',self.enter)
            self.create_timer(.1,self.heartbeat)
            self.log=(args.output/'events.jsonl').open('a',encoding='utf-8')

        @staticmethod
        def stamp(message):return message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        def now(self):return time.monotonic()
        def ros_now(self):return self.get_clock().now().nanoseconds*1e-9
        def on_odom(self,msg):self.odom=msg;self.odom_at=self.now()
        def on_scan(self,msg):self.scan=msg;self.scan_at=self.now()
        def on_raw(self,msg):
            if not self.raw or self.stamp(msg)>self.stamp(self.raw[-1]):self.raw.append(msg)
        def on_amcl(self,msg):self.amcl=msg;self.amcl_at=self.now()
        def on_status(self,msg):
            try:self.sample=json.loads(msg.data);self.sample_at=self.now()
            except (ValueError,TypeError):pass
        def on_qr(self,msg):
            try:
                item=json.loads(msg.data)
                if isinstance(item.get('code'),str) and math.isfinite(float(item['stamp'])):
                    self.qr[item['code']]=(float(item['stamp']),self.now())
            except (ValueError,TypeError,KeyError):pass

        def poll(self,duration):
            until=self.now()+duration
            while self.now()<until:
                if not rclpy.ok():raise RuntimeError('ROS shutdown')
                rclpy.spin_once(self,timeout_sec=min(.01,max(0.,until-self.now())))
                if self.estop or self.manual:
                    self.stop();raise RuntimeError('Emergency stop or manual takeover')

        def health(self,drive=True):
            now=self.now();s=self.sample
            for process_id in args.watch_pid:
                try:os.kill(process_id,0)
                except ProcessLookupError as exc:raise RuntimeError(f'Platform/recorder process exited: {process_id}') from exc
            if now-self.sample_at>.75:raise RuntimeError('Stale V8 feedback')
            if s.get('motor_fault') or s.get('motor_fault_latched') or s.get('lift_fault'):
                raise RuntimeError('Hardware fault: '+json.dumps(s.get('motor_fault_detail') or s))
            if s.get('calibrated_mask')!=15 or s.get('calibrating'):raise RuntimeError('Wheel calibration incomplete')
            if now-self.odom_at>.5 or now-self.scan_at>.5:raise RuntimeError('Stale odometry/filtered laser')
            if not 0<=self.ros_now()-self.stamp(self.odom)<=.5:raise RuntimeError('Odometry timestamp is stale or in the future')
            if self.scan is None or not 0<=self.ros_now()-self.stamp(self.scan)<=.5:
                raise RuntimeError('Laser timestamp is stale or in the future')
            if sum(not math.isnan(value) for value in self.scan.ranges)<10:raise RuntimeError('No usable laser coverage')
            if self.estop or self.manual:raise RuntimeError('Emergency stop or manual takeover')
            if drive and (not s.get('drive_ready') or s.get('lift_pending')):raise RuntimeError('Drive not ready or lift pending')

        def require_localization(self):
            self.health()
            if self.amcl is None or self.now()-self.amcl_at>1.:raise RuntimeError('Stale AMCL estimate')
            covariance=self.amcl.pose.covariance
            if not localization_covariance_ok(covariance):
                raise RuntimeError('AMCL uncertainty exceeds release/navigation bound')
            return self.pose()

        def pose_at(self,stamp=None):
            t=self.tf.lookup_transform('map','base_link',Time() if stamp is None else Time.from_msg(stamp)).transform
            q=t.rotation
            return Pose(t.translation.x,t.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))

        def pose(self):
            self.health()
            transform=self.tf.lookup_transform('map','base_link',Time())
            age=self.ros_now()-transform.header.stamp.sec-transform.header.stamp.nanosec*1e-9
            if not -.05<=age<=.35:raise RuntimeError('Stale map/base_link transform')
            return self.pose_at()

        def odometry_pose_at(self,stamp=None):
            t=self.tf.lookup_transform('odom','base_link',Time() if stamp is None else Time.from_msg(stamp)).transform
            q=t.rotation
            return Pose(t.translation.x,t.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))

        def velocity(self):
            if self.odom is None:raise RuntimeError('Missing odometry')
            t=self.odom.twist.twist
            return Velocity(t.linear.x,t.linear.y,t.angular.z)

        def command(self,velocity):
            if not self.execute:raise RuntimeError('Observe mode cannot command hardware')
            if not velocity.valid():raise RuntimeError('Invalid command')
            self.active=velocity.linear>0 or abs(velocity.yaw)>0
            self.last_command=velocity
            self.owner.publish(String(data='dock'))
            message=Twist();message.linear.x=velocity.x;message.linear.y=velocity.y;message.angular.z=velocity.yaw
            self.cmd.publish(message)

        def stop(self):
            self.active=False;self.last_command=Velocity()
            if self.execute and rclpy.ok():
                self.cmd.publish(Twist());self.owner.publish(String(data='stop'))

        def set_payload(self,value):
            self.loaded=value
            if self.execute:self.payload.publish(Bool(data=value))

        def set_obstacles(self,obstacles,leg_only,loaded,carried):
            if self.leg_only!=leg_only:self.rack_acquired=False
            self.obstacles=dict(obstacles);self.leg_only=leg_only
            self.loaded=loaded;self.carried=carried;self.map_cache=None
            self.publish_map()

        def publish_map(self):
            if not self.execute or self.wall_map is None:return
            if self.map_cache is None:
                grid=world.grid.copy();r=world.resolution;ox,oy=world.origin
                for key,pose in self.obstacles.items():
                    shapes=world.legs(pose) if key==self.leg_only else [Box(pose,*world.rack_half)]
                    for shape in shapes:
                        radius=math.hypot(shape.hx,shape.hy)+r
                        for j in range(max(0,int((shape.pose.y-radius-oy)/r)),min(world.height,int((shape.pose.y+radius-oy)/r)+1)):
                            for i in range(max(0,int((shape.pose.x-radius-ox)/r)),min(world.width,int((shape.pose.x+radius-ox)/r)+1)):
                                cell=Box(Pose(ox+(i+.5)*r,oy+(j+.5)*r,0),r/2,r/2)
                                if boxes_touch(cell,shape):grid[j,i]=100
                self.map_cache=grid.astype(int).ravel().tolist()
            msg=OccupancyGrid();msg.header.frame_id='map';msg.header.stamp=self.get_clock().now().to_msg()
            msg.info=self.wall_map.info;msg.data=self.map_cache
            self.known.publish(msg)

        def heartbeat(self):
            if not self.execute:return
            self.publish_map();self.payload.publish(Bool(data=self.loaded))
            # Request real scan matching while stopped as well; keep AMCL freshness
            # based on new observations rather than merely relabeling old TF data.
            if self.localization_seeded and self.now()>=self.next_update and self.nomotion.service_is_ready() and (self.update_future is None or self.update_future.done()):
                self.update_future=self.nomotion.call_async(Empty.Request());self.next_update=self.now()+.5
            # Never refresh a motion command from this timer. A stalled controller
            # must expire at the existing supervisor/bridge command watchdog.

        def event(self,value):
            self.get_logger().info(json.dumps(value,ensure_ascii=False))
            self.log.write(json.dumps(value,ensure_ascii=False)+'\n');self.log.flush()
            if self.execute:
                self.state_pub.publish(String(data=json.dumps(value)))
                if value['state']=='FINISH_SCAN':self.end_gate.publish(Bool(data=True))

        def enter(self,request,response):
            try:
                if not self.execute or not self.ready or self.entered is not None:raise RuntimeError('No prepared V2 session')
                self.health()
                if self.velocity().linear>.01 or abs(self.velocity().yaw)>.03:raise RuntimeError('Put down the robot and wait until stopped')
                self.entered=self.ros_now();self.ready=False
                response.success=True;response.message='V2 entry accepted; see preparation terminal'
            except Exception as exc:response.success=False;response.message=str(exc)
            return response

        def prepare(self,expected):
            self.stop();deadline=self.now()+60.;last_error='No device messages'
            while self.now()<deadline:
                self.poll(.05)
                if self.sample.get('motor_fault') or self.sample.get('motor_fault_latched') or self.sample.get('lift_fault'):
                    raise RuntimeError('Hardware fault at startup: '+json.dumps(self.sample))
                try:
                    # The lift may inhibit driving until this initialization.
                    # Require healthy fresh feedback, then let the correlated
                    # lift completion receipt establish drive readiness.
                    self.health(drive=False)
                    if self.wall_map is None:raise RuntimeError('Waiting for the active map')
                    if not self.nomotion.service_is_ready():raise RuntimeError('Waiting for AMCL service')
                    if self.now()-self.camera_at>1.5:raise RuntimeError('Waiting for a fresh camera frame')
                    break
                except RuntimeError as exc:last_error=str(exc)
            else:raise RuntimeError('Device startup timed out: '+last_error)
            if self.wall_map is None:raise RuntimeError('Missing map')
            msg=self.wall_map
            if (msg.header.frame_id!='map' or (msg.info.width,msg.info.height)!=(world.width,world.height)
                or abs(msg.info.resolution-world.resolution)>1e-6
                or abs(msg.info.origin.position.x-world.origin[0])>1e-6
                or abs(msg.info.origin.position.y-world.origin[1])>1e-6
                or list(msg.data)!=world.grid.astype(int).ravel().tolist()):raise RuntimeError('Active ROS map differs from surveyed map')
            self.set_payload(False);self.end_gate.publish(Bool(data=False));self.lift(LIFT_DOWN)
            self.ready=True

        def wait_entry(self):
            while self.entered is None:self.poll(.05);self.health()

        def localize_start(self,expected):
            self.raw.clear();deadline=self.now()+4.
            while self.now()<deadline:
                self.poll(.05);self.health()
                frames=[m for m in self.raw if self.stamp(m)>self.entered and 0<=self.ros_now()-self.stamp(m)<=.8]
                if len(frames)>=5:break
            else:raise RuntimeError('Not enough fresh infield laser frames')
            self.mount=self.laser_mount(frames[-1].header.frame_id)
            measured=Pose.of(fit_start_observations(frames[-5:],self.mount,world.model['start_nominal']))
            self.event(dict(state='V2_START_MEASURED',time=self.now(),pose=measured.values()))
            nominal=Pose.of(world.model['start_nominal'])
            if measured.distance(nominal)>.18 or abs(wrap(measured.yaw-nominal.yaw))>math.radians(15):raise RuntimeError('START placement outside 18 cm/15 degrees')
            msg=PoseWithCovarianceStamped();msg.header.frame_id='map';msg.header.stamp=self.get_clock().now().to_msg()
            # Seed at a timestamp actually covered by the odometry TF buffer.
            refresh=self.now()+.8
            while self.now()<refresh:
                self.poll(.025)
                try:
                    odom_tf=self.tf.lookup_transform('odom','base_link',Time())
                    stamp=odom_tf.header.stamp
                    if 0<=self.ros_now()-stamp.sec-stamp.nanosec*1e-9<=.25:
                        msg.header.stamp=stamp;break
                except Exception:continue
            else:raise RuntimeError('Fresh odometry TF required to seed START')
            msg.pose.pose.position.x=measured.x;msg.pose.pose.position.y=measured.y
            msg.pose.pose.orientation.z=math.sin(measured.yaw/2);msg.pose.pose.orientation.w=math.cos(measured.yaw/2)
            msg.pose.covariance[0]=msg.pose.covariance[7]=.0004;msg.pose.covariance[35]=.0025
            sent=self.ros_now();sent_wall=self.now();self.initial.publish(msg);self.localization_seeded=True
            deadline=self.now()+5.;last_error='No new AMCL observation'
            while self.now()<deadline:
                self.poll(.05);self.health()
                if self.amcl is None or self.amcl_at<=sent_wall or self.stamp(self.amcl)<=sent:continue
                try:
                    transform=self.tf.lookup_transform('map','base_link',Time())
                    tf_stamp=transform.header.stamp.sec+transform.header.stamp.nanosec*1e-9
                    if tf_stamp<=sent:continue
                    pose=self.require_localization()
                    if pose.distance(measured)<=.065 and abs(wrap(pose.yaw-measured.yaw))<=.075:
                        # A first AMCL transform may be newer than the last laser
                        # frame. Stay stopped until a new frame has exact-time TF.
                        self.pose_at(self.scan.header.stamp)
                        return pose
                    last_error=f'AMCL/TF pose={pose.values()} disagrees with laser={measured.values()}'
                except Exception as exc:last_error=str(exc)
            raise RuntimeError('New AMCL/TF did not confirm measured START: '+last_error)

        def laser_mount(self,frame):
            t=self.tf.lookup_transform('base_link',frame,Time()).transform;q=t.rotation
            return t.translation.x,t.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

        def rack_observation(self,expected,prior):
            scan=self.scan
            if self.ros_now()-self.stamp(scan)>.25:raise RuntimeError('Rack scan older than 250 ms')
            at_scan=self.pose_at(scan.header.stamp)
            fit=fit_rack(scan,self.laser_mount(scan.header.frame_id),at_scan.relative(prior).values(),
                         world.leg_x,world.leg_y,world.leg_radius,tracking=self.rack_acquired,tolerance=.025)
            if fit is None:raise RuntimeError('Laser rack fit missing')
            self.rack_acquired=True
            # Move the scan-time rack estimate into the current base frame.
            observed=self.pose().relative(at_scan.compose(Pose.of(fit)))
            return observed,self.stamp(scan)

        def guard_scan(self,pose,command,loaded,carried):
            if command.linear<1e-5 and abs(command.yaw)<1e-5:return
            scan=self.scan;mount=self.laser_mount(scan.header.frame_id)
            present=world.footprint(pose,loaded,carried,margin=0.)
            horizon=max(.25,.15+command.linear/(2*.15),.15+abs(command.yaw)/(2*.45))
            swept=[]
            for i in range(1,7):swept.extend(world.footprint(integrate(pose,command,horizon*i/6),loaded,carried))
            scan_odometry=self.odometry_pose_at(scan.header.stamp)
            current_odometry=self.odometry_pose_at()
            for i,distance in enumerate(scan.ranges):
                if not math.isfinite(distance) or not scan.range_min<=distance<=scan.range_max:continue
                angle=scan.angle_min+i*scan.angle_increment+mount[2]
                bx,by=mount[0]+distance*math.cos(angle),mount[1]+distance*math.sin(angle)
                if echo_gate.contains(bx,by,distance):continue
                point=scan_point_in_map(Pose(bx,by,0),scan_odometry,current_odometry,pose)
                shape=Box(point,.003,.003)
                if any(boxes_touch(shape,box) for box in present):continue
                if any(boxes_touch(shape,box) for box in swept):
                    local=pose.relative(point)
                    raise RuntimeError(f'LIVE_SCAN_OBSTACLE: base_xy=({local.x:.4f},{local.y:.4f}), laser_range={distance:.4f} m')

        def lift(self,angle):
            if not self.execute:raise RuntimeError('Observe mode cannot issue lift commands')
            self.stop();self.health(drive=False);s=self.sample
            # 新桥带指令序号时用序号回执；当前V8桥没有序号，就用 /lifter_state 稳定角回执。
            correlated='lift_command_seq' in s
            session=s.get('lift_session_id');seq=s['lift_command_seq']+1 if correlated else None
            self.event(dict(state='LIFT_COMMAND',time=self.now(),angle=angle,
                            receipt='sequence' if correlated else 'lifter_state',from_angle=s.get('angle')))
            sent=self.now();self.lifter.publish(Int32(data=angle));deadline=sent+8.
            while self.now()<deadline:
                self.poll(.05)
                # The base is inhibited and held at zero during servo motion.
                # Firmware may pause odometry while moving the servo; require
                # fresh correlated completion plus recovered odometry to leave.
                if self.sample.get('motor_fault') or self.sample.get('motor_fault_latched') or self.sample.get('lift_fault'):
                    raise RuntimeError('Hardware fault while lifting: '+json.dumps(self.sample))
                if (self.sample_at>sent and self.now()-self.sample_at<=.5
                    and self.now()-self.odom_at<=.5
                    and (lift_complete(self.sample,session,seq,angle) if correlated
                         else lift_settled(self.sample,self.lifter_state,angle,sent,self.now()))):return
            raise RuntimeError(f'LIFT_RECEIPT_TIMEOUT: session={session}, seq={seq}, angle={angle}, status={self.sample}')

        def confirm_qr(self,expected,timeout):
            self.stop();since=self.ros_now();deadline=math.inf if timeout is None else self.now()+timeout
            while self.now()<deadline:
                self.poll(.05);self.health()
                if self.now()-self.camera_at>1.5:raise RuntimeError('Camera stream is stale while waiting for QR')
                codes=[code for code,(stamp,received) in self.qr.items() if stamp>since+.2
                       and 0<=self.ros_now()-stamp<.5 and self.now()-received<.5 and qr_matches(code,expected)]
                if len(codes)>1:raise RuntimeError('Ambiguous target QR codes')
                if codes:return codes[0]
            raise RuntimeError('QR_TIMEOUT: '+expected)

    rclpy.init();adapter=Adapter()
    try:
        if not args.execute:
            adapter.get_logger().info('OBSERVE ONLY: no motion, lift, ownership, payload, or mission-state publications')
            while rclpy.ok():adapter.poll(.2)
        else:
            runner=Mission(world,adapter)
            if args.test_stage in ('full','rack_a'):
                result=runner.run(stop_after='A' if args.test_stage=='rack_a' else None)
                filename='mission_result.json' if args.test_stage=='full' else 'test_result.json'
            else:
                filename='test_result.json'
                try:
                    if args.test_stage=='prepare':
                        adapter.prepare(world)
                        runner.state('V2_PREPARE_TEST_PASSED')
                    else:runner.start_sequence()
                    result=dict(success=True,test_stage=args.test_stage,stage_passed=True,
                                mission_completed=False,carrying=runner.loaded,events=runner.events,
                                reason=None,evidence='live sensor observations')
                except (Exception,KeyboardInterrupt) as exc:
                    runner.state('FAILED',reason=f'{type(exc).__name__}: {exc}')
                    result=dict(success=False,test_stage=args.test_stage,stage_passed=False,
                                mission_completed=False,carrying=runner.loaded,events=runner.events,
                                reason=f'{type(exc).__name__}: {exc}',evidence='live sensor observations')
                finally:adapter.stop()
            (args.output/filename).write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
            if not result['success']:raise SystemExit(1)
    except KeyboardInterrupt:
        adapter.stop()
    finally:
        adapter.stop();adapter.log.close();adapter.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
