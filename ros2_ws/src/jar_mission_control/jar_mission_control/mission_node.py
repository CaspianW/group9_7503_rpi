"""Bounded QR-confirmed overhead-rack mission, shared by Pi and Gazebo.

Only measured odometry, AMCL/TF, camera observations and lift feedback drive
the mission. Gazebo ground truth is reserved for independent evaluation.
"""
import json
import copy
import math
import os
from statistics import median
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter_client import AsyncParameterClient
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import ChangeState, GetState
from std_msgs.msg import String, Int32, Bool
from std_srvs.srv import Empty, Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from jar_navigation.safety import rack_overlay, circle_overlay, front_wall_pose, base_for_rack, SUPPORT_X, SUPPORT_Y, release_exit_clear, swept_collision, grid_collision, translation_observed, rack_entry_clear
from jar_navigation.pickup_order import pickup_order
from jar_mission_control.localization_quality import localization_quality
from jar_mission_control.drop_wall_pose import two_wall_pose
from jar_mission_control.online_mapping import align_mission, approach_waypoint
from jar_mission_control.rack_lidar import fit_rack, advance_rack_prior


def feedback_time(node):
    return node.now() if node.p.get('sim_mode',False) else time.monotonic()


def odom_stale(node):
    if node.odom is None:return True
    if node.p.get('sim_mode',False):
        stamp=node.odom.header.stamp
        age=node.now()-(stamp.sec+stamp.nanosec*1e-9)
        return not 0 <= age <= .5
    return time.monotonic()-node.odom_at>.5


def wall_scale(p):
    return p.get('sim_wall_timeout_scale',10.) if p.get('sim_mode',False) else 1.


def wrap(a): return math.atan2(math.sin(a),math.cos(a))
def clamp(v,limit): return max(-limit,min(limit,v))


class MissionError(RuntimeError): pass
class MissionTimeout(MissionError): pass
class LocalizationUnavailable(MissionError): pass
class QrNotObserved(MissionError): pass
class DropLaneBlocked(MissionError): pass


class MissionNode(Node):
    blue_dock_guard_supported = True
    blue_fixed_route = None

    def __init__(self):
        super().__init__('mission_control')
        defaults=dict(sim_mode=False,lidar_mode='full',allow_lateral_motion=True,front_lateral_speed=.12,map_frame='map',game_duration_s=180.,
            online_slam=False,start_at_known_pose=False,
            behavior_tree=os.path.join(get_package_share_directory('jar_navigation'),'config','navigate_position.xml'),
            use_drop_wall_localization=False,drop_wall_offset=3.02,end_wall_normal_yaw=0.,
            online_drop_wall_localization=False,online_drop_field_width_m=2.,
            online_drop_stage_in_aisle=False,
            direct_drop_navigation=True,release_in_region=False,drop_position_tolerance_m=.03,drop_max_xy_sigma_m=.03,drop_max_yaw_sigma_rad=.08,
            drop_max_amcl_age_s=1.,schedule_turn_cost_m_per_rad=.35,
            use_rack_localization_map=True,rack_leg_x=.057,rack_leg_y=.153,rack_leg_radius=.008,
            rack_docking_source='camera',rack_lidar_closed_loop=False,rack_dock_use_odom_finish=False,rack_dock_require_live_clearance=False,rack_fit_tolerance=.016,
            wait_for_start_command=False,start_qr_fallback_s=0.,reset_start_on_command=False,refresh_amcl_on_start=False,nav_timeout_s=40.,qr_timeout_s=5.,qr_search_timeout_s=1.,qr_stale_s=.5,boot_timeout_s=90.,sim_wall_timeout_scale=10.,
            dock_distance=.46,exit_distance=.34,require_lift_feedback=True,require_verified_lift=False,camera_x=.1325,camera_y=0.,qr_face_offset=.076,
            lifter_down_angle=0,lifter_contact_angle=57,lifter_up_angle=90,lift_timeout_s=6.,
            start_pose=[.26,1.06,math.pi/4],use_start_exit_pose=False,start_exit_pose=[0.,0.,0.],
            rack_a_view_left_m=0.,rack_dock_view_left_m=[0.,0.,0.,0.],rack_qr_view_distance_m=0.,rack_qr_view_left_m=[0.,0.,0.,0.],
            rack_qr_face_on=False,rack_qr_require_expected=False,rack_qr_view_xy=[0.]*8,rack_dock_view_xy=[0.]*8,rack_dock_refine_xy=[0.]*8,drop_stage_xy=[0.]*8,
            start_departure_xy=[0.,0.],start_obstacle_circle=[0.,0.,0.],
            drop_region=[0.,0.,0.,0.],exit_obstacle_circle=[0.,0.,0.],
            end_pose=[2.65,1.,0.],end_view_pose=[2.50,1.,0.],
            rack_names=['A','B','C','D'],rack_qr_prefixes=['RACKA_','RACKB_','RACKC_','RACKD_'],
            pickup_order='',blue_fixed_route_file='',blue_allow_current_rack_prefixes=False,
            rack_codes=['','','',''],rack_x=[1.08,1.68,1.88,1.18],rack_y=[1.62,.31,1.47,.61],
            rack_yaw=[0.,0.,0.,math.pi],drop_x=[2.72,2.72,2.37,2.37],drop_y=[.55,1.45,1.45,.55],
            drop_yaw=[math.pi]*4,report_path='~/mission_result.json')
        for k,v in defaults.items(): self.declare_parameter(k,v)
        self.p={k:self.get_parameter(k).value for k in defaults}
        self.blue_start_gate_open = False
        if self.p['blue_fixed_route_file']:
            from .blue_fixed_route import load_blue_fixed_route
            self.blue_fixed_route = load_blue_fixed_route(self.p['blue_fixed_route_file'])
        if self.p['online_drop_stage_in_aisle'] and self.p['online_slam'] and (
                not self.p['online_drop_wall_localization'] or not self.p['allow_lateral_motion']):
            raise ValueError('Aisle staging requires supervised lateral motion and wall-verified unloading')
        if not -.10 <= self.p['rack_a_view_left_m'] <= .10:
            raise ValueError('rack_a_view_left_m must be between -0.10 and 0.10 m')
        if len(self.p['rack_dock_view_left_m'])!=len(self.p['rack_names']) or not all(
                math.isfinite(v) and abs(v)<=.10 for v in self.p['rack_dock_view_left_m']):
            raise ValueError('rack_dock_view_left_m must provide one offset within 0.10 m per rack')
        if not 0. <= self.p['rack_qr_view_distance_m'] <= 1.:
            raise ValueError('rack_qr_view_distance_m must be between 0 and 1 m')
        if len(self.p['rack_qr_view_left_m'])!=len(self.p['rack_names']) or not all(
                math.isfinite(v) and abs(v)<=.4 for v in self.p['rack_qr_view_left_m']):
            raise ValueError('rack_qr_view_left_m must provide one offset within 0.4 m per rack')
        circle=self.p['exit_obstacle_circle']
        if len(circle)!=3 or not all(math.isfinite(v) for v in circle) or circle[2]<0:
            raise ValueError('exit_obstacle_circle must be finite x,y and nonnegative radius')
        circle=self.p['start_obstacle_circle']
        if len(circle)!=3 or not all(math.isfinite(v) for v in circle) or not 0<=circle[2]<=.3:
            raise ValueError('start_obstacle_circle requires finite x,y and radius in [0, 0.3]')
        if circle[2]>0 and self.p['online_slam']:
            raise ValueError('start_obstacle_circle uses the surveyed prior-map frame')
        region=self.p['drop_region']
        if len(region)!=4 or not all(math.isfinite(v) for v in region) or (
                any(region) and not (region[0]<region[1] and region[2]<region[3])):
            raise ValueError('drop_region must be zero or ordered xmin,xmax,ymin,ymax')
        if not 0.<self.p['drop_position_tolerance_m']<=.10:
            raise ValueError('drop_position_tolerance_m must be in (0, 0.10] m')
        if self.p['online_drop_wall_localization'] and self.p['online_slam']:
            if not all(math.isfinite(self.p[k]) and self.p[k]>0
                       for k in ('drop_wall_offset','online_drop_field_width_m')):
                raise ValueError('Online wall release requires valid surveyed wall dimensions')
            self.drop_field_start=tuple(self.p['start_pose'])
        if self.p['use_start_exit_pose'] and (len(self.p['start_exit_pose'])!=3
                or not all(math.isfinite(v) for v in self.p['start_exit_pose'])):
            raise ValueError('start_exit_pose must contain finite x, y and yaw')
        self.mission_aligned = not self.p['online_slam']
        if self.p['rack_docking_source'] not in ('camera', 'lidar'):
            raise ValueError('rack_docking_source must be camera or lidar')
        if self.p['rack_docking_source'] == 'lidar':
            if self.p['lidar_mode'] != 'full':
                raise ValueError('Lidar rack docking requires full scans')
            if not all(math.isfinite(self.p[key]) and self.p[key] > 0
                       for key in ('rack_leg_x', 'rack_leg_y', 'rack_leg_radius')):
                raise ValueError('Lidar rack docking requires measured positive leg dimensions')
        if self.p['online_slam'] and (not self.p['start_at_known_pose'] or self.p['lidar_mode']!='full'
                                     or self.p['use_drop_wall_localization'] or not self.p['direct_drop_navigation']):
            raise ValueError('Online mission requires confirmed start_pose, full lidar and direct drop navigation without AMCL wall reset')
        for key in ('drop_max_xy_sigma_m','drop_max_yaw_sigma_rad','drop_max_amcl_age_s'):
            if not math.isfinite(self.p[key]) or self.p[key] <= 0:
                raise ValueError(key+' must be finite and positive')
        if not 0. < self.p['front_lateral_speed'] <= .12:
            raise ValueError('front_lateral_speed must be in (0, 0.12] m/s')
        if not .6 <= self.p['qr_search_timeout_s'] <= self.p['qr_timeout_s']:
            raise ValueError('qr_search_timeout_s must be between 0.6 and qr_timeout_s')
        n=len(self.p['rack_names'])
        for key in ('rack_qr_view_xy','rack_dock_view_xy','rack_dock_refine_xy','drop_stage_xy'):
            values=self.p[key]
            if len(values)!=2*n or not all(math.isfinite(v) for v in values):
                raise ValueError(key+' must contain one finite x,y pair per rack; 0,0 uses the default')
            if any(values) and self.p['online_slam']:
                raise ValueError(key+' uses the surveyed map frame and requires prior-map navigation')
        if self.p['release_in_region'] and not any(self.p['drop_region']):
            raise ValueError('Region release requires a destination region')
        for k in ('rack_qr_prefixes','rack_codes','rack_x','rack_y','rack_yaw','drop_x','drop_y','drop_yaw'):
            if len(self.p[k])!=n: raise ValueError('Mismatched mission array: '+k)
        if len(set(self.p['rack_names']))!=n: raise ValueError('Duplicate rack names')
        self.nav=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.amcl_parameters=AsyncParameterClient(self,'amcl');self.amcl_saved=None
        self.amcl_update=self.create_client(Empty,'/request_nomotion_update')
        localizer = 'slam_toolbox' if self.p['online_slam'] else 'amcl'
        self.lifecycle={name:self.create_client(GetState,'/'+name+'/get_state') for name in (localizer,'controller_server','planner_server','bt_navigator','velocity_smoother')}
        # Nav2's lifecycle manager aborts the whole bringup when one get_state or
        # change_state reply is lost, and it never retries. Keep transition clients
        # for the prior-map stack so the boot gate can finish the bringup itself.
        self.recovery_order=([] if self.p['online_slam'] else
            ['map_server','amcl','controller_server','planner_server','behavior_server',
             'bt_navigator','velocity_smoother'])
        self.boot_poll=dict(self.lifecycle)
        for name in self.recovery_order:
            self.boot_poll.setdefault(name,self.create_client(GetState,'/'+name+'/get_state'))
        self.transition_clients={name:self.create_client(ChangeState,'/'+name+'/change_state')
                                 for name in self.recovery_order}
        self.boot_state={}; self.boot_state_at={}; self.boot_retry_at={}; self.boot_logged={}
        self.clear_maps=[self.create_client(ClearEntireCostmap,'/'+name+'/clear_entirely_'+name) for name in ('local_costmap','global_costmap')]
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        self.cmd=self.create_publisher(Twist,'/cmd_vel_dock',10)
        self.owner=self.create_publisher(String,'/motion_source',10)
        self.lifter=self.create_publisher(Int32,'/lifter_command',10)
        self.payload=self.create_publisher(Bool,'/payload_loaded',10)
        self.initial=self.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
        self.attach=self.create_publisher(String,'/sim/attach_rack',10)
        self.detach=self.create_publisher(String,'/sim/detach_rack',10)
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub=self.create_publisher(String,'/mission_state',
            QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.end_gate=self.create_publisher(Bool,'/qr_end_enabled',latched)
        self.end_gate.publish(Bool(data=False))
        self.rack_grid=self.create_publisher(OccupancyGrid,'/rack_obstacles',latched)
        self.known_grid=self.create_publisher(OccupancyGrid,'/known_obstacle_map',latched)
        self.known_map=None
        self.create_timer(.5,self.publish_known_map)
        self.slam_rack_masks=self.create_publisher(String,'/slam_rack_masks',10)
        self.localization_grid=self.create_publisher(OccupancyGrid,'/localization_map',latched)
        self.wall_map=None;self.wall_map_at=-1e9
        self.rack_positions={name:(self.p['rack_x'][i],self.p['rack_y'][i],self.p['rack_yaw'][i]) for i,name in enumerate(self.p['rack_names'])}
        self.qr={}; self.qr_geometry={}; self.lift=None; self.lift_at=-1e9; self.carried=''; self.odom=None; self.odom_at=-1e9
        self.verified_lift=False;self.verified_lift_at=-1e9
        self.scan=None;self.scan_at=-1e9
        self.motion_status='';self.motion_status_at=-1e9
        self.start_requested=not self.p['wait_for_start_command']
        self.prepared=False
        self.create_service(Trigger, '/mission/start', self.request_start)
        self.amcl_at=-1e9; self.amcl_stamp=-1e9; self.covariance=None; self.loaded=False; self.source='stop'; self.game_start=None
        self.goal_handle=None; self.delivered=[]; self.events=[]; self.state='BOOT'
        self.manual_requested=False
        self.motor_fault_reason=None
        self.create_subscription(Bool,'/teleop_active',
            lambda msg:setattr(self,'manual_requested',self.manual_requested or msg.data),10)
        self.create_subscription(String,'/qr_observation',self.qr_cb,10)
        self.create_subscription(Int32,'/lifter_state',self.lift_cb,10)
        self.create_subscription(Bool,'/lifter_feedback_verified',self.verified_lift_cb,10)
        self.create_subscription(String,'/sim/carried_rack',lambda m:setattr(self,'carried',m.data),10)
        latest_sensor=QoSProfile(depth=1,reliability=qos_profile_sensor_data.reliability)
        self.create_subscription(Odometry,'/odom',self.odom_cb,latest_sensor)
        self.create_subscription(LaserScan,'/scan_filtered',self.scan_cb,latest_sensor)
        self.create_subscription(String,'/motion_status',self.motion_status_cb,10)
        self.create_subscription(String,'/v8_status',self.v8_status_cb,10)
        self.create_subscription(PoseWithCovarianceStamped,'/pose' if self.p['online_slam'] else '/amcl_pose',
                                 self.amcl_cb,10 if self.p['online_slam'] else latched)
        self.create_subscription(OccupancyGrid,'/map',self.wall_map_cb,latched)
        self.create_timer(.1,self.heartbeat)
        self.publish_rack_map()

    def wall_map_cb(self,msg):
        if (msg.info.width <= 0 or msg.info.height <= 0 or msg.info.resolution <= 0
                or len(msg.data) != msg.info.width*msg.info.height or not any(v >= 0 for v in msg.data)):
            return
        self.wall_map=msg
        self.wall_map_at=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.publish_rack_map()
    def publish_known_map(self):
        if getattr(self,'exiting_rack',None) and getattr(self,'exiting_rack_odom',None):
            self.publish_rack_map()
            return
        if self.known_map is not None:
            self.known_map.header.stamp=self.get_clock().now().to_msg()
            self.known_grid.publish(self.known_map)

    def publish_rack_map(self):
        # Known movable racks are a separate map layer. They must not become
        # permanent ghosts in the prebuilt wall map, nor be missed between beams.
        if self.wall_map is None or not getattr(self,'mission_aligned',True):return
        grid=copy.deepcopy(self.wall_map)
        grid.header.stamp=self.get_clock().now().to_msg()
        info=grid.info;origin=(info.origin.position.x,info.origin.position.y)
        exiting=getattr(self,'exiting_rack',None)
        anchor=getattr(self,'exiting_rack_odom',None)
        if exiting and anchor:
            try:
                mx,my,ma=self.pose();ox,oy,oa=self.odom_pose()
                angle=wrap(ma-oa);dx,dy=anchor[0]-ox,anchor[1]-oy
                self.rack_positions[exiting]=(mx+math.cos(angle)*dx-math.sin(angle)*dy,
                    my+math.sin(angle)*dx+math.cos(angle)*dy,wrap(anchor[2]+angle))
            except MissionError:return
        geometry=(info.width,info.height,info.resolution,origin,list(self.rack_positions.values()))
        exiting=getattr(self,'exiting_rack',None)
        solid=[pose for name,pose in self.rack_positions.items() if name!=exiting]
        grid.data=rack_overlay([0]*len(grid.data),*geometry[:4],solid)
        if exiting in self.rack_positions:
            grid.data=rack_overlay(grid.data,*geometry[:4],[self.rack_positions[exiting]],legs_only=True,
                leg_x=self.p['rack_leg_x'],leg_y=self.p['rack_leg_y'],leg_radius=self.p['rack_leg_radius'])
        grid.data=circle_overlay(grid.data,*geometry[:4],self.p.get('start_obstacle_circle',[0.,0.,0.]))
        self.rack_grid.publish(grid)
        self.known_map=copy.deepcopy(grid)
        self.known_map.data=[100 if b>=100 else a for a,b in zip(self.wall_map.data,grid.data)]
        self.known_grid.publish(self.known_map)
        if self.p.get('online_slam',False):return
        # A new AMCL map recreates its laser object and forces a filter update,
        # even when motion thresholds are held. Keep collision maps current,
        # but defer the localization layer until the local exit is complete.
        if self.amcl_saved is not None:return
        grid.data=rack_overlay(self.wall_map.data,*geometry,legs_only=True,
            leg_x=self.p['rack_leg_x'],leg_y=self.p['rack_leg_y'],leg_radius=self.p['rack_leg_radius'])
        self.localization_grid.publish(grid)

    def now(self): return self.get_clock().now().nanoseconds*1e-9
    def qr_cb(self,msg):
        try:
            o=json.loads(msg.data); self.qr[o['code']]=(float(o['stamp']),float(o.get('bearing',0.)))
            if o.get('metric_valid',True) and 'forward' in o and 'left' in o:
                self.qr_geometry[o['code']]=(float(o['forward']),float(o['left']))
            else:self.qr_geometry.pop(o['code'],None)
            if (o['code']=='START' and self.start_requested and self.game_start is None
                    and (self.blue_fixed_route is None or self.blue_start_gate_open) and self.seen('START')):
                self.game_start=float(o['stamp'])
                self.transition('START',camera_stamp=self.game_start)
        except (ValueError,KeyError,TypeError): return
    def request_start(self, request, response):
        response.success=self.prepared
        response.message='Starting; waiting for fresh START QR' if self.prepared else 'Still preparing'
        if self.prepared:self.start_requested=True
        return response
    def lift_cb(self,msg): self.lift=msg.data; self.lift_at=feedback_time(self)
    def verified_lift_cb(self,msg): self.verified_lift=msg.data;self.verified_lift_at=time.monotonic()
    def odom_cb(self,msg): self.odom=msg; self.odom_at=time.monotonic()
    def scan_cb(self,msg):self.scan=msg;self.scan_at=self.now()
    def motion_status_cb(self,msg):
        self.motion_status=msg.data;self.motion_status_at=self.now()
    def v8_status_cb(self,msg):
        try:
            status=json.loads(msg.data)
            if not isinstance(status,dict):return
            if not (status.get('motor_fault_latched') or status.get('motor_fault')):return
            detail=status.get('motor_fault_detail') or {}
            if not isinstance(detail,dict):return
            code=detail.get('code',status.get('motor_fault'))
            wheel=detail.get('wheel',status.get('motor_fault_wheel'))
            reason=detail.get('reason','details_unavailable')
            self.motor_fault_reason=f'Motor fault: code={code}, wheel={wheel}, reason={reason}'
            self.stop()
        except (ValueError,TypeError):return
    def amcl_cb(self,msg):
        if self.blue_fixed_route is not None and msg.header.frame_id != self.p['map_frame']:
            return
        self.amcl_at=time.monotonic(); self.covariance=msg.pose.covariance
        self.amcl_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    def heartbeat(self):
        self.owner.publish(String(data=self.source)); self.payload.publish(Bool(data=self.loaded))
        if self.p.get('online_slam',False) and self.mission_aligned:
            self.slam_rack_masks.publish(String(data=json.dumps(list(self.rack_positions.values()))))
    def transition(self,state,**details):
        self.state=state; event=dict(state=state,time=self.now(),mission_start=self.game_start,**details); self.events.append(event)
        self.state_pub.publish(String(data=json.dumps(event))); self.get_logger().info(json.dumps(event))
        messages = {
            'PREPARED': '准备完成：初始化检查已通过，正在等待开始指令。保留此终端，在项目目录的另一终端运行 bash begin_online.sh。',
            'WAIT_START': '正在等待真实 START 二维码；识别后将自动运动。',
            'READY': 'START 二维码已确认，开始执行任务。',
            'DONE': '任务流程成功：全部货架已完成投放流程，END 二维码已确认。请核对现场实际送达情况。',
            'FAILED': '任务失败或中断：' + str(details.get('reason', '请查看上方日志')),
        }
        if state in messages:
            self.get_logger().info(messages[state])
    def spin(self):
        # A control iteration may do geometry work while TF/odom, scan and
        # status callbacks accumulate. One callback per iteration can starve
        # feedback even when its publisher is healthy. Drain a bounded batch;
        # only the first call may wait, and faults interrupt the batch at once.
        for index in range(32):
            if not rclpy.ok(): raise MissionError('ROS shutdown')
            rclpy.spin_once(self,timeout_sec=.025 if index==0 else 0.)
            if getattr(self,'motor_fault_reason',None):
                raise MissionError(self.motor_fault_reason)
            if getattr(self,'manual_requested',False):
                raise MissionError('Manual control requested')
            if self.game_start is not None and self.p['game_duration_s']>0 and self.now()-self.game_start>=self.p['game_duration_s']:
                raise MissionError(f"{self.p['game_duration_s']:g}-second game deadline reached")
    def wait(self,predicate,timeout,label):
        deadline=time.monotonic()+timeout*wall_scale(self.p)
        sim_deadline=self.now()+timeout
        while not predicate():
            if time.monotonic()>deadline or self.now()>sim_deadline: raise MissionTimeout(label+' timeout')
            self.spin()
    def stop(self): self.cmd.publish(Twist())
    def set_source(self,source):
        self.stop(); self.source=source; self.heartbeat()
        for _ in range(3): self.spin()
    def pose(self):
        if getattr(self,'motor_fault_reason',None):
            raise MissionError(self.motor_fault_reason)
        try:
            t=self.tf.lookup_transform(self.p['map_frame'],'base_link',rclpy.time.Time())
            age=self.now()-(t.header.stamp.sec+t.header.stamp.nanosec*1e-9)
            stale_odom=odom_stale(self)
            if age>.5 or stale_odom:
                raise LocalizationUnavailable(f'Stale localization/odometry: tf_age={age:.3f}s, odom_stale={stale_odom}')
            q=t.transform.rotation; p=t.transform.translation
            return p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        except TransformException as e: raise LocalizationUnavailable('Missing map -> base_link TF') from e
    def publish_start_pose(self):
        p=PoseWithCovarianceStamped(); p.header.frame_id=self.p['map_frame']
        p.header.stamp=self.get_clock().now().to_msg()
        x,y,yaw=self.p['start_pose']; p.pose.pose.position.x=x; p.pose.pose.position.y=y
        p.pose.pose.orientation.z=math.sin(yaw/2); p.pose.pose.orientation.w=math.cos(yaw/2)
        p.pose.covariance[0]=.0004; p.pose.covariance[7]=.0004; p.pose.covariance[35]=.0025
        self.initial.publish(p)
    @staticmethod
    def lifecycle_state_name(state):
        return {1:'unconfigured',2:'inactive',3:'active',4:'finalized',5:'error'}.get(
            state,'no-reply' if state is None else str(state))
    def request_transition(self, name, state, transition, label, now):
        client=self.transition_clients[name]
        if not client.service_is_ready(): return
        request=ChangeState.Request(); request.transition.id=transition
        request.transition.label=label
        self.boot_retry_at[name]=now+4.
        if self.boot_logged.get(name)!=(state,transition):
            self.boot_logged[name]=(state,transition)
            self.get_logger().warn(
                f'[启动] {name} 未就绪（{self.lifecycle_state_name(state)}），重试 {label}')
        client.call_async(request)
    def recover_boot(self, now):
        """Finish a bringup that the Nav2 lifecycle manager abandoned.

        A single lost get_state/change_state reply makes the manager exit before
        configuring map_server and amcl, and it never retries. Re-issue the missing
        transitions in dependency order once a node has stayed unready for six
        seconds; while the manager is still progressing its states keep changing,
        so this stays out of the way.
        """
        for index,name in enumerate(self.recovery_order):
            state=self.boot_state.get(name)
            if state==3 or now<self.boot_retry_at.get(name,0.): continue
            if state is None:
                # Every get_state reply for this node was lost. The bringup is
                # still stalled after eight seconds, so ask for configure anyway;
                # an already-active node just rejects the invalid transition.
                if now-self.boot_state_at.get(name,now)<8.: continue
                self.request_transition(name,None,1,'configure',now)
                continue
            if state in (4,5):
                # Finalized or failed: cleanup returns the node to unconfigured,
                # which the next cycle configures again.
                self.request_transition(name,state,2,'cleanup',now)
                continue
            if state not in (1,2): continue
            if now-self.boot_state_at.get(name,now)<6.: continue
            if state==2 and any(self.boot_state.get(prev)!=3 for prev in self.recovery_order[:index]):
                continue
            self.request_transition(name,state,1 if state==1 else 3,
                                    'configure' if state==1 else 'activate',now)
    def request_start_match(self):
        """Take the live AMCL match at START without letting it block the run.

        The field link occasionally loses the single /amcl_pose reply to
        /request_nomotion_update. Retry twice, then keep the pose that the boot
        gate already validated instead of failing the whole mission.
        """
        try:
            self.wait(self.amcl_update.service_is_ready, 3., 'AMCL update service')
        except MissionTimeout:
            if self.blue_fixed_route is not None:
                raise MissionError('BlueRoute requires a fresh START laser match')
            self.get_logger().warn('[启动] AMCL 更新服务不可用，沿用当前已定位位姿')
            return
        for attempt in (1,2):
            # AMCL stamps the pose with the scan time, which is always a little
            # older than the request itself, so waiting for a stamp newer than
            # the request could never succeed and every run started on an
            # unverified pose. Wait for a pose that *arrived* after the request.
            sent = time.monotonic()
            update = self.amcl_update.call_async(Empty.Request())
            try:
                self.wait(update.done, 3., 'AMCL update request')
                update.result()
                self.wait(lambda: self.amcl_at > sent
                          and 0. <= self.now()-self.amcl_stamp <= .5, 3., 'Fresh start scan match')
            except MissionTimeout:
                self.get_logger().warn(f'[启动] 第 {attempt} 次未收到新的激光匹配位姿')
                continue
            x, y, yaw = self.pose()
            self.transition('START_LOCALIZED', x=x, y=y, yaw=yaw, scan_stamp=self.amcl_stamp)
            return
        if self.blue_fixed_route is not None:
            raise MissionError('BlueRoute did not receive a fresh START laser match')
        x, y, yaw = self.pose()
        self.get_logger().warn('[启动] 未收到新匹配，沿用当前 AMCL 位姿开始任务')
        self.transition('START_LOCALIZED', x=x, y=y, yaw=yaw, scan_stamp=self.amcl_stamp,
                        fresh=False)

    def check_blue_start_gate(self):
        from .blue_fixed_route import validate_blue_route_start

        if not 0. <= self.now()-self.amcl_stamp <= .75 or self.covariance is None:
            raise MissionError('BlueRoute requires fresh START AMCL covariance')
        if any(not 0. <= self.covariance[index] <= limit * limit
               for index, limit in ((0, .03), (7, .03), (35, .08))):
            raise MissionError('BlueRoute START AMCL covariance exceeds the acceptance limit')
        validate_blue_route_start(self, self.blue_fixed_route, MissionError)

    def initialize(self):
        self.set_source('stop')
        deadline=time.monotonic()+self.p['boot_timeout_s']; last=last_initial=-1e9
        active=set(); pending={}; next_poll=0.; last_report=-1e9
        ready=False
        while time.monotonic()<deadline:
            self.spin()
            now=time.monotonic()
            if now>=next_poll:
                for name,client in self.boot_poll.items():
                    if name in pending:
                        future, sent_at = pending[name]
                        if future.done():
                            state=future.result().current_state.id
                            if state==3 and name in self.lifecycle: active.add(name)
                            if self.boot_state.get(name)!=state:
                                self.boot_state[name]=state; self.boot_state_at[name]=now
                            del pending[name]
                        elif now - sent_at >= 2.0:
                            client.remove_pending_request(future)
                            del pending[name]
                    elif name not in active and client.service_is_ready():
                        self.boot_state_at.setdefault(name, now)
                        pending[name] = (client.call_async(GetState.Request()), now)
                next_poll=now+.2
            self.recover_boot(now)
            if now-last>1.:
                waiting=set(self.lifecycle)-active
                if not self.p['online_slam'] and self.boot_state.get('map_server')!=3: waiting.add('map_server')
                changed=waiting!=getattr(self,'boot_waiting',None)
                # Repeat the same wait line only every five seconds so a slow
                # bringup does not bury the recovery and failure messages.
                if changed or now-last_report>=5.:
                    self.boot_waiting=waiting; last_report=now
                    self.transition('BOOT_WAIT',missing_nodes=sorted(waiting),
                        localization=self.covariance is not None,map_received=self.wall_map is not None,
                        navigator=self.nav.server_is_ready())
                last=now
            if not self.p['online_slam'] and self.covariance is None and time.monotonic()-last_initial>1.:
                self.publish_start_pose()
                last_initial=time.monotonic()
            try:
                measured_start=self.pose()
                # Costmap activation can wait for the rack layer. Publish its
                # aligned geometry as soon as SLAM is ready, before waiting
                # for the navigation lifecycle to finish activating.
                if self.p['online_slam'] and not self.mission_aligned and self.wall_map is not None and self.covariance is not None:
                    self.p=align_mission(self.p,measured_start)
                    self.mission_aligned=True
                    self.rack_positions={name:(self.p['rack_x'][i],self.p['rack_y'][i],self.p['rack_yaw'][i])
                                         for i,name in enumerate(self.p['rack_names'])}
                    self.publish_rack_map()
                    self.transition('FIELD_ALIGNED',start_pose=self.p['start_pose'])
                ready=(self.nav.server_is_ready() and self.covariance is not None and len(active)==len(self.lifecycle)
                       and (self.p['online_slam'] or self.boot_state.get('map_server')==3)
                       and (not self.p['online_slam'] or self.wall_map is not None))
                if ready: break
            except MissionError: pass
        if not ready:
            detail=', '.join(f'{name}:{self.lifecycle_state_name(self.boot_state.get(name))}'
                             for name in dict.fromkeys(['map_server']+self.recovery_order)
                             if name not in active)
            raise MissionError('Nav2/localization did not become ready (see BOOT_WAIT); '
                               f'unready nodes: {detail or "navigation action server"}')
        if self.p['lidar_mode']=='front120' and self.p['use_rack_localization_map']:
            self.wait(lambda:self.wall_map is not None,5.,'Saved wall map')
            future=self.amcl_parameters.set_parameters([Parameter('map_topic',value='/localization_map')])
            self.wait(future.done,2.,'Rack-aware localization map')
            if not all(r.successful for r in future.result().results):raise MissionError('AMCL refused rack localization map')
        self.set_lift(self.p['lifter_down_angle'])
        self.prepared=True
        if not self.start_requested:
            self.transition('PREPARED')
            while not self.start_requested:
                self.spin()
        if self.p['refresh_amcl_on_start']:
            self.request_start_match()
        elif self.p['reset_start_on_command']:
            self.covariance=None
            self.publish_start_pose()
            self.wait(lambda:self.covariance is not None,5.,'Start localization reset')
        if self.blue_fixed_route is not None:
            self.check_blue_start_gate()
            self.qr.pop('START',None)
            self.blue_start_gate_open = True
        self.transition('WAIT_START')
        if self.blue_fixed_route is not None:
            self.wait(lambda:self.game_start is not None and self.seen('START'),
                      self.p['boot_timeout_s'],'Fresh BlueRoute START QR')
        elif self.p['start_qr_fallback_s'] > 0:
            try:
                self.wait(lambda:self.game_start is not None,self.p['start_qr_fallback_s'],'START QR')
            except MissionTimeout:
                self.game_start=self.now()
                self.transition('START_FALLBACK',reason='START QR timeout')
                self.get_logger().info('扫码获得 START（超时自动启动）')
        else:
            self.wait(lambda:self.seen('START'),self.p['boot_timeout_s'],'START QR')
        # game_start was set by the first fresh camera START observation,
        # including startup time; readiness must not silently reset the timer.
        self.transition('READY')
        if self.p['online_slam']:
            # Active sensing fills self-shadowed near-field cells before the
            # first translation. Existing motion supervision remains active.
            try:
                heading=self.pose()[2]
            except LocalizationUnavailable:
                self.wait_for_new_map()
                heading=self.pose()[2]
            self.transition('MAP_SURVEY',angle_rad=.35)
            for offset in (-.35,.35,0.):self.rotate(wrap(heading+offset))
            previous=self.now()
            self.wait(lambda:self.wall_map_at>previous,3.,'Initial survey map update')
            if self.p['use_start_exit_pose']:
                self.goto(*self.p['start_exit_pose'],'START aisle exit')
    def seen(self,code):
        return code in self.qr and 0<=self.now()-self.qr[code][0]<self.p['qr_stale_s']
    def goto(self,x,y,yaw,label):
        if self.p.get('online_slam',False):
            self.observe_route(x,y,yaw,label)
        elif (label.startswith('rack ') and not label.endswith(' QR view')
              and not getattr(self,'loaded',False)):
            route=MissionNode.short_approach_route(self,x,y,yaw)
            if route:
                self.transition('DIRECT_APPROACH',target=label,x=x,y=y,waypoints=route)
                self.rotate(yaw)
                # Recheck each segment after source switching/turning/braking.
                for tx,ty in route:
                    if not MissionNode.short_navigation_clear(self,tx,ty,yaw,.6):break
                    self.reposition(tx,ty,yaw,timeout=12.,position_tolerance=.015)
                    self.wait_dock_stopped()
                else:
                    px,py,pa=self.pose()
                    if math.hypot(px-x,py-y)<=.06 and abs(wrap(pa-yaw))<=.15:
                        self.transition('DIRECT_APPROACH_REACHED',target=label)
                        return
                    raise MissionError('Direct approach outside stopped pose tolerance: '+label)
        self.navigate_goal(x,y,yaw,label)

    def approach_rack_view(self,view,refine,yaw,label):
        # Keep the final measured-view target; omit its preceding waypoint only
        # when today's full turn/translation corridor is already clear.
        target=view
        if (any(refine) and not getattr(self,'loaded',False)
                and MissionNode.short_navigation_clear(self,*refine,yaw,.6)):
            target=refine
            self.transition('RACK_APPROACH_WAYPOINT_SKIPPED',target=label,
                            skipped=list(view),destination=list(refine))
        self.goto(*target,yaw,label)
        if any(refine):self.reposition(*refine,yaw,position_tolerance=.015)

    def short_approach_route(self,x,y,yaw):
        if (not self.p.get('allow_lateral_motion',False)
                or self.p.get('lidar_mode')!='full'):return None
        start=self.pose();dx,dy=x-start[0],y-start[1]
        if math.hypot(dx,dy)>.6:return None
        c,s=math.cos(yaw),math.sin(yaw);forward=c*dx+s*dy;left=-s*dx+c*dy
        # Two orthogonal alternatives in the target's frame, with no site points.
        routes=[[(x,y)],[(start[0]+c*forward,start[1]+s*forward),(x,y)],
                [(start[0]-s*left,start[1]+c*left),(x,y)]]
        for route in routes:
            previous=start
            for tx,ty in route:
                if not MissionNode.short_navigation_clear(self,tx,ty,yaw,.6,start=previous):break
                previous=(tx,ty,yaw)
            else:return route
        return None

    def short_navigation_clear(self,x,y,yaw,max_distance,*,start=None):
        """Verify a short turn-then-translate corridor without relaxing the footprint."""
        if (not self.p.get('allow_lateral_motion',False)
                or self.p.get('lidar_mode')!='full' or self.p.get('online_slam',False)):
            return False
        g=getattr(self,'known_map',None)
        if g is None or getattr(self,'scan',None) is None:return False
        now=self.now()
        if (not 0<=now-(g.header.stamp.sec+g.header.stamp.nanosec*1e-9)<=2.
                or not 0<=now-self.scan_at<=.6):return False
        px,py,pa=self.pose() if start is None else start;dx,dy=x-px,y-py
        distance=math.hypot(dx,dy)
        if distance>max_distance:return False
        info=g.info;q=info.origin.orientation
        origin=(info.origin.position.x,info.origin.position.y,
                math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        def blocked(pose,vx=0.,vy=0.,wz=0.):
            return grid_collision(g.data,info.width,info.height,info.resolution,
                                  origin,pose,vx,vy,wz,getattr(self,'loaded',False))
        if blocked((px,py,pa)):return False
        angle=wrap(yaw-pa);turn_steps=max(1,math.ceil(abs(angle)/.2))
        for i in range(turn_steps):
            if blocked((px,py,pa+angle*i/turn_steps),wz=angle/turn_steps/.45):return False
        # Subdivide so the existing swept checks cannot skip thin grid cells.
        steps=max(1,math.ceil(distance/min(.1,8*info.resolution)))
        c,s=math.cos(yaw),math.sin(yaw)
        for i in range(steps):
            if blocked((px+dx*i/steps,py+dy*i/steps,yaw),
                       (c*dx+s*dy)/steps/.45,(-s*dx+c*dy)/steps/.45):return False
        return True

    def observe_route(self,x,y,yaw,label):
        # Progress through observed corridors; SLAM continues at every waypoint.
        # Never authorize traversing unknown cells using the ideal field plan.
        retry_blocked=self.loaded
        for _ in range(12):
            self.spin()
            try:
                current=self.online_route_pose()
            except LocalizationUnavailable:
                self.wait_for_new_map()
                current=self.online_route_pose()
            g=self.wall_map;info=g.info;origin=info.origin.position
            if abs(info.origin.orientation.z)>1e-6:
                raise MissionError('Online route requires an axis-aligned SLAM occupancy grid')
            data=rack_overlay(list(g.data),info.width,info.height,info.resolution,
                              (origin.x,origin.y),list(self.rack_positions.values()))
            try:
                waypoint=approach_waypoint(data,info.width,info.height,info.resolution,
                    # This selects candidate viewpoints, not a drivable path.
                    # Use the inner clearance; Nav2 checks the complete polygon
                    # and its orientation before commanding any motion.
                    (origin.x,origin.y),current,(x,y),.15 if self.loaded else .14)
            except ValueError as exc:
                self.transition('MAP_BLOCKED',pose=list(current),goal=[x,y],
                    resolution=info.resolution,origin=[origin.x,origin.y])
                if retry_blocked:
                    retry_blocked=False
                    self.wait_for_new_map()
                    continue
                raise MissionError(str(exc)) from exc
            if waypoint is None:return
            self.transition('MAP_APPROACH',target=label,x=waypoint[0],y=waypoint[1])
            self.navigate_goal(*waypoint,yaw,'online survey')
            previous=self.wall_map_at
            self.wait(lambda:self.wall_map_at>previous,3.,'Online map update')
        raise MissionError('ONLINE_MAP_BLOCKED: 12 survey waypoints did not reveal target corridor')

    def online_route_pose(self):
        if self.wall_map is None or not 0 <= self.now()-self.wall_map_at <= 3.:
            raise LocalizationUnavailable('ONLINE_MAP_STALE')
        return self.pose()

    def navigate_goal(self,x,y,yaw,label):
        self.transition('NAVIGATE',target=label,x=x,y=y)
        self.set_source('nav')
        wall_verified_unload=label.startswith('unload approach ')
        tree=self.p['behavior_tree']
        if wall_verified_unload:
            tree=os.path.join(get_package_share_directory('jar_navigation'),'config','navigate_unload_approach.xml')
        pose=PoseStamped(); pose.header.frame_id=self.p['map_frame']; pose.header.stamp=self.get_clock().now().to_msg()
        pose.pose.position.x=float(x); pose.pose.position.y=float(y)
        pose.pose.orientation.z=math.sin(yaw/2); pose.pose.orientation.w=math.cos(yaw/2)
        qr_view=label.endswith(' QR view')
        limit=.06 if qr_view else (.15 if label.startswith('rack ') else .06)
        if wall_verified_unload:
            limit=.09  # Wall measurements still gate the release pose.
        if label.startswith('drop slot'):limit=max(limit,self.p['drop_position_tolerance_m'])
        online=self.p.get('online_slam',False)
        # Two retries: a single Nav2 abort used to end the whole run.
        for attempt in range(3):
            pose.header.stamp=self.get_clock().now().to_msg()
            future=self.nav.send_goal_async(NavigateToPose.Goal(pose=pose,behavior_tree=tree))
            self.wait(future.done,5.,'Nav2 goal acceptance')
            self.goal_handle=future.result()
            if not self.goal_handle.accepted: raise MissionError('Nav2 rejected '+label)
            result=self.goal_handle.get_result_async()
            failure='Nav2 failed '+label
            local_finish=False

            def goal_finished():
                nonlocal local_finish
                if online and not result.done():
                    self.online_route_pose()
                if (not result.done() and qr_view and not online and not getattr(self,'loaded',False)
                        and MissionNode.short_navigation_clear(self,x,y,yaw,.30)):
                    local_finish=True
                    return True
                return result.done()

            try:
                self.wait(goal_finished,self.p['nav_timeout_s'],'Nav2 '+label)
            except (MissionTimeout,LocalizationUnavailable) as exc:
                if isinstance(exc,LocalizationUnavailable) and not online:raise
                self.set_source('stop')
                cancelled=self.goal_handle.cancel_goal_async()
                self.wait(cancelled.done,3.,'Nav2 cancel acknowledgement')
                self.wait(result.done,3.,'Nav2 cancelled goal result')
                failure=str(exc)
            else:
                if local_finish:
                    self.set_source('stop')
                    cancelled=self.goal_handle.cancel_goal_async()
                    self.wait(cancelled.done,3.,'Nav2 local approach cancel acknowledgement')
                    self.wait(result.done,3.,'Nav2 local approach cancelled goal result')
                    self.goal_handle=None;self.wait_dock_stopped()
                    if MissionNode.short_navigation_clear(self,x,y,yaw,.30):
                        self.transition('QR_LOCAL_APPROACH',target=label)
                        self.rotate(yaw)
                        if MissionNode.short_navigation_clear(self,x,y,yaw,.30):
                            self.reposition(x,y,yaw,timeout=12.,position_tolerance=.015)
                            self.wait_dock_stopped();px,py,pa=self.pose()
                            if math.hypot(px-x,py-y)<=limit and abs(wrap(pa-yaw))<=.15:return
                    failure='QR local approach changed or stopped outside tolerance: '+label
                arrived=result.result().status==GoalStatus.STATUS_SUCCEEDED
                if local_finish:arrived=False
                if not arrived and label.startswith('rack ') and not qr_view:
                    px,py,_=self.pose()
                    arrived=math.hypot(px-x,py-y)<=limit
                    if arrived:self.transition('NAV_APPROACH_REACHED',target=label,position_error_m=math.hypot(px-x,py-y))
                if arrived:
                    self.goal_handle=None;self.set_source('dock')
                    self.rotate(yaw)
                    px,py,pa=self.pose()
                    if label.startswith('drop slot') and math.hypot(px-x,py-y)>self.p['drop_position_tolerance_m']:
                        self.reposition(x,y,yaw);px,py,pa=self.pose()
                    elif (math.hypot(px-x,py-y)>limit
                          and MissionNode.short_navigation_clear(self,x,y,yaw,.15)):
                        self.transition('NAV_ARRIVAL_REFINE',target=label,position_error_m=math.hypot(px-x,py-y))
                        self.reposition(x,y,yaw,timeout=6.,position_tolerance=.015)
                        self.wait_dock_stopped();px,py,pa=self.pose()
                    if math.hypot(px-x,py-y)<=limit and abs(wrap(pa-yaw))<=.15:return
                    failure='Nav2 success outside pose tolerance: '+label
                    # Retry the goal using the existing bounded retry loop.
            self.goal_handle=None
            self.set_source('stop');self.stop()
            if attempt>=2:raise MissionError(failure)
            if self.p.get('allow_lateral_motion',False):
                self.recover_navigation_right((x,y))
            if self.p.get('online_slam',False):
                self.wait_for_new_map()
                self.transition('NAV_RETRY',target=label,reason=failure,pose=list(self.pose()),
                                map_stamp=self.wall_map_at)
            else:
                try:
                    retry_pose=self.pose()
                except MissionError:
                    retry_pose=None
                self.transition('NAV_RETRY',target=label,reason=failure,attempt=attempt+1,
                                pose=retry_pose)
                self.refresh_costmaps()
            self.set_source('nav')

    def choose_recovery_step(self,goal=None):
        """Try a bounded step toward the goal, then clear axis-aligned escapes."""
        g=self.known_map;now=self.now()
        if (g is None or not 0<=now-(g.header.stamp.sec+g.header.stamp.nanosec*1e-9)<=2.
                or self.scan is None or not 0<=now-self.scan_at<=.6):
            raise MissionError('NAV_RIGHT_RECOVERY: fresh map/scan required')
        info=g.info;q=info.origin.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        pose=self.pose()
        candidates=[(0.,.15),(0.,.10),(0.,.05),(0.,-.15),(0.,-.10),(0.,-.05),(-.15,0.),(-.10,0.),(.15,0.),(.10,0.)]
        if goal is not None:
            c,s=math.cos(pose[2]),math.sin(pose[2])
            candidates.sort(key=lambda step:math.hypot(pose[0]+c*step[0]+s*step[1]-goal[0],
                                                       pose[1]+s*step[0]-c*step[1]-goal[1]))
            dx,dy=goal[0]-pose[0],goal[1]-pose[1]
            distance=math.hypot(dx,dy)
            if distance>.005:
                scale=min(1.,.15/distance)
                # Finish short residuals without a fixed 5/10/15 cm overshoot.
                # The complete segment still passes the same footprint check.
                candidates.insert(0,(scale*(c*dx+s*dy),scale*(s*dx-c*dy)))
        for forward,right in candidates:
            if not grid_collision(g.data,info.width,info.height,info.resolution,
                    (info.origin.position.x,info.origin.position.y,yaw),pose,
                    forward/.45,-right/.45,0.,self.loaded):
                return forward,right
        raise MissionError('NAV_RECOVERY_NO_CLEAR_CORRIDOR')

    def recover_navigation_right(self,goal=None):
        """Correct heading/position toward a supervised waypoint at most 15 cm away."""
        self.set_source('dock')
        try:
            origin=self.wait_dock_stopped()
            target_forward,target_right=MissionNode.choose_recovery_step(self,goal)
            started=self.now();wall_end=time.monotonic()+15.*wall_scale(self.p)
            best=float('inf');last_progress=started;correcting=False
            self.transition('NAV_RIGHT_RECOVERY',distance_m=target_right,forward_m=target_forward)
            while self.now()-started<15. and time.monotonic()<wall_end:
                self.spin();ox,oy,a=self.odom_pose()
                dx,dy=ox-origin[0],oy-origin[1];c,s=math.cos(origin[2]),math.sin(origin[2])
                forward=c*dx+s*dy-target_forward;right=s*dx-c*dy
                remaining=target_right-right;angle=wrap(a-origin[2])
                if abs(remaining)<=.005 and abs(forward)<=.01 and abs(angle)<=.03:
                    sx,sy,sa=self.wait_dock_stopped()
                    dx,dy=sx-origin[0],sy-origin[1]
                    if abs(c*dx+s*dy-target_forward)<=.01 and abs(wrap(sa-origin[2]))<=.03 and abs(s*dx-c*dy-target_right)<=.01:
                        self.transition('NAV_RIGHT_RECOVERED',distance_m=s*dx-c*dy)
                        return
                    continue
                correcting=abs(angle)>(.02 if correcting else .05)
                cmd=Twist();cmd.angular.z=max(-.12,min(.12,-2.*angle))
                if not correcting:
                    # Transform the fixed-origin waypoint error into today's body frame.
                    ex=-forward;ey=-remaining;ca,sa=math.cos(angle),math.sin(angle)
                    cmd.linear.x=max(-.03,min(.03,ca*ex+sa*ey))
                    cmd.linear.y=max(-.04,min(.04,-sa*ex+ca*ey))
                g=self.known_map;now=self.now()
                if (g is None or not 0<=now-(g.header.stamp.sec+g.header.stamp.nanosec*1e-9)<=2.
                        or self.scan is None or not 0<=now-self.scan_at<=.6):
                    raise MissionError('NAV_RIGHT_RECOVERY: fresh map/scan required')
                info=g.info;q=info.origin.orientation
                yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                # Check the remaining translation corridor, or pure rotation while correcting.
                horizon=max(.45,math.hypot(forward,remaining)/.03)
                candidates=[(cmd.linear.x,cmd.linear.y,cmd.angular.z),
                            (0.,cmd.linear.y,0.),(cmd.linear.x,0.,0.),(0.,0.,cmd.angular.z)]
                pose=self.pose();origin_map=(info.origin.position.x,info.origin.position.y,yaw)
                for vx,vy,wz in candidates:
                    if not any(abs(v)>.001 for v in (vx,vy,wz)):continue
                    # Match the supervisor's immediate sweep too: scaling a
                    # long segment can skip an obstacle beside the start pose.
                    if grid_collision(g.data,info.width,info.height,info.resolution,
                                      origin_map,pose,vx,vy,wz,self.loaded):continue
                    if not grid_collision(g.data,info.width,info.height,info.resolution,
                            origin_map,pose,
                            vx*horizon/.45,vy*horizon/.45,wz,self.loaded):
                        cmd.linear.x,cmd.linear.y,cmd.angular.z=vx,vy,wz
                        break
                else:
                    self.transition('NAV_RECOVERY_PARTIAL',reason='no clear corrective motion',distance_m=right)
                    return  # finally stops; caller replans the original navigation goal.
                error=math.hypot(forward,remaining)+.2*abs(angle)
                if error<best-.002:best=error;last_progress=now
                if now-last_progress>2.:raise MissionError('NAV_RIGHT_RECOVERY_NO_PROGRESS: '+self.motion_status)
                self.cmd.publish(cmd)
            raise MissionError('NAV_RIGHT_RECOVERY_TIMEOUT')
        finally:self.stop()

    def wait_for_new_map(self):
        previous=self.now()
        self.set_source('stop')
        self.transition('LOCALIZATION_RECOVERY')

        def recovered():
            now=self.now()
            if (self.wall_map is None or not previous<self.wall_map_at<=now
                    or not previous<self.amcl_stamp<=now or now-self.amcl_stamp>.5):
                return False
            try:
                self.online_route_pose()
            except LocalizationUnavailable:
                return False
            return True

        self.wait(recovered,3.,'Fresh online map for replan')
        self.transition('LOCALIZATION_RECOVERED',map_stamp=self.wall_map_at,pose_stamp=self.amcl_stamp)
    def confirm_qr(self,code,prefix=None,timeout=None):
        self.transition('CONFIRM_QR',expected=code or prefix)
        started=self.now()
        timeout=self.p['qr_timeout_s'] if timeout is None else timeout
        deadline=time.monotonic()+timeout*wall_scale(self.p)
        while time.monotonic()<deadline and self.now()-started<timeout:
            self.spin()
            matches=[k for k in self.qr if (k==code if code else k.startswith(prefix)) and self.seen(k) and self.qr[k][0]>started+.2]
            if matches:
                observed=matches[0]
                identity_only=self.p.get('rack_docking_source')=='lidar'
                if not identity_only and observed not in ('START','END') and observed not in self.qr_geometry:
                    raise MissionError('CAMERA_CALIBRATION_REQUIRED: rack decoded but calibrated metric geometry unavailable')
                if not identity_only and abs(self.qr[observed][1])>.4:
                    raise MissionError('QR is outside reliable camera alignment region')
                self.confirmed_code=observed
                self.transition('QR_CONFIRMED',code=observed); return self.qr[observed][1]
        # The course sheet, not the map drawing, defines which rack is which.
        # Keep docking on a label mismatch and record the code actually read
        # instead of aborting the run; START/END keep their strict check.
        expected=str(code or prefix or '')
        if expected.startswith('RACK') and not self.p.get('rack_qr_require_expected', False):
            fallback=[k for k in self.qr if k.startswith('RACK') and self.qr[k][0]>started+.2]
            if fallback:
                observed=max(fallback,key=lambda k:self.qr[k][0])
                self.get_logger().warn(
                    f'[二维码] 期望 {expected}，实际读到 {observed}；按实际记录并继续')
                self.confirmed_code=observed
                self.transition('QR_CONFIRMED',code=observed,expected=expected,recorded_only=True)
                return self.qr[observed][1]
        raise QrNotObserved('Required QR not observed: '+str(code or prefix))

    def confirm_qr_with_search(self,code,prefix,yaw,angle,timeout=None):
        try:
            return self.confirm_qr(code,prefix,timeout)
        except QrNotObserved:
            self.transition('QR_SEARCH',expected=code or prefix,angle_rad=angle)
        for offset in (-angle,angle):
            self.rotate(wrap(yaw+offset))
            try:
                return self.confirm_qr(code,prefix,self.p['qr_search_timeout_s'])
            except QrNotObserved:
                pass
        raise QrNotObserved('Required QR not observed during bounded visual search: '+str(code or prefix))

    def drive(self,distance,yaw,*,rack_docking=False):
        self.set_source('dock')
        x0,y0,odom_yaw=self.odom_pose()
        if not rack_docking:
            _,_,map_yaw=self.pose()
            yaw=wrap(odom_yaw+wrap(yaw-map_yaw))
        deadline=time.monotonic()+12.*wall_scale(self.p)
        sim_deadline=self.now()+12.;best_forward=0.
        while time.monotonic()<deadline and self.now()<sim_deadline:
            self.spin(); x,y,a=self.odom_pose()
            forward=(x-x0)*math.cos(yaw)+(y-y0)*math.sin(yaw)
            lateral=-(x-x0)*math.sin(yaw)+(y-y0)*math.cos(yaw)
            remaining=distance-forward
            if forward>best_forward+.005:
                best_forward=forward;deadline=time.monotonic()+12.*wall_scale(self.p);sim_deadline=self.now()+12.
            if remaining<.008:
                self.stop()
                if rack_docking and (abs(remaining)>.010 or abs(lateral)>.008 or abs(wrap(a-yaw))>.035):
                    raise MissionError('RACK_LIDAR_DOCK_ENDPOINT: odometry outside lift tolerance')
                if abs(lateral)>.018: raise MissionError('Dock lateral alignment exceeds 18 mm')
                return
            if abs(lateral)>.045 or abs(wrap(a-yaw))>.20: raise MissionError('Dock corridor alignment lost')
            cmd=Twist(); cmd.linear.x=min(.14,max(.025,remaining*1.8))
            cmd.angular.z=clamp(2.5*wrap(yaw-a)-2*lateral,.25)
            self.cmd.publish(cmd)
        self.stop(); raise MissionError('Dock drive timeout (no success on timeout); supervisor='+self.motion_status)
    def odom_pose(self):
        if odom_stale(self):
            raise LocalizationUnavailable('Stale docking odometry')
        p=self.odom.pose.pose; q=p.orientation
        return p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    def rotate(self,yaw):
        online=self.p.get('online_slam',False)
        for attempt in range(2 if online else 1):
            try:
                # Keep map goals in map: AMCL also corrects heading during turns.
                self.rotate_odom(yaw,require_localization=True)
                return
            except LocalizationUnavailable:
                if not online or attempt:raise
                self.wait_for_new_map()
    def rotate_odom(self,target,*,require_localization=False):
        """Track a local odometry or live map heading, then verify it settles."""
        self.set_source('dock'); last_progress=self.now(); wall_progress=time.monotonic(); best_error=math.inf
        settled_since=None
        try:
            while True:
                self.spin()
                if require_localization:
                    _,_,a=self.online_route_pose() if self.p.get('online_slam',False) else self.pose()
                else:
                    _,_,a=self.odom_pose()
                error=wrap(target-a)
                if abs(error)<best_error-.015:
                    best_error=abs(error);last_progress=self.now();wall_progress=time.monotonic()
                if self.now()-last_progress>15. or time.monotonic()-wall_progress>15.*wall_scale(self.p):
                    raise MissionError('Rotation made no progress for 15 seconds; supervisor='+self.motion_status)
                if abs(error)<.012:
                    # Zero output first; crossing the target while coasting is
                    # not completion. Correct again if the stopped pose drifts.
                    self.cmd.publish(Twist())
                    if settled_since is None:settled_since=self.now()
                    if self.now()-settled_since>=.3:return
                    continue
                settled_since=None
                # Leave braking distance at the firmware's 1.5 rad/s^2 limit.
                limit=min(.70 if getattr(self,'loaded',False) else 1.60,
                          .8*math.sqrt(2*1.5*abs(error)))
                cmd=Twist();cmd.angular.z=clamp(2.5*error,limit);self.cmd.publish(cmd)
        finally:
            self.stop()
    def reposition(self,x,y,yaw,*,timeout=6.,position_tolerance=.004):
        px,py,a=self.pose();dx,dy=x-px,y-py
        if (math.hypot(dx,dy)<.004 and not (self.p['allow_lateral_motion']
                and self.p['lidar_mode']=='full')):
            self.rotate(yaw);return
        if not self.p['allow_lateral_motion']:
            for _ in range(3):
                px,py,_=self.pose();dx,dy=x-px,y-py
                if math.hypot(dx,dy)<.015: break
                heading=math.atan2(dy,dx);self.rotate(heading)
                ready=self.now()+.25;self.wait(lambda:self.now()>=ready,1.,'Alignment settle')
                px,py,a=self.pose();dx,dy=x-px,y-py
                if math.hypot(dx,dy)<.015: break
                if abs(wrap(math.atan2(dy,dx)-a))>.25: continue
                self.drive(math.hypot(dx,dy),a)
            self.rotate(yaw)
            return
        self.set_source('dock')
        if self.p['lidar_mode']=='front120':
            ox,oy,oa=self.odom_pose();theta=oa-a;c,s=math.cos(theta),math.sin(theta)
            tx,ty=ox+c*dx-s*dy,oy+s*dx+c*dy;ta=wrap(yaw+theta)
            self.move_front_local(tx,ty,ta,ta,8.)
            return
        end=self.now()+timeout
        wall_end=time.monotonic()+timeout*wall_scale(self.p)
        yaw_tolerance=.03 if position_tolerance>=.01 else .012
        try:
            while self.now()<end and time.monotonic()<wall_end:
                # This target is in map, unlike a measured rack-relative dock.
                # AMCL can still correct map->odom after the preceding turn;
                # freezing that transform moves the endpoint towards a rack.
                self.spin();xx,yy,aa=self.pose();ex,ey=x-xx,y-yy
                distance=math.hypot(ex,ey);angle=wrap(yaw-aa)
                if distance<position_tolerance and abs(angle)<yaw_tolerance:return
                cmd=Twist()
                if distance>=position_tolerance:
                    bx,by=math.cos(aa)*ex+math.sin(aa)*ey,-math.sin(aa)*ex+math.cos(aa)*ey
                    speed=min(distance/math.hypot(bx/.20,by/.14),2*distance)
                    odom=getattr(self,'odom',None)
                    if odom is not None:
                        v=odom.twist.twist.linear;closing=max(0.,(bx*v.x+by*v.y)/distance)
                        if .10*closing+closing*closing/(2*.60)>=distance-position_tolerance/2:speed=0.
                    cmd.linear.x=speed*bx/distance;cmd.linear.y=speed*by/distance
                if abs(angle)>=yaw_tolerance:cmd.angular.z=clamp(2.5*angle,.4)
                self.cmd.publish(cmd)
            raise MissionError('Visual alignment translation timeout; supervisor='+self.motion_status)
        finally:self.stop()
    def align_rack(self,code,prefix,yaw):
        lidar_docking=self.p.get('rack_docking_source')=='lidar'
        front_view=self.p['lidar_mode']=='front120'
        search_angle=.08 if lidar_docking else .25 if front_view else .03
        for attempt in range(3):
            timeout=self.p['qr_search_timeout_s'] if front_view or attempt else None
            try:
                self.confirm_qr_with_search(code,prefix,yaw,search_angle,timeout)
            except QrNotObserved:
                if attempt==2 or not (lidar_docking and self.p.get('rack_lidar_closed_loop',False)):
                    raise
                self.reposition_rack_view(prefix,yaw,closer=(attempt==1))
                continue
            if lidar_docking:
                return self.align_rack_lidar(prefix,yaw)
            geometry=self.qr_geometry.get(self.confirmed_code)
            if geometry is None: raise MissionError('QR metric geometry missing')
            dx,dy=geometry; dx+=self.p['camera_x']
            dy+=self.p.get('camera_y',0.)
            x,y,a=self.pose()
            rx=x+dx*math.cos(a)-dy*math.sin(a)+self.p['qr_face_offset']*math.cos(yaw)
            ry=y+dx*math.sin(a)+dy*math.cos(a)+self.p['qr_face_offset']*math.sin(yaw)
            lateral=-(rx-x)*math.sin(yaw)+(ry-y)*math.cos(yaw)
            distance=(rx-x)*math.cos(yaw)+(ry-y)*math.sin(yaw)
            if abs(lateral)<.006 and abs(wrap(a-yaw))<.025:
                if not .30<distance<.65: raise MissionError('QR range outside docking bounds')
                # Finish with bearing center under rack center, not base origin.
                tx,ty,_=base_for_rack(rx,ry,yaw)
                return math.hypot(tx-x,ty-y),math.atan2(ty-y,tx-x)
            if attempt==2: raise MissionError('Visual rack alignment did not converge')
            self.transition('ALIGN',lateral=lateral,distance=distance)
            # The limited-view robot can correct sideways at its observed
            # standoff; forcing it back to a nominal range requests blind reverse.
            standoff=distance if self.p['lidar_mode']=='front120' else self.p['dock_distance']
            self.reposition(rx-standoff*math.cos(yaw),ry-standoff*math.sin(yaw),yaw)
    def reposition_rack_view(self,prefix,yaw,*,closer=False):
        # Change the image projection at a measured standoff before docking.
        ahead,left,heading=self.align_rack_lidar(prefix,yaw)
        x,y,a=self.pose()
        c,s=math.cos(a),math.sin(a)
        view=wrap(a+heading)
        distance=max(.43,ahead-.09) if closer else min(.62,max(.51,ahead+.07))
        self.transition('QR_REPOSITION',expected=prefix,standoff_m=distance,closer=closer)
        self.reposition(x+c*ahead-s*left-distance*math.cos(view),
                        y+s*ahead+c*left-distance*math.sin(view),view)

    def align_rack_lidar(self,prefix,yaw):
        """Use camera identity and laser geometry for the bounded final approach."""
        index=self.p['rack_qr_prefixes'].index(prefix)
        rack=self.p['rack_names'][index]
        rx,ry,_=self.rack_positions[rack]
        for _ in range(3):
            x,y,a=self.pose()
            c,s=math.cos(a),math.sin(a)
            prior=(c*(rx-x)+s*(ry-y),-s*(rx-x)+c*(ry-y),wrap(yaw-a))
            ahead,left,heading=self.measure_rack_legs(prior)
            measured_yaw=wrap(a+heading)
            # Allow bounded lateral correction outside the legs, not a wider
            # entry corridor or looser final lift alignment.
            if not .30 < ahead < .65 or abs(left) > .16 or abs(heading) > .23:
                raise MissionError(f'RACK_LIDAR_OUT_OF_BOUNDS: forward={ahead:.3f}, lateral={left:.3f}, yaw={heading:.3f}; stage closer and face the rack first')
            mx,my=x+c*ahead-s*left,y+s*ahead+c*left
            tx,ty,_=base_for_rack(mx,my,measured_yaw)
            final_heading=math.atan2(ty-y,tx-x)
            self.transition('RACK_LIDAR_POSE',rack=rack,forward=ahead,left=left,relative_yaw=heading,
                            x=mx,y=my,yaw=measured_yaw)
            if self.p['rack_lidar_closed_loop']:
                return ahead,left,heading
            # Drive straight only when the final bearing is parallel to the
            # rack. Otherwise move to its measured centerline and refit.
            if abs(wrap(final_heading-measured_yaw)) < .025 and abs(wrap(a-final_heading)) < .035:
                # Freeze the measured heading in odometry before driving into
                # the rack, where SLAM poses can move as legs occlude the scan.
                return math.hypot(tx-x,ty-y),wrap(self.odom_pose()[2]+wrap(final_heading-a))
            distance=self.p['dock_distance']
            self.reposition(mx-distance*math.cos(measured_yaw),
                            my-distance*math.sin(measured_yaw),measured_yaw)
        raise MissionError('RACK_LIDAR_ALIGNMENT_FAILED: measured centerline did not converge')

    def rack_pose_in_base(self,scan,prior,*,tracking=False):
        t=self.tf.lookup_transform('base_link',scan.header.frame_id,rclpy.time.Time()).transform
        q=t.rotation
        laser_yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        return fit_rack(scan,(t.translation.x,t.translation.y,laser_yaw),prior,
                        self.p['rack_leg_x'],self.p['rack_leg_y'],self.p['rack_leg_radius'],tracking=tracking,
                        tolerance=self.p['rack_fit_tolerance'])

    def publish_rack_dock_step(self, prior, cmd):
        guard = getattr(self, 'blue_dock_step_guard', None)
        if guard is not None:
            guard(prior, cmd)
        if self.p.get('rack_dock_require_live_clearance',False):
            geometry = (self.p['rack_leg_x'], self.p['rack_leg_y'], self.p['rack_leg_radius'])
            profile = getattr(self,'blue_fixed_route',None)
            body = {"chassis_bounds": profile["assumptions"]["chassis_bounds_base_link_m"]} if profile else {}
            velocity = self.odom.twist.twist
            for vx, vy, wz in ((cmd.linear.x, cmd.linear.y, cmd.angular.z),
                                (velocity.linear.x, velocity.linear.y, velocity.angular.z)):
                if not rack_entry_clear(prior, *geometry, vx, vy, wz, **body):
                    self.stop()
                    raise MissionError('RACK_DOCK_LEG_CLEARANCE: chassis sweep intersects a measured rack leg')
        self.cmd.publish(cmd)

    def dock_with_live_lidar(self,prior):
        self.set_source('dock')
        started=self.now(); last_observed=started; last_stamp=started
        wall_deadline=time.monotonic()+35.*wall_scale(self.p)
        best_forward_error=math.inf;last_advance=self.now()
        observed=settled=0
        prior_odom=self.odom_pose()
        anchor_prior, anchor_odom = prior, prior_odom
        strict = self.p.get('rack_dock_require_live_clearance',False)
        recent_observations=[]
        last_progress=started
        lateral_requested=False
        clearance_target=None
        last_error='no fresh scan'
        while self.now()-started<35. and time.monotonic()<wall_deadline:
            self.spin()
            now=self.now()
            if now-last_observed>.8:
                self.stop()
                current_odom=self.odom_pose()
                prior=advance_rack_prior(prior,prior_odom,current_odom)
                x,y,a=base_for_rack(*prior)
                if abs(x)<.08 and abs(y)<.045 and abs(a)<.23:
                    self.transition('RACK_DOCK_REACQUIRE',reason=last_error)
                    return self.dock_with_stopped_lidar(prior,prior_odom=current_odom)
                raise MissionError('RACK_DOCK_TRACK_LOST: '+last_error)
            scan=self.scan
            if scan is None:
                continue
            stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
            if stamp<=last_stamp or not 0<=now-stamp<=.25:
                continue
            last_stamp=stamp
            current_odom=self.odom_pose()
            prior=advance_rack_prior(prior,prior_odom,current_odom)
            prior_odom=current_odom
            measured=True
            try:
                observed_odom = current_odom
                if strict:
                    t = self.tf.lookup_transform(
                        'odom', 'base_link', rclpy.time.Time.from_msg(scan.header.stamp)).transform
                    q = t.rotation
                    observed_odom = (t.translation.x, t.translation.y,
                        math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
                fit_prior = advance_rack_prior(prior, current_odom, observed_odom) if strict else prior
                measured_prior = self.rack_pose_in_base(scan, fit_prior, tracking=True)
                if strict:
                    held_rack = advance_rack_prior(anchor_prior, anchor_odom, observed_odom)
                    shift = math.dist(measured_prior[:2], held_rack[:2])
                    turning = abs(wrap(measured_prior[2] - held_rack[2]))
                    if shift > self.p['rack_fit_tolerance'] or turning > .10:
                        self.stop()
                        raise MissionError(f'RACK_DOCK_RACK_SHIFT: {shift:.3f} m, {turning:.3f} rad')
                recent_observations.append((measured_prior,observed_odom))
                recent_observations=recent_observations[-3:]
                aligned=[advance_rack_prior(p,o,current_odom) for p,o in recent_observations]
                prior=tuple(median(values) for values in zip(*aligned))
            except (TransformException, ValueError) as exc:
                last_error=str(exc); settled=0; measured=False
                # Bridge isolated missing fits with fresh odometry. A longer
                # loss still stops, and prediction never authorizes lifting.
                if now-last_observed>.25:
                    self.stop(); continue
            if measured:
                last_observed=now; observed+=1
            x,y,heading=base_for_rack(*prior)
            if (self.p.get('rack_dock_use_odom_finish',False) and measured
                    and abs(x)<.08 and abs(y)<.045 and abs(heading)<.23):
                self.stop()
                return self.dock_with_stopped_lidar(prior,prior_odom=current_odom)
            if x<best_forward_error-.015:
                best_forward_error=x;last_advance=now
            if now-last_advance>8.:
                self.stop();raise MissionError('RACK_DOCK_NO_PROGRESS')
            if now-last_progress>=1.:
                self.get_logger().info(f'DOCK_PROGRESS x={x:.3f} y={y:.3f} yaw={heading:.3f} measured={measured} supervisor={self.motion_status}')
                last_progress=now
            if abs(y)<.009 and abs(heading)<.045 and abs(x)<.008:
                self.stop(); settled=settled+1 if measured else 0
                if settled==3:
                    if strict:
                        return self.dock_with_stopped_lidar(prior,prior_odom=current_odom)
                    self.transition('RACK_DOCK_VERIFIED',forward_error_m=x,lateral_error_m=y,
                                    yaw_error_rad=heading,scan_count=observed)
                    return
                continue
            settled=0
            lateral_clearance=.19
            if x<-.030 or abs(y)>(.16 if x>lateral_clearance else .045) or abs(heading)>.23:
                self.stop(); raise MissionError(f'RACK_DOCK_TRACK_OUT_OF_BOUNDS: {x:.3f}, {y:.3f}, {heading:.3f}')
            cmd=Twist()
            if (lateral_requested and x>.29 and self.motion_status=='rotation_map_obstacle'
                    and 0<=now-self.motion_status_at<=.25 and clearance_target is None):
                # Move just far enough to clear the obstacle beside the
                # chassis while keeping distance to the rack's near legs.
                clearance_target=max(.26,x-.15)
                self.transition('RACK_DOCK_CLEAR_AISLE',forward_error_m=x,lateral_error_m=y,
                                advance_m=x-clearance_target)
            if abs(x)<.05:
                # Finish small overshoots with bounded corrections rather than
                # abandoning a valid tracked rack. Lift tolerances stay above.
                cmd.linear.x=clamp(1.2*x,.035) if abs(x)>=.008 else 0.
                cmd.linear.y=clamp(1.2*y,.025) if abs(y)>=.009 else 0.
                cmd.angular.z=clamp(1.8*heading,.15) if abs(heading)>=.025 else 0.
            elif clearance_target is not None and x>clearance_target+.006:
                lateral_requested=False
                cmd.linear.x=min(.035,1.2*(x-clearance_target))
                cmd.angular.z=clamp(2.2*heading,.25)
            elif x>lateral_clearance and (abs(heading)>.045 or abs(y)>.010):
                # Correct the measured heading and lateral offset together
                # outside the legs; avoid alternating stop/turn/slide cycles.
                lateral_requested=abs(y)>.010 and abs(heading)<.06
                if abs(heading)>.025:cmd.angular.z=clamp(1.8*heading,.25)
                if lateral_requested:cmd.linear.y=clamp(1.7*y,.04 if strict else .08)
                odom=getattr(self,'odom',None)
                if odom is not None:
                    v=odom.twist.twist
                    closing=max(0.,math.copysign(1.,y)*v.linear.y)
                    if .10*closing+closing*closing/(2*.60)>=abs(y)-.006:cmd.linear.y=0.
                    turning=max(0.,math.copysign(1.,heading)*v.angular.z)
                    if .10*turning+turning*turning/(2*1.50)>=abs(heading)-.025:cmd.angular.z=0.
            else:
                lateral_requested=False
                cmd.linear.x=min(.18,max(0.,1.9*x)) if x>=.008 else 0.
                odom=getattr(self,'odom',None)
                if odom is not None:
                    closing=max(0.,odom.twist.twist.linear.x)
                    if .10*closing+closing*closing/(2*.60)>=x-.04:cmd.linear.x=0.
                steer=heading+clamp(1.5*math.atan2(y,max(.10,x)),.12) if x>.050 else heading
                cmd.angular.z=clamp(2.2*steer,.35 if x>.050 else .049)
            if (strict and cmd.linear.x > 0. and .05 <= x <= lateral_clearance
                    and (abs(y) > .010 or abs(heading) > .045)):
                self.stop()
                raise MissionError(f'RACK_DOCK_ENTRY_ALIGNMENT: lateral={y:.3f}, yaw={heading:.3f}')
            MissionNode.publish_rack_dock_step(self,prior,cmd)
        self.stop(); raise MissionError(f'RACK_DOCK_TRACK_TIMEOUT: {prior!r}')

    def wait_dock_stopped(self, *, linear_limit=.01, angular_limit=.03):
        """Require new, stationary odometry before starting the next step."""
        started=self.now();wall_end=time.monotonic()+2.5*wall_scale(self.p)
        last_stamp=started;stable_since=None;anchor=None
        try:
            while self.now()-started<2.5 and time.monotonic()<wall_end:
                self.stop();self.spin()
                current=self.odom_pose()
                msg=self.odom;stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
                if not last_stamp<stamp<=self.now() or self.now()-stamp>.5:continue
                last_stamp=stamp;v=msg.twist.twist
                if not (math.hypot(v.linear.x,v.linear.y)<=linear_limit and abs(v.angular.z)<=angular_limit):
                    stable_since=None;continue
                if (stable_since is None or math.dist(current[:2],anchor[:2])>.003
                        or abs(wrap(current[2]-anchor[2]))>.015):
                    stable_since=stamp;anchor=current
                elif stamp-stable_since>=.25:
                    return current
            raise MissionError('RACK_DOCK_STOP_TIMEOUT: '+self.motion_status)
        finally:self.stop()

    def dock_with_stopped_lidar(self,prior,*,prior_odom=None):
        """Finish near-center docking with measured, odometry-bounded steps."""
        # Preserve the pose associated with the measurement, including motion
        # during source switching and braking before the first settled sample.
        previous=self.odom_pose() if prior_odom is None else prior_odom
        strict = self.p.get('rack_dock_require_live_clearance',False)
        self.set_source('dock')
        deadline=self.now()+100.
        wall_deadline=time.monotonic()+100.*wall_scale(self.p)
        current=self.wait_dock_stopped()
        for step in range(30):
            if self.now()>=deadline or time.monotonic()>=wall_deadline:break
            prior=advance_rack_prior(prior,previous,current)
            previous=current
            # The already acquired rack and fresh odometry guide these small
            # corrections. Recheck real legs at the endpoint, not every pulse.
            x,y,a=base_for_rack(*prior)
            self.transition('RACK_STOPPED_ALIGNMENT',step=step,x=x,y=y,yaw=a)
            if abs(x)<.008 and abs(y)<.009 and abs(a)<.045:
                if not strict and self.p.get('rack_dock_use_odom_finish',False):
                    self.transition('RACK_DOCK_ODOM_VERIFIED',forward_error_m=x,lateral_error_m=y,
                                    yaw_error_rad=a,source='previous measured rack and bounded odometry')
                    return
                verified = self.measure_rack_legs(prior,timeout=5.,tracking=True)
                if (strict and (math.dist(verified[:2], prior[:2]) > self.p['rack_fit_tolerance']
                                or abs(wrap(verified[2] - prior[2])) > .10)):
                    raise MissionError('RACK_DOCK_REFIT_CHANGED: live rack legs disagree with stopped alignment')
                prior=verified
                current=self.odom_pose();previous=current
                x,y,a=base_for_rack(*prior)
                if abs(x)<.008 and abs(y)<.009 and abs(a)<.045:
                    if strict and not rack_entry_clear(
                            prior, self.p['rack_leg_x'], self.p['rack_leg_y'], self.p['rack_leg_radius'],
                            0., 0., 0.):
                        raise MissionError('RACK_DOCK_LEG_CLEARANCE: stopped chassis overlaps a measured rack leg')
                    self.transition('RACK_DOCK_VERIFIED',forward_error_m=x,lateral_error_m=y,yaw_error_rad=a)
                    return
            if abs(x)>.08 or abs(y)>.045 or abs(a)>.23:
                raise MissionError('RACK_DOCK_TRACK_OUT_OF_BOUNDS: stopped alignment')
            cmd=Twist()
            if abs(a)>=.045:
                cmd.angular.z=math.copysign(.20,a)
                target=min(.12,abs(a)-.02)
            else:
                tx=math.copysign(abs(x)-.004,x) if abs(x)>=.008 else 0.
                ty=math.copysign(abs(y)-.004,y) if abs(y)>=.009 else 0.
                distance=math.hypot(tx,ty)
                # Match the residual direction so a short lateral correction
                # does not repeatedly interrupt the remaining forward motion.
                cmd.linear.x=.05*tx/distance;cmd.linear.y=.05*ty/distance
                target=min(.06,distance)
            origin=current
            started=self.now()
            step_wall=time.monotonic()+2.5*wall_scale(self.p)
            def step_progress(pose):
                ox,oy,oa=pose
                if cmd.angular.z:
                    progress=wrap(oa-origin[2])*math.copysign(1.,cmd.angular.z)
                    deviation=math.hypot(ox-origin[0],oy-origin[1])
                else:
                    dx,dy=ox-origin[0],oy-origin[1]
                    forward=math.cos(origin[2])*dx+math.sin(origin[2])*dy
                    lateral=-math.sin(origin[2])*dx+math.cos(origin[2])*dy
                    speed=math.hypot(cmd.linear.x,cmd.linear.y)
                    progress=(forward*cmd.linear.x+lateral*cmd.linear.y)/speed
                    deviation=abs(wrap(oa-origin[2]))
                limit=.025 if cmd.angular.z else .08
                if deviation>limit:
                    unit='m translation during rotation' if cmd.angular.z else 'rad yaw during translation'
                    raise MissionError(f'RACK_DOCK_STEP_DEVIATION: {deviation:.4f} > {limit:.4f} {unit}')
                return progress
            try:
                while True:
                    step_pose = self.odom_pose()
                    remaining=target-step_progress(step_pose)
                    if remaining<=(.006 if cmd.angular.z else .002):break
                    odom=getattr(self,'odom',None)
                    if odom is not None:
                        v=odom.twist.twist
                        closing=(v.angular.z*math.copysign(1.,cmd.angular.z) if cmd.angular.z else
                                 (v.linear.x*cmd.linear.x+v.linear.y*cmd.linear.y)/math.hypot(cmd.linear.x,cmd.linear.y))
                        closing=max(0.,closing);decel=1.50 if cmd.angular.z else .60
                        # Actual wheel feedback can greatly exceed the small
                        # command during breakaway; brake on measured speed.
                        if .10*closing+closing*closing/(2*decel)>=remaining:break
                    check_pose = advance_rack_prior(prior,origin,step_pose) if strict else prior
                    MissionNode.publish_rack_dock_step(self,check_pose,cmd)
                    self.spin()
                    if self.now()-started>=2.5 or time.monotonic()>=step_wall:
                        raise MissionError('RACK_DOCK_STEP_NO_PROGRESS: '+self.motion_status)
            finally:self.stop()
            current=self.wait_dock_stopped()
            # Include post-command coasting in this step's deviation check;
            # a new origin must not hide drift from the preceding correction.
            step_progress(current)
        raise MissionError('RACK_DOCK_TRACK_TIMEOUT: stopped alignment')

    def measure_rack_legs(self,prior,timeout=1.5,*,tracking=False):
        self.stop()
        started=self.now()
        deadline=time.monotonic()+timeout*wall_scale(self.p)
        previous=None
        estimates=[]
        last_error='no fresh scan or base-to-laser transform'
        while time.monotonic()<deadline and self.now()-started<timeout:
            self.spin()
            scan=self.scan
            if scan is None or scan is previous:
                continue
            previous=scan
            scan_stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
            if scan_stamp < started+.12 or not 0 <= self.now()-scan_stamp <= .5:
                continue
            try:
                estimates.append(self.rack_pose_in_base(scan,prior,tracking=tracking))
                estimates=estimates[-10:]
                for anchor in estimates:
                    consistent=[sample for sample in estimates
                        if math.dist(anchor[:2],sample[:2])<=.009 and abs(wrap(anchor[2]-sample[2]))<=.03]
                    if len(consistent)>=3:
                        result=tuple(median(values) for values in zip(*consistent))
                        if all(math.dist(result[:2],sample[:2])<=.009 and abs(wrap(result[2]-sample[2]))<=.03 for sample in consistent):
                            return result
            except (TransformException, ValueError) as exc:
                last_error=str(exc)
        raise MissionError('RACK_LIDAR_NOT_OBSERVED: no stable three-scan consensus; '+last_error)
    def set_lift(self,angle):
        self.stop(); self.lifter.publish(Int32(data=angle))
        if not self.p['require_lift_feedback']: raise MissionError('Measured lift feedback is required for autonomous operation')
        # In Gazebo 3 degrees is wider than the adapter's contact-height
        # window, so reporting a reached contact setpoint could be premature.
        tolerance = 1 if self.p['sim_mode'] and angle==self.p['lifter_contact_angle'] else 3
        self.wait(lambda:self.lift is not None and abs(self.lift-angle)<=tolerance and 0 <= feedback_time(self)-self.lift_at < .5,
                  self.p.get('lift_timeout_s', 6.),'Lift feedback')
        if not self.p['sim_mode'] and self.p['require_verified_lift']:
            self.wait(lambda:self.verified_lift and time.monotonic()-self.verified_lift_at<.5,2.,'Verified lift endpoint (switch feedback required)')
    def sim_attach(self,name):
        if not self.p['sim_mode']: return
        self.attach.publish(String(data=name)); self.wait(lambda:self.carried==name,3.,'Rack attachment')
    def sim_detach(self,name):
        if not self.p['sim_mode']: return
        self.detach.publish(String(data=name)); self.wait(lambda:self.carried=='',3.,'Rack detachment')
    def refresh_costmaps(self):
        # Await the new payload footprint and transient rack-map delivery before
        # removing old lidar marks. Otherwise planning starts inside a ghost rack.
        ready=self.now()+.6; self.wait(lambda:self.now()>=ready,2.,'Payload map settling')
        for client in self.clear_maps:
            if not client.service_is_ready(): raise MissionError('Costmap clearing service unavailable')
            future=client.call_async(ClearEntireCostmap.Request());self.wait(future.done,3.,'Costmap refresh')
        ready=self.now()+.4;self.wait(lambda:self.now()>=ready,2.,'Costmap update')
    def drop_localization_quality(self):
        self.pose()  # Require live TF and odometry as well as an AMCL estimate.
        if self.scan is None or not 0 <= self.now()-self.scan_at <= .5:
            raise MissionError('Fresh laser scan required for unloading')
        if self.p.get('online_slam',False):
            # /pose is a scan-matching estimate, not AMCL. Require a recent
            # accepted match; a newly stamped TF alone is not localization proof.
            quality=localization_quality(self.covariance,self.now()-self.amcl_stamp,
                self.p['drop_max_amcl_age_s'],self.p['drop_max_xy_sigma_m'],self.p['drop_max_yaw_sigma_rad'])
            if quality['reason'].endswith('amcl'):
                quality['reason']=quality['reason'].replace('amcl','slam')
            if self.covariance is not None and any(self.covariance[i]<=0 for i in (0,7,35)):
                quality=dict(ok=False,reason='missing_slam_covariance')
            self.transition('DROP_LOCALIZATION',source='slam',**quality)
            return quality
        # AMCL need not publish while stationary. Request one laser update
        # instead of treating a quiet, converged filter as a reason to detour.
        age=self.now()-self.amcl_stamp
        if not 0 <= age <= self.p['drop_max_amcl_age_s']:
            if not self.amcl_update.service_is_ready():
                raise MissionError('AMCL refresh service unavailable')
            sent=time.monotonic()
            future=self.amcl_update.call_async(Empty.Request())
            self.wait(future.done,2.,'AMCL refresh request')
            self.wait(lambda:self.amcl_at>sent and 0 <= self.now()-self.amcl_stamp <= self.p['drop_max_amcl_age_s'],
                      2.,'Fresh AMCL unloading estimate')
        quality=localization_quality(self.covariance,self.now()-self.amcl_stamp,
            self.p['drop_max_amcl_age_s'],self.p['drop_max_xy_sigma_m'],self.p['drop_max_yaw_sigma_rad'])
        self.transition('DROP_LOCALIZATION',**quality)
        return quality

    def recover_drop_localization(self,quality):
        if self.p.get('online_slam',False):
            raise MissionError('Online unloading localization unavailable: '+quality['reason'])
        if quality['reason']!='uncertain_amcl':
            raise MissionError('Invalid localization cannot authorize wall recovery')
        if not self.p['use_drop_wall_localization']:
            raise MissionError('Unloading localization uncertain; surveyed wall fallback is disabled')
        self.transition('DROP_WALL_RECOVERY',reason=quality['reason'])
        self.goto(*self.p['end_view_pose'],'wall localization recovery')
        self.prepare_drop_localization()
        if not self.drop_localization_quality()['ok']:
            raise MissionError('Unloading localization remains uncertain after wall correction')

    def navigate_drop(self,slot,drop):
        if self.p.get('release_in_region',False):
            stage=self.p.get('drop_stage_xy',[])[2*slot:2*slot+2]
            if not any(stage):
                stage=[drop[0]+.35*math.cos(drop[2]),drop[1]+.35*math.sin(drop[2])]
            # Turn in the aisle, then translate with the release heading held.
            # Position-only Nav2 arrival at the wall cannot safely turn a rack.
            self.goto(*stage,drop[2],'unloading approach '+str(slot))
            if not self.drop_localization_quality()['ok']:
                raise MissionError('Unloading localization uncertain; keeping lift raised')
            self.approach_region_drop(drop)
            if not self.drop_localization_quality()['ok']:
                raise MissionError('Unloading localization degraded; keeping lift raised')
            return
        circle=self.p.get('exit_obstacle_circle',[0.,0.,0.])
        if circle[2]>0:
            if not release_exit_clear(drop,self.p['exit_distance'],[circle],self.rack_positions.values()):
                raise MissionError('Planned unloading exit corridor is blocked')
            self.goto(drop[0]-.35,drop[1],drop[2],'unloading turn staging')
        if self.p.get('online_slam',False) and self.p.get('online_drop_wall_localization',False):
            if self.p.get('online_drop_stage_in_aisle',False):
                self.stage_online_drop(slot,drop)
            else:
                self.transition('DIRECT_DROP',slot=slot)
                self.goto(*drop,'unload approach '+str(slot))
            self.verify_online_wall_drop(slot,drop)
            return
        # Keep the retired partial-view workflow reproducible, but native
        # missions use map navigation directly to the individual release pose.
        if not self.p['direct_drop_navigation'] or self.p['lidar_mode']=='front120':
            self.goto(*self.p['end_view_pose'],'unloading staging')
            self.prepare_drop_localization()
            if self.p['lidar_mode']=='front120' and self.p['allow_lateral_motion']:
                self.place_front_from_staging(*drop)
            else:self.goto(*drop,'drop slot '+str(slot))
            return
        quality=self.drop_localization_quality()
        recovered=not quality['ok']
        if recovered:self.recover_drop_localization(quality)
        self.transition('DIRECT_DROP',slot=slot)
        self.goto(*drop,'drop slot '+str(slot))
        quality=self.drop_localization_quality()
        if not quality['ok']:
            if recovered:raise MissionError('Unloading localization degraded after recovery')
            self.recover_drop_localization(quality)
            self.goto(*drop,'drop slot '+str(slot))
            if not self.drop_localization_quality()['ok']:
                raise MissionError('Unloading localization degraded after recovery')
        # A requested stationary AMCL update can change map->odom after the
        # goal checker succeeded. Do not release against that old pose check.
        x,y,yaw=self.pose()
        if math.hypot(x-drop[0],y-drop[1])>self.p['drop_position_tolerance_m'] or abs(wrap(yaw-drop[2]))>.15:
            raise MissionError('Unloading pose shifted after localization check')

    def approach_region_drop(self,drop):
        x,y,yaw=self.pose();dx,dy=drop[0]-x,drop[1]-y
        if math.hypot(dx,dy)>.6 or abs(wrap(yaw-drop[2]))>.05:
            raise MissionError('Unloading approach requires aligned heading within 0.60 m')
        g=self.known_map
        if g is None or not 0<=self.now()-(g.header.stamp.sec+g.header.stamp.nanosec*1e-9)<=2.:
            raise MissionError('Fresh known map required for unloading approach')
        c,s=math.cos(yaw),math.sin(yaw);q=g.info.origin.orientation
        origin=(g.info.origin.position.x,g.info.origin.position.y,
                math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        if grid_collision(g.data,g.info.width,g.info.height,g.info.resolution,origin,(x,y,yaw),
                          (c*dx+s*dy)/.45,(-s*dx+c*dy)/.45,0.,True):
            raise MissionError('Unloading approach corridor blocked; keeping lift raised')
        self.transition('REGION_APPROACH',x=drop[0],y=drop[1],yaw=drop[2])
        self.set_source('dock')
        end=self.now()+15.;wall_end=time.monotonic()+15.*wall_scale(self.p)
        try:
            while self.now()<end and time.monotonic()<wall_end:
                self.spin();x,y,yaw=self.pose();dx,dy=drop[0]-x,drop[1]-y
                c,s=math.cos(drop[2]),math.sin(drop[2])
                depth=c*dx+s*dy;lateral=-s*dx+c*dy
                a,b=math.cos(yaw),math.sin(yaw)
                rack=(x+a*SUPPORT_X-b*SUPPORT_Y,y+b*SUPPORT_X+a*SUPPORT_Y,yaw)
                at_wall=(rack[0]+c*depth,rack[1]+s*depth,yaw)
                lateral_ok=(abs(lateral)<=self.p['drop_position_tolerance_m']
                            and self.remaining_drop_lanes_clear(at_wall))
                if (abs(depth)<=.018 and lateral_ok and abs(wrap(drop[2]-yaw))<=.05
                        and self.remaining_drop_lanes_clear(rack)):
                    self.stop();self.wait_dock_stopped();return
                # Preserve an acceptable lateral offset instead of chasing the
                # surveyed center. The normal component still reaches the wall.
                correction=0. if lateral_ok else lateral
                ex,ey=c*depth-s*correction,s*depth+c*correction
                forward=a*ex+b*ey
                cmd=Twist();cmd.linear.x=clamp(2*forward,.12)
                odom=getattr(self,'odom',None)
                if odom is not None:
                    closing=max(0.,math.copysign(1.,forward)*odom.twist.twist.linear.x)
                    if .10*closing+closing*closing/(2*.60)>=abs(forward)-.010:cmd.linear.x=0.
                cmd.linear.y=clamp(2*(-b*ex+a*ey),.08)
                cmd.angular.z=0. if abs(wrap(drop[2]-yaw))<=.05 else clamp(2.5*wrap(drop[2]-yaw),.4)
                self.cmd.publish(cmd)
            raise MissionError('Unloading approach timeout; supervisor='+self.motion_status)
        finally:self.stop()

    def remaining_drop_lanes_clear(self,rack):
        # The loaded hull already includes docking error. Keep an additional
        # 1 cm for future approaches; ordinary release exits retain 2 cm.
        slots=zip(self.p['drop_x'],self.p['drop_y'],self.p['drop_yaw'])
        return all(release_exit_clear(base_for_rack(*goal),max(.35,self.p['exit_distance']),
                                     [],[rack],loaded=True,margin=.01)
                   for index,goal in enumerate(slots) if index>len(self.delivered))

    def settled_release_pose(self,planned):
        if not self.p.get('release_in_region',False):return self.verified_release_pose(planned)
        for attempt in range(2):
            self.stop();self.wait_dock_stopped()
            if not self.drop_localization_quality()['ok']:
                raise MissionError('Unloading localization uncertain; keeping lift raised')
            try:
                return self.verified_release_pose(planned)
            except DropLaneBlocked:
                if attempt:raise
            # Only a lane failure with all region/placement checks passed can
            # authorize this one bounded correction. All other errors propagate.
            self.correct_drop_lane(planned)

    def correct_drop_lane(self,planned):
        x,y,yaw=self.pose();c,s=math.cos(yaw),math.sin(yaw)
        rx=x+c*SUPPORT_X-s*SUPPORT_Y;ry=y+s*SUPPORT_X+c*SUPPORT_Y
        pc,ps=math.cos(planned[2]),math.sin(planned[2])
        lateral=-ps*(planned[0]-rx)+pc*(planned[1]-ry)
        if not .004<abs(lateral)<=min(.08,self.p['drop_position_tolerance_m']):
            raise MissionError('Unloading lane correction outside 8 cm bound')
        # Preserve wall depth and current heading; do not turn beside the wall.
        tx,ty=x-ps*lateral,y+pc*lateral
        rack=(rx-ps*lateral,ry+pc*lateral,yaw)
        hx=max(.0735,self.p['rack_leg_x']+self.p['rack_leg_radius'])
        hy=max(.183,self.p['rack_leg_y']+self.p['rack_leg_radius'])
        region=self.p['drop_region']
        if not all(region[0]<=rack[0]+c*dx-s*dy<=region[1]
                   and region[2]<=rack[1]+s*dx+c*dy<=region[3]
                   for dx in (-hx,hx) for dy in (-hy,hy)):
            raise MissionError('Unloading lane correction would leave destination region')
        if not self.remaining_drop_lanes_clear(rack):
            raise MissionError('Unloading lane correction target remains blocked')
        self.set_source('dock')
        started=self.now();wall_end=time.monotonic()+6.*wall_scale(self.p)
        best=abs(lateral);last_progress=started
        self.transition('DROP_LANE_CORRECTION',x=tx,y=ty,distance_m=abs(lateral))
        try:
            while self.now()-started<6. and time.monotonic()<wall_end:
                self.spin();px,py,pa=self.pose();dx,dy=tx-px,ty-py
                distance=math.hypot(dx,dy);angle=wrap(yaw-pa)
                if (math.hypot(px-x,py-y)>.08 or abs(pc*(px-x)+ps*(py-y))>.015
                        or abs(angle)>.03):
                    raise MissionError('Unloading lane correction deviation')
                if distance<=.004:return  # Caller stops, settles, and verifies again.
                if not MissionNode.short_navigation_clear(self,tx,ty,yaw,.08):
                    raise MissionError('Unloading lane correction needs fresh clear map/scan')
                a,b=math.cos(pa),math.sin(pa);vx=(a*dx+b*dy)/.45;vy=(-b*dx+a*dy)/.45
                transform=self.tf.lookup_transform('base_link',self.scan.header.frame_id,rclpy.time.Time())
                tr=transform.transform.translation;q=transform.transform.rotation
                la=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                if not translation_observed(self.scan.ranges,self.scan.angle_min,
                        self.scan.angle_increment,vx,vy,la,check_forward=True):
                    raise MissionError('Unloading lane correction scan direction unobserved')
                points=[(tr.x+r*math.cos(self.scan.angle_min+i*self.scan.angle_increment+la),
                         tr.y+r*math.sin(self.scan.angle_min+i*self.scan.angle_increment+la))
                        for i,r in enumerate(self.scan.ranges)
                        if math.isfinite(r) and self.scan.range_min<r<self.scan.range_max]
                speed=min(.03,2*distance)
                cmd=Twist();cmd.linear.x=vx*.45*speed/distance;cmd.linear.y=vy*.45*speed/distance
                cmd.angular.z=clamp(2*angle,.10)
                if (swept_collision(points,vx,vy,angle/.45,True)
                        or swept_collision(points,cmd.linear.x,cmd.linear.y,cmd.angular.z,True)):
                    raise MissionError('Unloading lane correction blocked in live scan')
                if distance<best-.002:best=distance;last_progress=self.now()
                if self.now()-last_progress>2.:
                    raise MissionError('Unloading lane correction no progress; supervisor='+self.motion_status)
                self.cmd.publish(cmd)
            raise MissionError('Unloading lane correction timeout')
        finally:self.stop()

    def verified_release_pose(self,planned):
        region=self.p['drop_region']
        if not any(region):return planned
        x,y,yaw=self.pose();c,s=math.cos(yaw),math.sin(yaw)
        rx=x+c*SUPPORT_X-s*SUPPORT_Y;ry=y+s*SUPPORT_X+c*SUPPORT_Y
        hx=max(.0735,self.p['rack_leg_x']+self.p['rack_leg_radius'])
        hy=max(.183,self.p['rack_leg_y']+self.p['rack_leg_radius'])
        for dx in (-hx,hx):
            for dy in (-hy,hy):
                cx=rx+c*dx-s*dy;cy=ry+s*dx+c*dy
                if not (region[0]<=cx<=region[1] and region[2]<=cy<=region[3]):
                    raise MissionError('Rack corner outside destination region; keeping lift raised')
        if self.p.get('release_in_region',False):
            dx,dy=rx-planned[0],ry-planned[1];pc,ps=math.cos(planned[2]),math.sin(planned[2])
            if (abs(pc*dx+ps*dy)>.02 or abs(-ps*dx+pc*dy)>self.p['drop_position_tolerance_m']
                    or abs(wrap(yaw-planned[2]))>.05):
                raise MissionError('Release outside wall depth or lateral tolerance; keeping lift raised')
            if not self.remaining_drop_lanes_clear((rx,ry,yaw)):
                raise DropLaneBlocked('Released rack would block a remaining unloading approach')
        circle=self.p.get('exit_obstacle_circle',[0.,0.,0.])
        if circle[2]>0:
            if not release_exit_clear((x,y,yaw),self.p['exit_distance'],[circle],self.rack_positions.values()):
                raise MissionError('Release exit corridor blocked by fixed object or another rack')
            if self.scan is None or self.now()-self.scan_at>.6:
                raise MissionError('Fresh scan required to verify release exit')
            transform=self.tf.lookup_transform('base_link',self.scan.header.frame_id,rclpy.time.Time())
            tr=transform.transform.translation;q=transform.transform.rotation
            la=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            points=[(tr.x+r*math.cos(self.scan.angle_min+i*self.scan.angle_increment+la),
                     tr.y+r*math.sin(self.scan.angle_min+i*self.scan.angle_increment+la))
                    for i,r in enumerate(self.scan.ranges)
                    if math.isfinite(r) and self.scan.range_min<r<self.scan.range_max]
            if swept_collision(points,self.p['exit_distance']/.45,0.,0.,False,margin=.02):
                raise MissionError('Release exit corridor blocked in live scan')
        return rx,ry,yaw

    def leave_released_rack(self,name,drop):
        """One bounded departure with the operator-approved stand contact."""
        self.transition('LEAVE_LOW_SPEED',rack=name,speed=.06,distance=self.p['exit_distance'])
        self.rack_positions.pop(name,None)
        self.exiting_rack=None;self.exiting_rack_odom=None
        self.publish_rack_map()
        self.set_source('dock')
        x0,y0,a0=self.odom_pose()
        started=last_progress=self.now();best=0.
        wall_deadline=time.monotonic()+18.*wall_scale(self.p)
        try:
            while self.now()-started<18. and time.monotonic()<wall_deadline:
                self.spin();x,y,a=self.odom_pose();dx,dy=x-x0,y-y0
                forward=math.cos(a0)*dx+math.sin(a0)*dy
                lateral=-math.sin(a0)*dx+math.cos(a0)*dy
                if forward>=self.p['exit_distance']-.01:return
                if abs(lateral)>.025 or abs(wrap(a-a0))>.12:
                    raise MissionError('Departure corridor deviation')
                if forward>best+.004:best=forward;last_progress=self.now()
                if self.now()-last_progress>2.5:
                    raise MissionError('Departure no progress')
                remaining=self.p['exit_distance']-forward
                cmd=Twist();cmd.linear.x=min(.06,max(.02,1.5*remaining))
                odom=getattr(self,'odom',None)
                if odom is not None:
                    closing=max(0.,odom.twist.twist.linear.x)
                    if .10*closing+closing*closing/(2*.60)>=remaining-.005:cmd.linear.x=0.
                cmd.angular.z=clamp(2*wrap(a0-a)-2*lateral,.12)
                self.cmd.publish(cmd)
            raise MissionError('Bounded departure timeout')
        finally:
            self.stop();self.rack_positions[name]=drop;self.publish_rack_map()

    def stage_online_drop(self,slot,drop):
        sx,sy,sa=self.drop_field_start
        ax,ay,aa=self.p['start_pose']
        angle=aa-sa
        c,s=math.cos(angle),math.sin(angle)
        dx,dy=drop[0]-ax,drop[1]-ay
        field_x=sx+c*dx+s*dy
        # Turn to the release heading in the center aisle, west of the slot.
        aisle_x=field_x-.18
        aisle_y=self.p['online_drop_field_width_m']/2
        x=ax+c*(aisle_x-sx)-s*(aisle_y-sy)
        y=ay+s*(aisle_x-sx)+c*(aisle_y-sy)
        # Approach the inner column away from already parked racks. Leave the
        # final centimeters to the independent wall measurement, which still
        # uses the original release target.
        lane_x,lane_y=drop[:2]
        column_positions=[c*px+s*py for px,py in zip(self.p['drop_x'],self.p['drop_y'])]
        lane_offset=.05
        if column_positions[slot]<max(column_positions)-lane_offset:
            lane_x-=lane_offset*c
            lane_y-=lane_offset*s
        for attempt in range(2):
            self.transition('DROP_STAGE',slot=slot,x=x,y=y)
            self.goto(x,y,drop[2],'unload aisle '+str(slot))
            self.transition('DROP_LANE',slot=slot,x=lane_x,y=lane_y)
            try:
                self.follow_online_drop_lane(lane_x,lane_y,drop[2])
                return
            except MissionTimeout as exc:
                if attempt:raise
                self.set_source('stop')
                self.wait_for_new_map()
                self.transition('DROP_REPLAN',slot=slot,reason=str(exc),pose=list(self.pose()),
                                map_stamp=self.wall_map_at)

    def follow_online_drop_lane(self,x,y,yaw):
        self.set_source('dock')
        end=self.now()+11.
        wall_end=time.monotonic()+11.*wall_scale(self.p)
        try:
            while True:
                self.spin()
                if self.wall_map is None or not 0<=self.now()-self.wall_map_at<=3.:
                    raise MissionError('ONLINE_MAP_STALE during unloading')
                px,py,a=self.pose()
                dx,dy=x-px,y-py
                heading_error=wrap(yaw-a)
                if abs(heading_error)>.15:
                    raise MissionTimeout('Unloading lost aisle heading')
                if math.hypot(dx,dy)<=.035 and abs(heading_error)<=.04:return
                c,s=math.cos(a),math.sin(a)
                cmd=Twist()
                cmd.linear.x=clamp(1.7*(c*dx+s*dy),.10)
                cmd.linear.y=clamp(1.7*(-s*dx+c*dy),.10)
                cmd.angular.z=clamp(2.*heading_error,.18)
                self.cmd.publish(cmd)
            raise MissionTimeout('Unloading lane did not reach the target under motion supervision')
        finally:
            self.stop()

    def sample_online_drop_walls(self,upper_slot,after):
        def scan_stamp():
            if self.scan is None:
                return -math.inf
            stamp=self.scan.header.stamp
            return stamp.sec+stamp.nanosec*1e-9

        self.wait(lambda:scan_stamp()>after and 0 <= self.now()-scan_stamp() <= .5,
                  1.5,'Fresh unloading wall scan')
        scan=self.scan
        stamp=scan_stamp()
        mx,my,ma=self.pose()
        sx,sy,sa=self.drop_field_start
        ax,ay,aa=self.p['start_pose']
        rotation=aa-sa
        c,s=math.cos(rotation),math.sin(rotation)
        prior=(sx+c*(mx-ax)+s*(my-ay),sy-s*(mx-ax)+c*(my-ay),wrap(ma-rotation))
        try:
            t=self.tf.lookup_transform('base_link',scan.header.frame_id,rclpy.time.Time()).transform
            q=t.rotation
            laser_yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            points=[]
            for i,r in enumerate(scan.ranges):
                if math.isfinite(r) and scan.range_min < r < scan.range_max:
                    a=scan.angle_min+i*scan.angle_increment+laser_yaw
                    points.append((t.translation.x+r*math.cos(a),t.translation.y+r*math.sin(a)))
            (x,y,yaw),rms=two_wall_pose(points,prior,self.p['drop_wall_offset'],
                                       self.p['online_drop_field_width_m'],upper_slot)
        except (TransformException,ValueError) as exc:
            raise MissionError('Unloading wall localization unavailable: '+str(exc)) from exc
        pose=(ax+c*(x-sx)-s*(y-sy),ay+s*(x-sx)+c*(y-sy),wrap(yaw+rotation))
        return stamp,pose,rms

    def verify_online_wall_drop(self,slot,drop):
        # A global scan match guides transit; surveyed wall distances verify
        # both release axes independently without resetting the SLAM map.
        sx,sy,sa=self.drop_field_start
        ax,ay,aa=self.p['start_pose']
        rotation=aa-sa
        field_y=sy-math.sin(rotation)*(drop[0]-ax)+math.cos(rotation)*(drop[1]-ay)
        upper_slot=field_y>self.p['online_drop_field_width_m']/2
        self.stop()
        after=self.now()+.18
        stamp,pose,rms=self.sample_online_drop_walls(upper_slot,after)
        staged=self.p.get('online_drop_stage_in_aisle',False)
        error=math.dist(drop[:2],pose[:2])
        if staged and .10<error<=.14:
            stamp,check,check_rms=self.sample_online_drop_walls(upper_slot,stamp+.12)
            if math.dist(pose[:2],check[:2])>.014 or abs(wrap(pose[2]-check[2]))>.04:
                raise MissionError('Independent unloading wall scans disagree before correction')
            pose,rms=check,max(rms,check_rms)
        for _ in range(2 if staged else 1):
            dx,dy=drop[0]-pose[0],drop[1]-pose[1]
            error=math.hypot(dx,dy)
            yaw_error=wrap(drop[2]-pose[2])
            if error>(.14 if staged else .10) or abs(yaw_error)>.14:
                raise MissionError(f'Unloading wall pose lies outside the local correction envelope ({error:.3f} m)')
            if error<=.020 and abs(yaw_error)<=.04:
                break
            if not self.p['allow_lateral_motion']:
                raise MissionError('Unloading wall correction requires supervised lateral motion')
            # Express the correction in the current navigation frame, using
            # measured body-relative error. reposition executes it in odom.
            mx,my,ma=self.pose()
            delta=wrap(ma-pose[2])
            c,s=math.cos(delta),math.sin(delta)
            step=min(.08,error) if staged else error
            scale=step/error if error else 1.
            self.transition('DROP_WALL_CORRECTION',slot=slot,error_m=error,step_m=step,yaw_error_rad=yaw_error)
            self.reposition(mx+scale*(c*dx-s*dy),my+scale*(s*dx+c*dy),wrap(ma+yaw_error))
            self.stop()
            stamp,pose,rms=self.sample_online_drop_walls(upper_slot,self.now()+.18)
        _,check,check_rms=self.sample_online_drop_walls(upper_slot,stamp+.12)
        if math.dist(pose[:2],check[:2])>.014 or abs(wrap(pose[2]-check[2]))>.04:
            raise MissionError('Independent unloading wall scans disagree')
        max_position_error=max(math.dist(sample[:2],drop[:2]) for sample in (pose,check))
        max_yaw_error=max(abs(wrap(sample[2]-drop[2])) for sample in (pose,check))
        if max_position_error>.025 or max_yaw_error>.08:
            raise MissionError('Unloading wall pose outside release tolerance')
        self.transition('DROP_LOCALIZATION',source='surveyed_walls',ok=True,
                        position_error_m=max_position_error,yaw_error_rad=max_yaw_error,
                        fit_residual_m=max(rms,check_rms))

    def prepare_drop_localization(self):
        # Unloading uses mapped wall geometry and AMCL, never the END QR code.
        x,y,a=self.pose()
        px,py=x,y
        if self.p['use_drop_wall_localization']:
            if self.scan is None or self.now()-self.scan_at>.5:raise MissionError('Fresh unloading wall scan required')
            try:
                t=self.tf.lookup_transform('base_link',self.scan.header.frame_id,rclpy.time.Time()).transform
                q=t.rotation;la=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                points=[]
                for i,r in enumerate(self.scan.ranges):
                    angle=self.scan.angle_min+i*self.scan.angle_increment+la
                    if math.isfinite(r) and self.scan.range_min<r<self.scan.range_max and abs(wrap(angle))<math.pi/4:
                        points.append((t.translation.x+r*math.cos(angle),t.translation.y+r*math.sin(angle)))
                relative,distance=front_wall_pose(points)
                normal=self.p['end_wall_normal_yaw']
                corrected=wrap(normal+relative)
                delta=self.p['drop_wall_offset']-distance-x*math.cos(normal)-y*math.sin(normal)
                px=x+delta*math.cos(normal);py=y+delta*math.sin(normal)
            except (TransformException,ValueError) as exc:raise MissionError('Unloading wall localization unavailable: '+str(exc))
            if abs(wrap(corrected-a))>.35 or abs(delta)>.25:raise MissionError('Mapped wall and localization disagree')
            a=corrected
        if self.p['lidar_mode']=='front120' and self.p['allow_lateral_motion']:
            future=self.amcl_parameters.get_parameters(['update_min_a','update_min_d'])
            self.wait(future.done,2.,'AMCL docking parameters')
            self.amcl_saved=[Parameter(name,value=v.double_value) for name,v in zip(('update_min_a','update_min_d'),future.result().values)]
            future=self.amcl_parameters.set_parameters([Parameter('update_min_a',value=1000.),Parameter('update_min_d',value=1000.)])
            self.wait(future.done,2.,'AMCL local docking hold')
            if not all(r.successful for r in future.result().results):raise MissionError('AMCL refused local docking hold')
        if self.p['use_drop_wall_localization']:
            p=PoseWithCovarianceStamped();p.header.frame_id=self.p['map_frame'];p.header.stamp=self.get_clock().now().to_msg()
            p.pose.pose.position.x=px;p.pose.pose.position.y=py;p.pose.pose.orientation.z=math.sin(a/2);p.pose.pose.orientation.w=math.cos(a/2)
            # A single wall does not measure position along the wall.
            c,s=math.cos(normal),math.sin(normal)
            tangent=max(.0009,self.covariance[0]*s*s+self.covariance[7]*c*c)
            p.pose.covariance[0]=.0004*c*c+tangent*s*s
            p.pose.covariance[7]=.0004*s*s+tangent*c*c
            p.pose.covariance[1]=p.pose.covariance[6]=(.0004-tangent)*c*s
            p.pose.covariance[35]=.0001
            sent=time.monotonic();self.initial.publish(p);self.wait(lambda:self.amcl_at>sent,2.,'Mapped wall localization')
        self.transition('WALL_FIX' if self.p['use_drop_wall_localization'] else 'MAP_ANCHOR',x=px,y=py,yaw=a)
        self.refresh_costmaps()
        # Use the fused post-reset transform used by the costmaps as well.
        # The first AMCL scan can refine the wall reset by a centimetre;
        # mixing the pre-refinement pose with that map makes tight turns stall.
        self.drop_anchor=(*self.pose(),*self.odom_pose())
    def place_front_from_staging(self,x,y,yaw):
        # Freeze a short local frame from mapped-wall/AMCL localization.
        # Turning a partial scanner can shift AMCL position; it must not move
        # the physical drop target after the staging frame has been established.
        px,py,a,ox,oy,oa=self.drop_anchor
        theta=oa-a;c,s=math.cos(theta),math.sin(theta)
        view_heading=wrap(theta+self.p['end_view_pose'][2])
        tx,ty=ox+c*(x-px)-s*(y-py),oy+s*(x-px)+c*(y-py)
        self.transition('LOCAL_DROP',x=x,y=y)
        # Once both outer slots are occupied, center the loaded body in the
        # aisle before turning toward the inner slots.
        if len(self.delivered)>=2:
            center_y=self.p['end_view_pose'][1]
            self.move_front_local(ox-s*(center_y-py),oy+c*(center_y-py),view_heading,view_heading,5.)
            heading=wrap(theta+math.copysign(math.pi/2,y-center_y))
            # Move west along the aisle before entering the slot row. A
            # diagonal shortcut sweeps the load into an already delivered rack.
            mx,my=ox+c*(x-px)-s*(center_y-py),oy+s*(x-px)+c*(center_y-py)
            # This is an aisle waypoint, not the release pose. Accept the
            # preceding centering residual instead of requesting an unnecessary
            # half-turn because the waypoint is a few millimetres behind.
            self.move_front_local(mx,my,heading,heading,8.,position_tolerance=.02)
            self.move_front_local(tx,ty,heading,wrap(yaw+theta),10.)
            return
        self.move_front_local(tx,ty,view_heading,wrap(yaw+theta),18.)
    def reseed_localization(self):
        # AMCL otherwise applies the entire held translation/turn in one
        # motion-model update, which can create a very broad particle cloud.
        # The continuous map/odom transform still contains the staging-anchored
        # local odometry pose. Re-seed there before re-enabling scan updates.
        x,y,a=self.pose()
        p=PoseWithCovarianceStamped();p.header.frame_id=self.p['map_frame']
        p.header.stamp=self.get_clock().now().to_msg()
        p.pose.pose.position.x=x;p.pose.pose.position.y=y
        p.pose.pose.orientation.z=math.sin(a/2);p.pose.pose.orientation.w=math.cos(a/2)
        p.pose.covariance[0]=.0004;p.pose.covariance[7]=.0004;p.pose.covariance[35]=.0004
        sent=time.monotonic();self.initial.publish(p)
        self.wait(lambda:self.amcl_at>sent,2.,'Local odometry localization handoff')
    def restore_amcl(self,cleanup=False):
        if self.amcl_saved is None:return
        if not cleanup:self.reseed_localization()
        future=self.amcl_parameters.set_parameters(self.amcl_saved)
        if cleanup:
            end=time.monotonic()+2.
            while rclpy.ok() and not future.done() and time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.02)
        else:self.wait(future.done,2.,'Restore laser localization updates')
        if not future.done() or not all(r.successful for r in future.result().results):
            if cleanup:self.get_logger().error('AMCL update restoration failed; restart localization before the next mission')
            else:raise MissionError('AMCL update restoration failed')
        else:
            self.amcl_saved=None
            if not cleanup:self.publish_rack_map()
    def move_front_local(self,tx,ty,heading,final_heading,timeout,position_tolerance=.008):
        xx,yy,aa=self.odom_pose();ex,ey=tx-xx,ty-yy
        if math.cos(heading)*ex+math.sin(heading)*ey < -position_tolerance:
            lateral=-math.sin(heading)*ex+math.cos(heading)*ey
            heading=wrap(heading+math.copysign(math.pi/2,lateral if abs(lateral)>.001 else 1.))
        if abs(wrap(heading-aa))>.012:self.rotate_odom(heading)
        self.set_source('dock');end=self.now()+timeout
        while self.now()<end:
            self.spin();xx,yy,aa=self.odom_pose();ex,ey=tx-xx,ty-yy
            if math.hypot(ex,ey)<position_tolerance:break
            cmd=Twist()
            cmd.linear.x=max(0.,min(.12,2*(math.cos(aa)*ex+math.sin(aa)*ey)))
            cmd.linear.y=clamp(2*(-math.sin(aa)*ex+math.cos(aa)*ey),self.p['front_lateral_speed'])
            cmd.angular.z=clamp(2.5*wrap(heading-aa),.4)
            self.cmd.publish(cmd)
        else:
            self.stop();raise MissionError('Local front/lateral translation timeout')
        self.stop();self.rotate_odom(final_heading)
    def run(self):
        error=None
        docking_target=None
        try:
            self.initialize()
            if self.blue_fixed_route is not None:
                from .blue_fixed_route import execute_blue_fixed_route

                execute_blue_fixed_route(self, self.blue_fixed_route, MissionError)
            else:
                departure=self.p.get('start_departure_xy',[0.,0.])
                if any(departure):
                    px,py,yaw=self.pose()
                    if (len(departure)!=2 or not all(math.isfinite(v) for v in departure)
                            or math.hypot(departure[0]-px,departure[1]-py)>.30 or self.loaded):
                        raise MissionError('START departure requires an empty base within 0.30 m of the surveyed exit')
                    self.transition('START_DEPARTURE',x=departure[0],y=departure[1])
                    self.reposition(*departure,yaw,timeout=8.,position_tolerance=.015)
                # Replan the remaining schedule using actual estimated pose after each drop.
                remaining=[i for i,name in enumerate(self.p['rack_names']) if name not in self.delivered]
                # The course sheet fixes the visit order; the scheduler only ranks by
                # travel cost, so honour an explicit order when one is configured.
                # Comma separated ("A,B,C,D"); empty keeps the scheduler's choice.
                configured=[n.strip() for n in str(self.p.get('pickup_order') or '').split(',')
                            if n.strip()]
                forced=[self.p['rack_names'].index(n) for n in configured]
                if forced and sorted(forced)!=list(range(len(self.p['rack_names']))):
                    raise MissionError('pickup_order must name every rack exactly once')
                if forced:
                    self.get_logger().info('[任务] 按配置顺序执行：'+'→'.join(
                        self.p['rack_names'][j] for j in forced))
                while remaining:
                    x,y,heading=self.pose()
                    racks={j:(self.p['rack_x'][j],self.p['rack_y'][j],self.p['rack_yaw'][j]) for j in remaining}
                    drops=list(zip(self.p['drop_x'],self.p['drop_y'],self.p['drop_yaw']))[len(self.delivered):]
                    if forced:
                        order=[j for j in forced if j in remaining]
                    else:
                        try:
                            order=pickup_order((x,y,heading),racks,drops,self.p['dock_distance'],self.p['exit_distance'],
                                               [self.rack_positions[n] for n in self.delivered],self.p['schedule_turn_cost_m_per_rad'])
                        except ValueError as e:
                            raise MissionError(str(e)) from e
                    self.transition('PICKUP_PLAN',order=[self.p['rack_names'][j] for j in order])
                    i=order[0]
                    name=self.p['rack_names'][i]; sim_name='rack_'+name.lower(); yaw=self.p['rack_yaw'][i]
                    rx,ry=self.p['rack_x'][i],self.p['rack_y'][i]; dist=self.p['dock_distance']
                    qr_distance=self.p['rack_qr_view_distance_m']
                    separate_view=self.p['rack_docking_source']=='lidar' and qr_distance>dist
                    if separate_view:
                        side=self.p['rack_qr_view_left_m'][i]
                        vx=rx-qr_distance*math.cos(yaw)-side*math.sin(yaw)
                        vy=ry-qr_distance*math.sin(yaw)+side*math.cos(yaw)
                        view=self.p.get('rack_qr_view_xy',[])[2*i:2*i+2]
                        if any(view):vx,vy=view
                        view_yaw=yaw if self.p.get('rack_qr_face_on',False) else math.atan2(ry-vy,rx-vx)
                        self.goto(vx,vy,view_yaw,'rack '+name+' QR view')
                        self.confirm_qr_with_search(self.p['rack_codes'][i],self.p['rack_qr_prefixes'][i],view_yaw,.08)
                    offset=self.p['rack_dock_view_left_m'][i]
                    if name=='A':offset+=self.p['rack_a_view_left_m']
                    view=self.p.get('rack_dock_view_xy',[])[2*i:2*i+2]
                    if not any(view):
                        view=(rx-dist*math.cos(yaw)-offset*math.sin(yaw),
                              ry-dist*math.sin(yaw)+offset*math.cos(yaw))
                    refine=self.p.get('rack_dock_refine_xy',[])[2*i:2*i+2]
                    MissionNode.approach_rack_view(self,view,refine,yaw,'rack '+name)
                    approach=(self.align_rack_lidar(self.p['rack_qr_prefixes'][i],yaw) if separate_view
                              else self.align_rack(self.p['rack_codes'][i],self.p['rack_qr_prefixes'][i],yaw))
                    if self.p['rack_docking_source']=='lidar':
                        docking_target=(name,self.rack_positions.pop(name))
                        self.publish_rack_map();self.refresh_costmaps()
                    self.transition('DOCK',rack=name)
                    if self.p.get('rack_docking_source')=='lidar':
                        if self.p['rack_lidar_closed_loop']:
                            self.dock_with_live_lidar(approach)
                        else:
                            self.drive(*approach,rack_docking=True)
                    else:
                        self.drive(*approach)
                    self.transition('LIFT',rack=name)
                    if self.p['sim_mode']:
                        self.set_lift(self.p['lifter_contact_angle']); self.sim_attach(sim_name)
                        self.loaded=True;self.heartbeat()
                    self.set_lift(self.p['lifter_up_angle']); self.loaded=True; self.heartbeat()
                    docking_target=None
                    self.rack_positions.pop(name,None); self.publish_rack_map()
                    self.refresh_costmaps()
                    slot=len(self.delivered); drop=(self.p['drop_x'][slot],self.p['drop_y'][slot],self.p['drop_yaw'][slot])
                    self.navigate_drop(slot,base_for_rack(*drop))
                    drop=self.settled_release_pose(drop)
                    self.transition('RELEASE',rack=name)
                    if self.p['sim_mode']:
                        self.set_lift(self.p['lifter_contact_angle']); self.sim_detach(sim_name)
                    ox,oy,oa=self.odom_pose()
                    self.exiting_rack_odom=(ox+math.cos(oa)*SUPPORT_X-math.sin(oa)*SUPPORT_Y,
                        oy+math.sin(oa)*SUPPORT_X+math.cos(oa)*SUPPORT_Y,oa)
                    self.set_lift(self.p['lifter_down_angle']); self.loaded=False; self.heartbeat()
                    self.exiting_rack=name
                    self.rack_positions[name]=drop; self.publish_rack_map()
                    # Drive forward out of the rack, including in front120 mode.
                    if self.p.get('release_in_region',False):
                        self.leave_released_rack(name,drop)
                    else:self.drive(self.p['exit_distance'],drop[2])
                    self.exiting_rack=None;self.exiting_rack_odom=None;self.publish_rack_map()
                    self.restore_amcl()
                    if self.p['lidar_mode']=='front120':self.refresh_costmaps()
                    self.delivered.append(name); remaining.remove(i)
                    self.transition('DELIVERED',rack=name)
                self.goto(*self.p['end_view_pose'],'final END view')
                self.transition('FINISH_SCAN',delivered=self.delivered)
                self.end_gate.publish(Bool(data=True))
                self.confirm_qr_with_search('END',None,self.p['end_view_pose'][2],.08)
                self.transition('DONE',delivered=self.delivered)
        except (MissionError,KeyboardInterrupt) as e:
            error=str(e) or 'Interrupted'; self.transition('FAILED',reason=error,carrying=self.loaded)
        finally:
            if docking_target is not None and not self.loaded:
                self.rack_positions[docking_target[0]]=docking_target[1]
                self.publish_rack_map()
            # Keep a carried rack raised on failure; do not drop outside END.
            self.source='stop'; self.heartbeat(); self.stop()
            self.end_gate.publish(Bool(data=False))
            self.restore_amcl(cleanup=True)
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
                for _ in range(10): rclpy.spin_once(self,timeout_sec=.02)
            success=error is None and self.state=='DONE' and len(self.delivered)==len(self.p['rack_names'])
            report=dict(success=success,reason=error if success or error else 'Interrupted before all deliveries completed',delivered=self.delivered,
                elapsed_s=None if self.game_start is None else self.now()-self.game_start,
                carrying=self.loaded,lidar_mode=self.p['lidar_mode'],events=self.events)
            path=os.path.expanduser(self.p['report_path']); os.makedirs(os.path.dirname(os.path.abspath(path)),exist_ok=True)
            with open(path,'w') as f: json.dump(report,f,indent=2)
        return success


def main(args=None):
    rclpy.init(args=args); node=MissionNode()
    try: success=node.run()
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    if not success: raise SystemExit(1)
