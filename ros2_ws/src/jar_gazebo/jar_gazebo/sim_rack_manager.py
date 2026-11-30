"""Measured lift feedback and guarded Harmonic attachment adapter.

Ground truth only rejects impossible attachments in this simulator adapter.
Navigation and mission control never consume ground truth.
"""
import math
import time
import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty, Float64, Int32, String

from jar_navigation.safety import SUPPORT_X, SUPPORT_Y, DOCK_TOL_X, DOCK_TOL_Y

RACKS=['rack_'+c for c in 'abcd']


class SimRackManager(Node):
    def __init__(self):
        super().__init__('sim_rack_manager')
        self.robot=None; self.poses={}; self.states={}; self.requested=None
        self.lift=None; self.angle=0; self.lift_at=-1e9
        self.fork=self.create_publisher(Float64,'/sim_fork_cmd',10)
        parts=json.loads((Path(get_package_share_directory('jar_gazebo'))/'models/jar_robot/cad_kinematics.json').read_text())
        self.cad=[]
        for part in parts:
            for key,suffix in [('delta_x','x'),('delta_z','z'),('delta_pitch','r')]:
                self.cad.append((self.create_publisher(Float64,'/cad/cad_%02d_%s_joint'%(part['index'],suffix),10),part[key]))
        self.feedback=self.create_publisher(Int32,'/lifter_state',10)
        self.carried=self.create_publisher(String,'/sim/carried_rack',10)
        self.attach={r:self.create_publisher(Empty,'/sim/attach_'+r,10) for r in RACKS}
        self.detach={r:self.create_publisher(Empty,'/sim/detach_'+r,10) for r in RACKS}
        self.create_subscription(Int32,'/lifter_command',self.lift_cmd,10)
        self.create_subscription(JointState,'/joint_states',self.joints,10)
        self.create_subscription(String,'/sim/attach_rack',self.attach_cmd,10)
        self.create_subscription(String,'/sim/detach_rack',self.detach_cmd,10)
        self.create_subscription(PoseStamped,'/sim_gt_pose',lambda m:setattr(self,'robot',m.pose),10)
        for r in RACKS:
            self.create_subscription(PoseStamped,'/sim/'+r+'_pose',lambda m,r=r:self.poses.update({r:m.pose}),10)
            self.create_subscription(String,'/sim/'+r+'_attached',lambda m,r=r:self.state(m,r),10)
        self.create_timer(.1,self.tick)

    def lift_cmd(self,msg):
        self.angle=max(0,min(90,msg.data))

    def joints(self,msg):
        if 'lift_joint' in msg.name:
            self.lift=msg.position[msg.name.index('lift_joint')]; self.lift_at=self.get_clock().now().nanoseconds*1e-9

    def attach_cmd(self,msg):
        r=msg.data
        if r not in self.poses or self.robot is None or self.lift is None: return
        p,q=self.poses[r],self.robot
        dx,dy=p.position.x-q.position.x,p.position.y-q.position.y
        yaw=2*math.atan2(q.orientation.z,q.orientation.w)
        longitudinal=math.cos(yaw)*dx+math.sin(yaw)*dy
        lateral=-math.sin(yaw)*dx+math.cos(yaw)*dy
        rack_yaw=2*math.atan2(p.orientation.z,p.orientation.w)
        yaw_error=math.atan2(math.sin(rack_yaw-yaw),math.cos(rack_yaw-yaw))
        # The rack has two opposing entry sides. Check parallel alignment
        # modulo pi while retaining the same 5-degree docking tolerance.
        yaw_error=min(abs(yaw_error),abs(math.pi-abs(yaw_error)))
        if (abs(longitudinal-SUPPORT_X)>DOCK_TOL_X or abs(lateral-SUPPORT_Y)>DOCK_TOL_Y
                or abs(yaw_error)>math.radians(5) or not .080<self.lift<.086):
            self.get_logger().error(f'Attachment rejected: {r}, offset=({longitudinal:.3f},{lateral:.3f}), lift={self.lift:.3f}')
            return
        if self.requested not in (None,r): return
        self.requested=r; self.attach[r].publish(Empty())

    def detach_cmd(self,msg):
        r=msg.data
        if r in self.detach and self.lift is not None and self.lift<.086:
            self.requested=None; self.detach[r].publish(Empty())

    def state(self,msg,r):
        self.states[r]=msg.data
        if msg.data=='attached' and r!=self.requested: self.detach[r].publish(Empty())

    def tick(self):
        # Harmonic's stock plugin starts attached. Await actual detached state.
        for r in RACKS:
            if r!=self.requested and self.states.get(r)!='detached': self.detach[r].publish(Empty())
        self.fork.publish(Float64(data=self.angle/90*.10006))
        fraction=max(0.,min(1.,(self.lift or 0.)/.10006))
        for pub,delta in self.cad:pub.publish(Float64(data=fraction*delta))
        if self.lift is not None and 0 <= self.get_clock().now().nanoseconds*1e-9-self.lift_at < .5:
            self.feedback.publish(Int32(data=round(self.lift/.10006*90)))
        carried=self.requested if self.states.get(self.requested)=='attached' else ''
        self.carried.publish(String(data=carried))


def main(args=None):
    rclpy.init(args=args); n=SimRackManager()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    except RCLError:
        if rclpy.ok(): raise
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
