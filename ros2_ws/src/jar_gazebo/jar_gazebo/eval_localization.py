"""Timestamp-matched AMCL error against the known simulation world/map frame."""
import csv
import json
import math
import os
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped


def sample(msg, covariance=False):
    p=msg.pose.pose if covariance else msg.pose
    q=p.orientation
    return (msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
            p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))


class EvalLocalization(Node):
    def __init__(self):
        super().__init__('eval_localization')
        self.declare_parameter('duration_s',200.)
        self.declare_parameter('csv_path','~/eval_localization.csv')
        self.declare_parameter('match_tol_s',.05)
        self.truth=deque(maxlen=1500);self.pending=deque(maxlen=10);self.rows=[];self.finished=False
        self.create_subscription(PoseStamped,'/sim_gt_pose',self.on_truth,qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',self.on_amcl,qos_profile_sensor_data)

    def on_truth(self,msg): self.truth.append(sample(msg));self.match()
    def on_amcl(self,msg): self.pending.append(sample(msg,True));self.match()
    def match(self):
        if self.finished or not self.truth:return
        while self.pending:
            t,x,y,a=self.pending[0]
            best=min(self.truth,key=lambda v:abs(v[0]-t))
            if abs(best[0]-t)>self.get_parameter('match_tol_s').value:
                if t>self.truth[-1][0]:return
                self.pending.popleft();continue
            self.pending.popleft();_,gx,gy,ga=best
            self.rows.append(dict(t=t,gt_x=gx,gt_y=gy,gt_yaw=ga,amcl_x=x,amcl_y=y,amcl_yaw=a,
                                  err_pos=math.hypot(x-gx,y-gy),err_yaw=math.atan2(math.sin(a-ga),math.cos(a-ga))))

    def finish(self):
        if self.finished:return
        self.finished=True
        if not self.rows:return
        path=os.path.expanduser(self.get_parameter('csv_path').value)
        with open(path,'w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(self.rows[0]));writer.writeheader();writer.writerows(self.rows)
        errors=[r['err_pos'] for r in self.rows]
        with open(os.path.splitext(path)[0]+'.json','w') as f:
            json.dump(dict(samples=len(errors),mean_position_error_m=sum(errors)/len(errors),max_position_error_m=max(errors)),f,indent=2)


def main(args=None):
    rclpy.init(args=args);n=EvalLocalization()
    try:rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    except RCLError:
        if rclpy.ok():raise
    finally:
        n.finish();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
