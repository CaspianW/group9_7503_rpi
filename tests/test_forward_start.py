"""Forward/backward speed increases retain braking and original route targets."""
import math,sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
from collections import deque
import pytest
pytest.importorskip('rclpy')
ROOT=Path(__file__).resolve().parents[1]
for package in ('jar_navigation','jar_mission_control'):sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from jar_mission_control.mission_node import MissionNode
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry,OccupancyGrid


def motion_model(monkeypatch,*,pose=(0.,0.,0.),gain=1.):
    position=list(pose);clock=[10.];velocity=[0.,0.];command=[Twist()];queue=deque([Twist()]*2);commands=[]
    fake=NS(p={'allow_lateral_motion':True,'lidar_mode':'full'},now=lambda:clock[0],
        pose=lambda:tuple(position),odom_pose=lambda:tuple(position),odom=Odometry(),
        set_source=Mock(),transition=Mock(),motion_status='ready')
    def publish(msg):command[0]=msg;commands.append(msg)
    fake.cmd=NS(publish=publish);fake.stop=lambda:publish(Twist())
    def spin():
        clock[0]=round(clock[0]+.05,9);queue.append(command[0]);cmd=queue.popleft()
        for i,target in enumerate((cmd.linear.x,cmd.linear.y)):
            velocity[i]+=max(-.03,min(.03,.5*(gain*target-velocity[i])))
        c,s=math.cos(position[2]),math.sin(position[2])
        position[0]+=.05*(c*velocity[0]-s*velocity[1]);position[1]+=.05*(s*velocity[0]+c*velocity[1])
        fake.odom.twist.twist.linear.x,fake.odom.twist.twist.linear.y=velocity
        fake.odom.header.stamp.sec,fake.odom.header.stamp.nanosec=divmod(round(clock[0]*1e9),1_000_000_000)
    fake.spin=spin;fake.wait_dock_stopped=lambda:MissionNode.wait_dock_stopped(fake)
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',fake.now)
    return fake,position,clock,commands


@pytest.mark.parametrize('direction',[-1.,1.])
@pytest.mark.parametrize('axis,limit',[(0,.20),(1,.14)])
@pytest.mark.parametrize('gain',[1.,1.5])
def test_position_adjustment_speeds_and_stopped_error(monkeypatch,direction,axis,limit,gain):
    fake,pose,clock,commands=motion_model(monkeypatch,gain=gain)
    target=[0.,0.];target[axis]=direction*.4
    MissionNode.reposition(fake,*target,0.,position_tolerance=.015)
    fake.wait_dock_stopped()
    speeds=[abs(cmd.linear.x if axis==0 else cmd.linear.y) for cmd in commands]
    assert max(speeds)==pytest.approx(limit)
    assert math.dist(pose[:2],target)<.02
    assert clock[0]-10.<6.


@pytest.mark.parametrize('gain',[1.,1.5])
def test_faster_exit_brakes_and_preserves_released_rack(monkeypatch,gain):
    fake,pose,clock,commands=motion_model(monkeypatch,gain=gain)
    fake.p={'exit_distance':.34};drop=(1.,1.,0.);fake.rack_positions={'D':drop};fake.publish_rack_map=Mock()
    MissionNode.leave_released_rack(fake,'D',drop)
    fake.wait_dock_stopped()
    assert max(cmd.linear.x for cmd in commands)==.06
    assert .33<=pose[0]<=.35 and abs(pose[1])<.001
    assert fake.rack_positions=={'D':drop}
    assert clock[0]-10.<8.


@pytest.mark.parametrize('gain',[1.,1.5])
def test_faster_reverse_drop_keeps_wall_depth_and_lateral_offset(monkeypatch,gain):
    fake,pose,clock,commands=motion_model(monkeypatch,pose=(2.48,.62,math.pi),gain=gain)
    fake.p={'drop_position_tolerance_m':.08};fake.remaining_drop_lanes_clear=Mock(return_value=True)
    wall=OccupancyGrid();wall.info.width=200;wall.info.height=120;wall.info.resolution=.02
    wall.data=[0]*(200*120);wall.header.stamp.sec=10;fake.known_map=wall
    MissionNode.approach_region_drop(fake,(2.83,.57,math.pi))
    assert max(abs(cmd.linear.x) for cmd in commands)==.12
    assert abs(pose[0]-2.83)<.02 and pose[1]==pytest.approx(.62)
    assert clock[0]-10.<6.
