"""Successful-run residuals and the measured C-rack breakaway overshoot."""
import json,math,sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import pytest,yaml
pytest.importorskip('rclpy')
ROOT=Path(__file__).resolve().parents[1]
for package in ('jar_navigation','jar_mission_control'):sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from jar_mission_control.mission_node import MissionNode
from jar_navigation.safety import base_for_rack
from jar_mission_control.rack_lidar import advance_rack_prior
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from test_dock_settle import measured_rack
FIXTURE=json.loads((ROOT/'tests/fixtures/dock_rriPdj.json').read_text())


def test_position_navigation_does_not_optimize_final_yaw_twice():
    p=yaml.safe_load((ROOT/'ros2_ws/src/jar_navigation/config/nav2_omni.yaml').read_text())['controller_server']['ros__parameters']
    assert 'GoalAngleCritic' not in p['FollowPath']['critics']
    assert p['FollowPath']['TwirlingCritic']['enabled']
    assert p['position_goal_checker']['yaw_goal_tolerance']>math.pi


def test_recorded_breakaway_brakes_before_old_distance_trigger(monkeypatch):
    rows=FIXTURE['overspeed_samples'];index=[0];origin=rows[0]['pose'];odom=Odometry()
    class Stopped(Exception):pass
    fake=NS(p={},now=lambda:rows[index[0]]['t'],odom_pose=lambda:tuple(rows[index[0]]['pose']),
        odom=odom,set_source=Mock(),stop=Mock(),transition=Mock(),cmd=Mock(),motion_status='ready')
    def settled():
        if index[0]:raise Stopped()
        return tuple(origin)
    fake.wait_dock_stopped=settled
    def spin():
        index[0]+=1
        v=rows[index[0]]['velocity'];odom.twist.twist.linear.x,odom.twist.twist.linear.y,odom.twist.twist.angular.z=v
    fake.spin=spin
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',fake.now)
    with pytest.raises(Stopped):MissionNode.dock_with_stopped_lidar(fake,measured_rack(.0346878168,-.0030342032,-.0089144054))
    dx,dy=rows[index[0]]['pose'][0]-origin[0],rows[index[0]]['pose'][1]-origin[1]
    forward=math.cos(origin[2])*dx+math.sin(origin[2])*dy
    assert forward<.025, 'stop before the old 30 mm trigger and ensuing overshoot'
    assert rows[index[0]]['t']<1795562605.95
    fake.stop.assert_called()


@pytest.mark.parametrize('rack,residual',[(k,r) for k,r in enumerate(FIXTURE['residuals']) if r['step']==0])
@pytest.mark.parametrize('gain,delay',[(1.,0.),(1.,.10),(1.5,.10)])
def test_recorded_initial_residuals_converge_with_delayed_feedback(monkeypatch,rack,residual,gain,delay):
    from collections import deque
    dt=.025;clock=[0.];pose=[0.,0.,0.];velocity=[0.,0.,0.];command=[Twist()];events=[]
    queue=deque([Twist()] * round(delay/dt));odom=Odometry()
    fake=NS(p={'sim_mode':False,'rack_dock_use_odom_finish':True},now=lambda:clock[0],
        odom_pose=lambda:tuple(pose),odom=odom,motion_status='ready',set_source=Mock(),
        cmd=NS(publish=lambda msg:command.__setitem__(0,msg)),
        transition=lambda state,**kw:events.append((state,kw)))
    fake.stop=lambda:fake.cmd.publish(Twist())
    def spin():
        clock[0]=round(clock[0]+dt,9);queue.append(command[0]);cmd=queue.popleft()
        target=(gain*cmd.linear.x,gain*cmd.linear.y,cmd.angular.z)
        for i in range(3):
            limit=(.6 if i<2 else 1.5)*dt
            velocity[i]+=max(-limit,min(limit,(target[i]-velocity[i])*.4))
        c,s=math.cos(pose[2]),math.sin(pose[2])
        pose[0]+=dt*(c*velocity[0]-s*velocity[1]);pose[1]+=dt*(s*velocity[0]+c*velocity[1]);pose[2]+=dt*velocity[2]
        odom.twist.twist.linear.x,odom.twist.twist.linear.y,odom.twist.twist.angular.z=velocity
        odom.header.stamp.sec,odom.header.stamp.nanosec=divmod(round(clock[0]*1e9),1_000_000_000)
    fake.spin=spin;fake.wait_dock_stopped=lambda:MissionNode.wait_dock_stopped(fake)
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',fake.now)
    prior=measured_rack(residual['x'],residual['y'],residual['yaw'])
    MissionNode.dock_with_stopped_lidar(fake,prior)
    error=base_for_rack(*advance_rack_prior(prior,(0.,0.,0.),tuple(pose)))
    assert abs(error[0])<.008 and abs(error[1])<.009 and abs(error[2])<.045
    assert events[-1][0]=='RACK_DOCK_ODOM_VERIFIED'
    assert clock[0]<5.5
    print('RESIDUAL_MODEL',rack,gain,delay,round(clock[0],3),'steps',len([e for e in events if e[0]=='RACK_STOPPED_ALIGNMENT'])-1)


@pytest.mark.parametrize('heading,vy,wz,lateral,turn',[
    (.05,0.,0.,True,True),(.09,0.,0.,False,True),
    (.05,.12,0.,False,True),(.05,0.,.35,True,False)])
def test_outside_leg_alignment_combines_only_small_angles_and_brakes(heading,vy,wz,lateral,turn):
    from jar_navigation.safety import SUPPORT_X,SUPPORT_Y
    clock=[0.];step=[0];odom=Odometry();odom.twist.twist.linear.y=vy;odom.twist.twist.angular.z=wz
    fake=NS(p={'sim_mode':False},set_source=Mock(),stop=Mock(),transition=Mock(),cmd=Mock(),
        odom_pose=lambda:(0.,0.,0.),odom=odom,now=lambda:clock[0],scan=None,
        motion_status='ready',motion_status_at=0.)
    def spin():
        step[0]+=1;clock[0]=step[0]*.1
        fake.scan=NS(header=NS(stamp=NS(sec=0,nanosec=step[0]*100_000_000)))
    fake.spin=spin
    samples=iter([(.36,.03,heading)]*3+[(SUPPORT_X,SUPPORT_Y,0.)]*4)
    fake.rack_pose_in_base=lambda *args,**kw:next(samples)
    MissionNode.dock_with_live_lidar(fake,(.36,.03,heading))
    cmd=fake.cmd.publish.call_args_list[0].args[0]
    assert cmd.linear.x==0.
    assert (cmd.linear.y>0)==lateral and (cmd.angular.z>0)==turn
    assert abs(cmd.linear.y)<=.08 and abs(cmd.angular.z)<=.25
