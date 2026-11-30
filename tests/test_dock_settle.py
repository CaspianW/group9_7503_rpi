"""Offline braking handoff and bounded near-rack corrections."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
ROOT=Path(__file__).resolve().parents[1]
for package in ('jar_mission_control','jar_navigation'):
    sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from jar_mission_control.mission_node import MissionNode,MissionError,LocalizationUnavailable
from jar_mission_control.rack_lidar import advance_rack_prior
from jar_navigation.safety import SUPPORT_X,SUPPORT_Y,base_for_rack


def robot_model(monkeypatch,*,feedback='normal',source_spins=0):
    clock=[0.];pose=[0.,0.,0.];command=[Twist()];moves=[];events=[]
    fake=SimpleNamespace(p={'sim_mode':False,'rack_dock_use_odom_finish':True},
        now=lambda:0. if feedback=='frozen_clock' else clock[0],odom=Odometry(),odom_at=0.,
        motion_status='ready')
    def publish(msg):
        command[0]=msg
        if msg.linear.x or msg.linear.y or msg.angular.z:moves.append(clock[0])
    fake.cmd=SimpleNamespace(publish=publish)
    fake.stop=lambda:publish(Twist())
    def spin():
        clock[0]=round(clock[0]+.05,9)
        if feedback=='stale':return
        cmd=command[0]
        # The failed run still measured about 0.13 m/s when zero was sent.
        # Model 150 ms of braking, followed by ordinary command tracking.
        vx=.13 if clock[0]<=.151 or feedback=='moving' else cmd.linear.x
        vy=cmd.linear.y;wz=cmd.angular.z
        if feedback=='pose_drift':vx=.08
        c,s=math.cos(pose[2]),math.sin(pose[2])
        pose[0]+=.05*(c*vx-s*vy);pose[1]+=.05*(s*vx+c*vy);pose[2]+=.05*wz
        msg=Odometry();p=msg.pose.pose
        p.position.x,p.position.y=pose[:2]
        p.orientation.z=math.sin(pose[2]/2);p.orientation.w=math.cos(pose[2]/2)
        msg.twist.twist.linear.x=0. if feedback=='pose_drift' else vx
        msg.twist.twist.linear.y=vy;msg.twist.twist.angular.z=wz
        stamp=.05 if feedback=='duplicate' else clock[0]+(10. if feedback=='future' else 0.)
        msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(round(stamp*1e9),1_000_000_000)
        fake.odom=msg
        fake.odom_at=clock[0]
    fake.spin=spin
    def source(_):
        fake.stop()
        for _ in range(source_spins):spin()
    fake.set_source=source
    fake.odom_pose=MissionNode.odom_pose.__get__(fake)
    fake.wait_dock_stopped=lambda:MissionNode.wait_dock_stopped(fake)
    fake.transition=lambda state,**details:events.append((state,details))
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',lambda:clock[0])
    return fake,clock,pose,command,moves,events


def measured_rack(forward,left,yaw):
    return (forward+math.cos(yaw)*SUPPORT_X-math.sin(yaw)*SUPPORT_Y,
            left+math.sin(yaw)*SUPPORT_X+math.cos(yaw)*SUPPORT_Y,yaw)


@pytest.mark.parametrize('left',[0.,.012,-.032])
def test_recorded_residual_finishes_without_repeated_eight_mm_stops(monkeypatch,left):
    fake,clock,pose,command,moves,events=robot_model(monkeypatch)
    # eTcijZ first stopped residual was 53.8 mm. Include the model's braking tail.
    prior=measured_rack(.0538+.0195,left,0.)
    MissionNode.dock_with_stopped_lidar(fake,prior)
    endpoint=base_for_rack(*advance_rack_prior(prior,(0.,0.,0.),tuple(pose)))
    assert abs(endpoint[0])<.008 and abs(endpoint[1])<.009 and abs(endpoint[2])<.045
    assert len([e for e in events if e[0]=='RACK_STOPPED_ALIGNMENT'])<=4
    assert clock[0]<4.5
    assert command[0].linear.x==command[0].linear.y==command[0].angular.z==0.


@pytest.mark.parametrize('source_spins',[0,2])
def test_braking_handoff_updates_rack_and_origin_before_any_correction(monkeypatch,source_spins):
    fake,clock,pose,command,moves,events=robot_model(monkeypatch,source_spins=source_spins)
    # Recorded first step in motion_trace_EHoMiC; braking tail is simulated.
    prior=measured_rack(.0713330615,.0111333798,-.0969317621)
    MissionNode.dock_with_stopped_lidar(fake,prior)
    assert min(moves)>=.45
    first=next(details for state,details in events if state=='RACK_STOPPED_ALIGNMENT')
    assert first['x']==pytest.approx(.0713330615-.0195)
    endpoint=base_for_rack(*advance_rack_prior(prior,(0.,0.,0.),tuple(pose)))
    assert abs(endpoint[0])<.008 and abs(endpoint[1])<.009 and abs(endpoint[2])<.045
    assert events[-1][0]=='RACK_DOCK_ODOM_VERIFIED'
    assert command[0].linear.x==command[0].linear.y==command[0].angular.z==0.


@pytest.mark.parametrize('feedback',['moving','duplicate','future','pose_drift','frozen_clock','stale'])
def test_stopping_rejects_motion_or_unusable_odometry(monkeypatch,feedback):
    fake,clock,pose,command,moves,events=robot_model(monkeypatch,feedback=feedback)
    expected=LocalizationUnavailable if feedback=='stale' else MissionError
    with pytest.raises(expected,match='Stale docking odometry|RACK_DOCK_STOP_TIMEOUT'):
        MissionNode.wait_dock_stopped(fake)
    assert clock[0]<2.6 and not moves
    assert command[0].linear.x==command[0].linear.y==command[0].angular.z==0.


@pytest.mark.parametrize('during,after,accepted',[(.020,.020,True),(.026,.026,False),(.005,.026,False)])
def test_rotation_translation_limit_includes_braking_after_the_step(during,after,accepted):
    clock=[0.];pose=[0.,0.,0.];commands=[]
    class NextStep(Exception):pass
    fake=SimpleNamespace(p={},now=lambda:clock[0],odom_pose=lambda:tuple(pose),
        set_source=Mock(),stop=Mock(),motion_status='ready')
    def settled():
        if clock[0]:pose[:]=[after,0.,-.06]
        return tuple(pose)
    fake.wait_dock_stopped=settled
    fake.spin=lambda:(clock.__setitem__(0,clock[0]+.1),pose.__setitem__(slice(None),[during,0.,-.06]))
    fake.cmd=SimpleNamespace(publish=lambda msg:commands.append(msg))
    def transition(state,**details):
        if details.get('step')==1:raise NextStep()
    fake.transition=transition
    if accepted:
        with pytest.raises(NextStep):MissionNode.dock_with_stopped_lidar(fake,measured_rack(.04,0.,-.08))
    else:
        with pytest.raises(MissionError,match='RACK_DOCK_STEP_DEVIATION.*0.0250'):
            MissionNode.dock_with_stopped_lidar(fake,measured_rack(.04,0.,-.08))
    assert commands and commands[0].angular.z<0.
    fake.stop.assert_called()


def test_translation_keeps_original_yaw_deviation_protection():
    clock=[0.];pose=[0.,0.,0.]
    fake=SimpleNamespace(p={},now=lambda:clock[0],odom_pose=lambda:tuple(pose),
        wait_dock_stopped=lambda:tuple(pose),set_source=Mock(),stop=Mock(),transition=Mock(),
        cmd=Mock(),motion_status='ready')
    fake.spin=lambda:(clock.__setitem__(0,.1),pose.__setitem__(slice(None),[.009,0.,.09]))
    with pytest.raises(MissionError,match='RACK_DOCK_STEP_DEVIATION.*0.0800 rad'):
        MissionNode.dock_with_stopped_lidar(fake,measured_rack(.04,0.,0.))
    fake.stop.assert_called_once()
