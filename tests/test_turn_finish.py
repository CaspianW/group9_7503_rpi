"""Map turns must survive localization corrections and stopping latency."""
from collections import deque
import json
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
from jar_mission_control.mission_node import MissionNode,MissionError
from jar_navigation.safety import SUPPORT_X,SUPPORT_Y,wrap,swept_collision

FIXTURE=json.loads((ROOT/'tests/fixtures/a_turn_finish.json').read_text())


def test_recorded_turn_kept_driving_after_map_heading_reached_target():
    aligned=min(FIXTURE['commands'],key=lambda row:abs(row['map_yaw']))
    assert abs(aligned['map_yaw'])<.001
    assert aligned['angular_command']>.3
    assert FIXTURE['first_stop']['map_yaw']>.11
    assert FIXTURE['final']['odom_yaw']-FIXTURE['first_stop']['odom_yaw']>.04


@pytest.mark.parametrize('delay_steps',[0,3])
def test_map_turn_finishes_at_map_target_after_correction_and_coasting(monkeypatch,delay_steps):
    first=FIXTURE['commands'][0]
    clock=[0.];odom=[first['odom_yaw']];command=[0.];velocity=[0.]
    queue=deque([0.]*delay_steps)
    history=[]
    def offset():
        return first['map_to_odom_yaw']+min(1.,clock[0]/3.)*(
            FIXTURE['final']['map_to_odom_yaw']-first['map_to_odom_yaw'])
    def spin():
        clock[0]+=.05
        queue.append(command[0]);requested=queue.popleft()
        velocity[0]+=(requested-velocity[0])*.4
        odom[0]+=.05*velocity[0]
        history.append((clock[0],wrap(odom[0]+offset()),command[0]))
        assert clock[0]<30.,'turn did not converge'
    fake=SimpleNamespace(p={'online_slam':False,'sim_mode':False},loaded=False,
        set_source=Mock(),now=lambda:clock[0],spin=spin,
        pose=lambda:(0.,0.,wrap(odom[0]+offset())),odom_pose=lambda:(0.,0.,odom[0]),
        stop=lambda:command.__setitem__(0,0.),motion_status='ready',
        cmd=SimpleNamespace(publish=lambda msg:command.__setitem__(0,msg.angular.z)))
    fake.rotate_odom=MissionNode.rotate_odom.__get__(fake)
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',lambda:clock[0])
    MissionNode.rotate(fake,0.)
    finished=clock[0]
    assert abs(fake.pose()[2])<.012
    settled=[row for row in history if row[0]>=finished-.25]
    assert len(settled)>=5 and all(abs(row[1])<.012 and row[2]==0. for row in settled)
    for _ in range(8):spin()
    assert abs(fake.pose()[2])<.012
    assert command[0]==0.


def test_turn_restarts_settle_window_after_post_stop_drift(monkeypatch):
    clock=[0.];commands=[]
    def spin():clock[0]+=.1
    def heading():return .04 if .15<clock[0]<.35 else 0.
    fake=SimpleNamespace(p={},set_source=Mock(),now=lambda:clock[0],spin=spin,
        odom_pose=lambda:(0.,0.,heading()),stop=Mock(),motion_status='ready',
        cmd=SimpleNamespace(publish=lambda msg:commands.append((clock[0],msg.angular.z))))
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',lambda:clock[0])
    MissionNode.rotate_odom(fake,0.)
    assert clock[0]>=.7
    assert commands[0][1]==0. and any(speed<0. for _,speed in commands)
    fake.stop.assert_called_once()


def test_turn_cannot_wait_forever_for_settling_when_ros_clock_freezes(monkeypatch):
    wall=[0.]
    fake=SimpleNamespace(p={},set_source=Mock(),now=lambda:0.,
        spin=lambda:wall.__setitem__(0,wall[0]+1.),odom_pose=lambda:(0.,0.,0.),
        stop=Mock(),cmd=Mock(),motion_status='sensor_timeout')
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',lambda:wall[0])
    with pytest.raises(MissionError,match='no progress.*sensor_timeout'):
        MissionNode.rotate_odom(fake,0.)
    assert wall[0]<20.
    fake.stop.assert_called_once()


@pytest.mark.parametrize('left,accepted',[(.145,True),(-.159,True),(.161,False),(-.161,False)])
def test_outer_alignment_accepts_only_bounded_extra_lateral_offset(left,accepted):
    measured=(.41,left,-.16)
    fake=SimpleNamespace(p={'rack_qr_prefixes':['RACKA_'],'rack_names':['A'],
        'rack_lidar_closed_loop':True},rack_positions={'A':(.41,0.,0.)},
        pose=lambda:(0.,0.,0.),measure_rack_legs=Mock(return_value=measured),transition=Mock())
    if accepted:
        assert MissionNode.align_rack_lidar(fake,'RACKA_',0.)==measured
    else:
        with pytest.raises(MissionError,match='RACK_LIDAR_OUT_OF_BOUNDS'):
            MissionNode.align_rack_lidar(fake,'RACKA_',0.)


@pytest.mark.parametrize('measured',[(.299,.145,0.),(.651,.145,0.),(.41,.145,.231)])
def test_extra_lateral_allowance_does_not_relax_distance_or_heading(measured):
    fake=SimpleNamespace(p={'rack_qr_prefixes':['RACKA_'],'rack_names':['A'],
        'rack_lidar_closed_loop':True},rack_positions={'A':(.41,0.,0.)},
        pose=lambda:(0.,0.,0.),measure_rack_legs=Mock(return_value=measured),transition=Mock())
    with pytest.raises(MissionError,match='RACK_LIDAR_OUT_OF_BOUNDS'):
        MissionNode.align_rack_lidar(fake,'RACKA_',0.)


@pytest.mark.parametrize('forward,left,accepted',[(.35,.155,True),(.35,-.155,True),
    (.35,.161,False),(.18,.046,False)])
def test_tracking_extra_allowance_is_only_for_sideways_alignment_outside_rack(forward,left,accepted):
    clock=[0.];command=[]
    measured=(forward+SUPPORT_X,left+SUPPORT_Y,0.)
    fake=SimpleNamespace(p={'sim_mode':False},set_source=Mock(),stop=Mock(),transition=Mock(),
        scan=None,now=lambda:clock[0],odom_pose=lambda:(0.,0.,0.),
        motion_status='ready',motion_status_at=0.,
        rack_pose_in_base=lambda *args,**kwargs:measured)
    def spin():
        clock[0]+=.1
        fake.scan=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0,nanosec=100_000_000)))
    class ObservedCommand(Exception):pass
    def publish(msg):command.append(msg);raise ObservedCommand()
    fake.spin=spin;fake.cmd=SimpleNamespace(publish=publish)
    if accepted:
        with pytest.raises(ObservedCommand):MissionNode.dock_with_live_lidar(fake,measured)
        assert command[0].linear.x==0. and abs(command[0].linear.y)<=.04
        assert command[0].linear.y*left>0.
    else:
        with pytest.raises(MissionError,match='TRACK_OUT_OF_BOUNDS'):
            MissionNode.dock_with_live_lidar(fake,measured)
        assert not command


def test_recorded_a_rack_has_clearance_for_bounded_outer_correction():
    x,y,yaw=FIXTURE['measured_rack'];c,s=math.cos(yaw),math.sin(yaw)
    points=[]
    for lx in (-.075,.075):
        for ly in (-.18,.18):
            for i in range(72):
                a=2*math.pi*i/72
                points.append((x+c*lx-s*ly+.016*math.cos(a),y+s*lx+c*ly+.016*math.sin(a)))
    # Existing controller turns first, then shifts sideways without advancing.
    assert not swept_collision(points,0.,0.,-.15)
    assert not swept_collision(points,0.,-.04,0.)
