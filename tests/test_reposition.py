"""Map-target refinement against the recorded B failure; no hardware commands."""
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
from jar_mission_control.mission_node import MissionNode,MissionError,LocalizationUnavailable
from jar_navigation.safety import grid_collision,wrap


def alignment_model(*,blocked=False,frozen_clock=False):
    fixture=json.loads((ROOT/'tests/fixtures/b_alignment_timeout.json').read_text())
    data=[value for value,count in fixture['grid_runs'] for _ in range(count)]
    assert len(data)==fixture['width']*fixture['height']
    pose=list(fixture['pose'])
    odom=list(fixture['odom_pose'])
    clock=[0.]
    command=[0.,0.,0.]
    collisions=[]

    def collision(cmd):
        return grid_collision(data,fixture['width'],fixture['height'],fixture['resolution'],
                              fixture['origin'],pose,*cmd)

    assert collision(fixture['recorded_command'])

    def publish(msg):command[:]=[msg.linear.x,msg.linear.y,msg.angular.z]

    def spin():
        clock[0]+=.05
        if collision(command):
            collisions.append(tuple(command));fake.motion_status='rotation_map_obstacle'
            return
        if blocked:return
        c,s=math.cos(pose[2]),math.sin(pose[2])
        pose[0]+=.05*(c*command[0]-s*command[1])
        pose[1]+=.05*(s*command[0]+c*command[1])
        pose[2]+=.05*command[2]
        c,s=math.cos(odom[2]),math.sin(odom[2])
        odom[0]+=.05*(c*command[0]-s*command[1])
        odom[1]+=.05*(s*command[0]+c*command[1])
        odom[2]+=.05*command[2]

    def current_pose():
        if clock[0]==0.:
            # A post-turn map correction arrives on the first spin. The old
            # controller froze this earlier estimate into its odometry goal.
            return pose[0]-.03,pose[1]+.03,pose[2]-.028
        return tuple(pose)

    def stop():command[:]=[0.,0.,0.]

    fake=SimpleNamespace(p={'allow_lateral_motion':True,'lidar_mode':'full','sim_mode':False},
        pose=current_pose,odom_pose=lambda:tuple(odom),set_source=Mock(),rotate=Mock(),
        now=lambda:0. if frozen_clock else clock[0],spin=spin,stop=Mock(side_effect=stop),
        cmd=SimpleNamespace(publish=publish),motion_status='rotation_map_obstacle' if blocked else 'ready')
    return fake,fixture,pose,clock,command,collisions


def test_b_refinement_tracks_original_map_target_after_localization_correction():
    fake,fixture,pose,clock,command,collisions=alignment_model()
    MissionNode.reposition(fake,*fixture['target'])
    assert math.dist(pose[:2],fixture['target'][:2])<.004
    assert abs(wrap(pose[2]-fixture['target'][2]))<.012
    assert clock[0]<6.
    assert not collisions
    assert command==[0.,0.,0.]
    fake.stop.assert_called_once()


@pytest.mark.parametrize('frozen_clock',[False,True])
def test_alignment_no_progress_stops_with_supervisor_reason(monkeypatch,frozen_clock):
    fake,fixture,pose,clock,command,_=alignment_model(blocked=True,frozen_clock=frozen_clock)
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',lambda:clock[0])
    with pytest.raises(MissionError,match='translation timeout; supervisor=rotation_map_obstacle'):
        MissionNode.reposition(fake,*fixture['target'])
    assert 6.<=clock[0]<6.1
    assert command==[0.,0.,0.]
    fake.stop.assert_called_once()


def test_alignment_stops_when_localization_becomes_unavailable():
    fake,fixture,pose,clock,command,_=alignment_model()
    initial=fake.pose()
    fake.pose=Mock(side_effect=[initial,tuple(pose),LocalizationUnavailable('Stale localization/odometry')])
    with pytest.raises(LocalizationUnavailable,match='Stale localization'):
        MissionNode.reposition(fake,*fixture['target'])
    assert command==[0.,0.,0.]
    fake.stop.assert_called_once()
