"""Recorded QR navigation aborts: recover the original goal, never relax it."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import yaml

pytest.importorskip('rclpy')
ROOT=Path(__file__).resolve().parents[1]
for package in ('jar_navigation','jar_mission_control'):
    sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from jar_mission_control.mission_node import MissionNode,MissionError
from jar_navigation.safety import grid_collision,footprint_vertices


def recorded(name):
    f=json.loads((ROOT/'tests/fixtures/nav_qr_eTcijZ.json').read_text())[name]
    g=f['grid'];data=[0]*(g['width']*g['height'])
    for i in f['occupied']:data[i]=100
    for i in f['unknown']:data[i]=-1
    grid=NS(data=data,header=NS(stamp=NS(sec=10,nanosec=0)),info=NS(
        width=g['width'],height=g['height'],resolution=g['resolution'],
        origin=NS(position=NS(x=g['origin'][0],y=g['origin'][1]),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
    return NS(known_map=grid,now=lambda:10.,scan=object(),scan_at=10.,
              pose=lambda:tuple(f['pose']),loaded=False),g


@pytest.mark.parametrize('name,goal',[('a_abort',(1.13,1.12)),('b_final',(1.93,.69))])
def test_recorded_near_goal_recovery_targets_goal_without_overshoot(name,goal):
    fake,g=recorded(name);p=fake.pose()
    forward,right=MissionNode.choose_recovery_step(fake,goal)
    c,s=math.cos(p[2]),math.sin(p[2])
    endpoint=(p[0]+c*forward+s*right,p[1]+s*forward-c*right)
    assert math.dist(endpoint,goal)<1e-6
    assert math.hypot(forward,right)<=.15
    assert not grid_collision(fake.known_map.data,g['width'],g['height'],g['resolution'],
        g['origin'],p,forward/.45,-right/.45,0.,False)


def test_goal_candidate_is_rejected_when_its_corridor_is_blocked(monkeypatch):
    fake,g=recorded('b_final');collision=Mock(side_effect=[True,False])
    monkeypatch.setattr('jar_mission_control.mission_node.grid_collision',collision)
    step=MissionNode.choose_recovery_step(fake,(1.93,.69))
    assert collision.call_count==2
    assert step!=(collision.call_args_list[0].args[6]*.45,-collision.call_args_list[0].args[7]*.45)


@pytest.mark.parametrize('name,goal',[('a_abort',(1.13,1.12)),('b_start',(1.93,.69)),('b_final',(1.93,.69))])
def test_recorded_recovery_controller_keeps_swept_clearance(monkeypatch,name,goal):
    fake,g=recorded(name);pose=list(fake.pose());origin=pose[:];clock=[10.];command=[None]
    fake.p={};fake.motion_status='ready';fake.set_source=Mock();fake.transition=Mock()
    fake.pose=fake.odom_pose=lambda:tuple(pose);fake.now=lambda:clock[0]
    fake.stop=lambda:command.__setitem__(0,None)
    def settled():fake.stop();return tuple(pose)
    fake.wait_dock_stopped=settled
    def publish(cmd):
        assert not grid_collision(fake.known_map.data,g['width'],g['height'],g['resolution'],
            g['origin'],pose,cmd.linear.x,cmd.linear.y,cmd.angular.z,False)
        command[0]=cmd
    fake.cmd=NS(publish=publish)
    def spin():
        clock[0]+=.05
        sec,nsec=divmod(round(clock[0]*1e9),1_000_000_000)
        fake.known_map.header.stamp.sec=sec;fake.known_map.header.stamp.nanosec=nsec
        fake.scan_at=clock[0]
        if command[0] is not None:
            cmd=command[0];c,s=math.cos(pose[2]),math.sin(pose[2])
            pose[0]+=.05*(c*cmd.linear.x-s*cmd.linear.y)
            pose[1]+=.05*(s*cmd.linear.x+c*cmd.linear.y)
            pose[2]+=.05*cmd.angular.z
    fake.spin=spin
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',lambda:clock[0])
    MissionNode.recover_navigation_right(fake,goal)
    assert command[0] is None
    assert math.dist(origin[:2],pose[:2])<=.16
    assert math.dist(pose[:2],goal)<math.dist(origin[:2],goal)
    if name!='b_start':assert math.dist(pose[:2],goal)<.012
    assert fake.transition.call_args.args[0]=='NAV_RIGHT_RECOVERED'


@pytest.mark.parametrize('elapsed',[179.99,180.,600.])
def test_real_mission_continues_past_efficiency_target(monkeypatch,elapsed):
    import jar_mission_control.mission_node as module
    monkeypatch.setattr(module.rclpy,'ok',lambda:True)
    monkeypatch.setattr(module.rclpy,'spin_once',lambda *a,**k:None)
    p=yaml.safe_load((ROOT/'config/mission_real_20261124.yaml').read_text())['mission_control']['ros__parameters']
    assert p['game_duration_s']==0.
    fake=NS(p=p,game_start=10.,now=lambda:10.+elapsed)
    MissionNode.spin(fake)


def test_second_abort_recalculates_recovery_from_new_pose():
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time
    statuses=iter([GoalStatus.STATUS_ABORTED,GoalStatus.STATUS_ABORTED,GoalStatus.STATUS_SUCCEEDED])
    def send(_):
        status=next(statuses)
        result=NS(done=lambda:True,result=lambda:NS(status=status))
        return NS(done=lambda:True,result=lambda:NS(accepted=True,get_result_async=lambda:result))
    recover=Mock()
    fake=NS(p={'map_frame':'map','behavior_tree':'tree.xml','nav_timeout_s':40.,'allow_lateral_motion':True},
        transition=Mock(),set_source=Mock(),get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:Time())),
        nav=NS(send_goal_async=Mock(side_effect=send)),wait=lambda *a:None,stop=Mock(),
        refresh_costmaps=Mock(),recover_navigation_right=recover,rotate=Mock(),pose=lambda:(1.93,.69,math.pi))
    MissionNode.navigate_goal(fake,1.93,.69,math.pi,'rack B QR view')
    assert recover.call_count==2
    assert all(call.args==((1.93,.69),) for call in recover.call_args_list)
    assert fake.nav.send_goal_async.call_count==3


def test_inflation_covers_both_payloads_and_repulsion_reaches_goal_region():
    config=yaml.safe_load((ROOT/'ros2_ws/src/jar_navigation/config/nav2_omni.yaml').read_text())
    for name in ('local_costmap','global_costmap'):
        p=config[name][name]['ros__parameters'];pad=p['footprint_padding']
        radius=max(math.hypot(x+math.copysign(pad,x),y+math.copysign(pad,y))
                   for loaded in (False,True) for x,y in footprint_vertices(loaded))
        assert p['inflation_layer']['inflation_radius']>=radius+p['resolution']
    p=config['controller_server']['ros__parameters']
    assert p['FollowPath']['CostCritic']['near_goal_distance']<=p['position_goal_checker']['xy_goal_tolerance']
