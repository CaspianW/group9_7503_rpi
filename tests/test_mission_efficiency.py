"""Bounded navigation retries and direct, map-verified final approaches."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
ROOT=Path(__file__).resolve().parents[1]
for package in ('jar_navigation','jar_mission_control'):
    sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from jar_mission_control.mission_node import MissionNode,MissionError,MissionTimeout,LocalizationUnavailable
from jar_navigation.safety import grid_collision,wrap
from test_nav_qr_recovery import recorded


def nav_model(statuses):
    from builtin_interfaces.msg import Time
    calls=[];statuses=iter(statuses)
    def send(goal):
        status=next(statuses);calls.append('goal')
        result=NS(done=lambda:True,result=lambda:NS(status=status))
        def cancel():calls.append('cancel');return NS(done=lambda:True)
        handle=NS(accepted=True,get_result_async=lambda:result,cancel_goal_async=cancel)
        return NS(done=lambda:True,result=lambda:handle)
    fake=NS(p={'map_frame':'map','behavior_tree':'tree.xml','nav_timeout_s':2.},
        nav=NS(send_goal_async=send),get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:Time())),
        set_source=Mock(),stop=Mock(),transition=Mock(),rotate=Mock(),reposition=Mock(),
        pose=lambda:(1.,1.,0.),refresh_costmaps=Mock(),wait=lambda *a:None)
    return fake,calls


@pytest.mark.parametrize('cancel_completes',[True,False])
def test_fixed_map_timeout_cancels_before_retry_and_never_overlaps_actions(cancel_completes):
    from action_msgs.msg import GoalStatus
    fake,calls=nav_model([GoalStatus.STATUS_CANCELED,GoalStatus.STATUS_SUCCEEDED])
    def wait(predicate,timeout,label):
        if (label=='Nav2 rack B QR view' and calls==['goal']) or (
                not cancel_completes and label=='Nav2 cancelled goal result'):
            raise MissionTimeout(label+' timeout')
    fake.wait=wait
    if cancel_completes:
        MissionNode.navigate_goal(fake,1.,1.,0.,'rack B QR view')
        assert calls==['goal','cancel','goal']
    else:
        with pytest.raises(MissionTimeout):MissionNode.navigate_goal(fake,1.,1.,0.,'rack B QR view')
        assert calls==['goal','cancel']
    assert fake.set_source.call_args_list[1].args==('stop',)


def test_fixed_map_localization_loss_does_not_try_blind_recovery():
    from action_msgs.msg import GoalStatus
    fake,calls=nav_model([GoalStatus.STATUS_SUCCEEDED])
    fake.wait=Mock(side_effect=[None,LocalizationUnavailable('stale map pose')])
    with pytest.raises(LocalizationUnavailable):MissionNode.navigate_goal(fake,1.,1.,0.,'rack B QR view')
    assert calls==['goal']
    fake.refresh_costmaps.assert_not_called()


def approach_model():
    f=json.loads((ROOT/'tests/fixtures/a_short_approach.json').read_text())
    fake,g=recorded('a_abort');pose=list(f['pose'])
    fake.pose=lambda:tuple(pose);fake.p={'allow_lateral_motion':True,'lidar_mode':'full'}
    fake.transition=Mock();fake.rotate=Mock(side_effect=lambda a:pose.__setitem__(2,a))
    fake.reposition=Mock(side_effect=lambda x,y,a,**kwargs:pose.__setitem__(slice(None),[x,y,a]))
    fake.wait_dock_stopped=Mock(side_effect=lambda:tuple(pose))
    fake.navigate_goal=Mock()
    return fake,pose,f['goal']


def test_recorded_empty_approach_uses_original_goal_without_nav2_detour():
    fake,pose,goal=approach_model()
    MissionNode.goto(fake,*goal,'rack A')
    fake.navigate_goal.assert_not_called()
    fake.rotate.assert_called_once_with(goal[2])
    assert fake.reposition.call_count==2
    assert fake.reposition.call_args.args==tuple(goal)
    assert fake.wait_dock_stopped.call_count==2


@pytest.mark.parametrize('condition',['qr','loaded','stale_map','stale_scan','blocked','far','front120'])
def test_shortcut_falls_back_without_motion_when_not_eligible(condition):
    fake,pose,goal=approach_model();label='rack A'
    if condition=='qr':label+=' QR view'
    if condition=='loaded':fake.loaded=True
    if condition=='stale_map':fake.known_map.header.stamp.sec=0
    if condition=='stale_scan':fake.scan_at=0.
    if condition=='blocked':fake.known_map.data=[-1]*len(fake.known_map.data)
    if condition=='far':goal[0]+=1.
    if condition=='front120':fake.p['lidar_mode']='front120'
    MissionNode.goto(fake,*goal,label)
    fake.navigate_goal.assert_called_once_with(*goal,label)
    fake.rotate.assert_not_called();fake.reposition.assert_not_called()


def test_map_change_during_turn_falls_back_without_direct_translation():
    fake,pose,goal=approach_model()
    fake.rotate.side_effect=lambda _:fake.known_map.data.__setitem__(slice(None),[-1]*len(fake.known_map.data))
    MissionNode.goto(fake,*goal,'rack A')
    fake.rotate.assert_called_once();fake.reposition.assert_not_called()
    fake.navigate_goal.assert_called_once()


def test_successful_nav_small_pose_shift_refines_instead_of_restarting():
    from action_msgs.msg import GoalStatus
    fake,calls=nav_model([GoalStatus.STATUS_SUCCEEDED])
    recorded_fake,_=recorded('b_final')
    fake.p.update(allow_lateral_motion=True,lidar_mode='full')
    fake.known_map=recorded_fake.known_map;fake.scan=recorded_fake.scan;fake.scan_at=10.;fake.now=lambda:10.;fake.loaded=False
    pose=list(recorded_fake.pose());pose[2]=math.pi;fake.pose=lambda:tuple(pose)
    fake.reposition.side_effect=lambda x,y,a,**kwargs:pose.__setitem__(slice(None),[x,y,a])
    fake.wait_dock_stopped=Mock(side_effect=lambda:tuple(pose))
    MissionNode.navigate_goal(fake,1.93,.69,math.pi,'rack B QR view')
    assert calls==['goal']
    fake.reposition.assert_called_once();fake.refresh_costmaps.assert_not_called()


@pytest.mark.parametrize('delay_steps',[0,3])
def test_recorded_short_approach_closed_loop_and_braking(monkeypatch,delay_steps):
    from collections import deque
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist
    fake,pose,goal=approach_model();grid=fake.known_map
    clock=[10.];command=[Twist()];velocity=[0.,0.,0.];queue=deque([Twist()]*delay_steps)
    fake.p['sim_mode']=False;fake.motion_status='ready';fake.odom=Odometry();fake.odom_at=10.
    fake.now=lambda:clock[0];fake.cmd=NS(publish=lambda msg:command.__setitem__(0,msg))
    fake.stop=lambda:fake.cmd.publish(Twist());fake.set_source=lambda _:fake.stop()
    fake.odom_pose=lambda:tuple(pose)
    def spin():
        clock[0]+=.05;queue.append(command[0]);cmd=queue.popleft()
        requested=[cmd.linear.x,cmd.linear.y,cmd.angular.z]
        for i in range(3):velocity[i]+=.4*(requested[i]-velocity[i])
        assert not grid_collision(grid.data,grid.info.width,grid.info.height,grid.info.resolution,
            (grid.info.origin.position.x,grid.info.origin.position.y),pose,*velocity,False)
        c,s=math.cos(pose[2]),math.sin(pose[2])
        pose[0]+=.05*(c*velocity[0]-s*velocity[1]);pose[1]+=.05*(s*velocity[0]+c*velocity[1]);pose[2]+=.05*velocity[2]
        sec,nsec=divmod(round(clock[0]*1e9),1_000_000_000)
        for stamp in (grid.header.stamp,fake.odom.header.stamp):stamp.sec=sec;stamp.nanosec=nsec
        fake.scan_at=fake.odom_at=clock[0]
        fake.odom.twist.twist.linear.x,fake.odom.twist.twist.linear.y,fake.odom.twist.twist.angular.z=velocity
    fake.spin=spin;fake.rotate=lambda a:MissionNode.rotate_odom(fake,a,require_localization=True)
    fake.reposition=lambda *a,**k:MissionNode.reposition(fake,*a,**k)
    fake.wait_dock_stopped=lambda:MissionNode.wait_dock_stopped(fake)
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',lambda:clock[0])
    MissionNode.goto(fake,*goal,'rack A')
    fake.navigate_goal.assert_not_called()
    assert math.dist(pose[:2],goal[:2])<.02 and abs(wrap(pose[2]-goal[2]))<.012
    assert math.hypot(*velocity[:2])<=.01
    assert clock[0]-10.<16.
    print(f'APPROACH_MODEL delay_steps={delay_steps} elapsed_s={clock[0]-10.:.2f}')


def test_retry_limit_is_still_bounded_after_repeated_timeouts():
    from action_msgs.msg import GoalStatus
    fake,calls=nav_model([GoalStatus.STATUS_CANCELED]*3)
    def wait(predicate,timeout,label):
        if label=='Nav2 rack B QR view':raise MissionTimeout('navigation timeout')
    fake.wait=wait
    with pytest.raises(MissionError,match='navigation timeout'):
        MissionNode.navigate_goal(fake,1.,1.,0.,'rack B QR view')
    assert calls==['goal','cancel']*3
    assert fake.refresh_costmaps.call_count==2
