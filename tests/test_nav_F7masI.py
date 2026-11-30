"""Recorded A QR overshoot and recovery collision disagreement."""
import json,math,sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import pytest
pytest.importorskip('rclpy')
ROOT=Path(__file__).resolve().parents[1]
for package in ('jar_navigation','jar_mission_control'):sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from jar_mission_control.mission_node import MissionNode,MissionError,MissionTimeout
from jar_navigation.safety import grid_collision

def model(name):
    f=json.loads((ROOT/'tests/fixtures/nav_F7masI.json').read_text())[name];g=f['grid']
    data=[0]*(g['width']*g['height'])
    for i in f['occupied']:data[i]=100
    for i in f['unknown']:data[i]=-1
    grid=NS(data=data,header=NS(stamp=NS(sec=10,nanosec=0)),info=NS(width=g['width'],height=g['height'],resolution=g['resolution'],origin=NS(position=NS(x=g['origin'][0],y=g['origin'][1]),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
    pose=list(f['pose']);clock=[10.]
    fake=NS(p={'allow_lateral_motion':True,'lidar_mode':'full','map_frame':'map','behavior_tree':'tree','nav_timeout_s':30.},
        known_map=grid,scan=object(),scan_at=10.,now=lambda:clock[0],pose=lambda:tuple(pose),odom_pose=lambda:tuple(pose),
        loaded=False,transition=Mock(),stop=Mock(),set_source=Mock(),wait_dock_stopped=lambda:tuple(pose),motion_status='rotation_map_obstacle')
    return fake,pose,clock

@pytest.mark.parametrize('name',['recovery_0','recovery_1','recovery_2'])
@pytest.mark.parametrize('change',['none','map','cancel_timeout'])
def test_recorded_qr_approach_cancels_nav_before_local_motion(name,change):
    from builtin_interfaces.msg import Time
    fake,pose,clock=model(name);calls=[];finished=[False]
    result=NS(done=lambda:finished[0],result=lambda:NS(status=5))
    def cancel():
        calls.append('cancel');finished[0]=True
        if change=='map':fake.known_map.data=[-1]*len(fake.known_map.data)
        return NS(done=lambda:True)
    handle=NS(accepted=True,get_result_async=lambda:result,cancel_goal_async=cancel)
    fake.nav=NS(send_goal_async=lambda _:NS(done=lambda:True,result=lambda:handle))
    fake.get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:Time()))
    def wait(predicate,*args):
        if change=='cancel_timeout' and args[-1]=='Nav2 local approach cancelled goal result':
            raise MissionTimeout('cancel result not acknowledged')
        assert predicate(), 'expected bounded local handoff before the recorded overshoot'
    fake.wait=wait
    def rotate(yaw):
        assert finished[0];calls.append('rotate');pose[2]=yaw
    def reposition(x,y,yaw,**kwargs):
        assert finished[0];calls.append('move');pose[:]=[x,y,yaw]
    fake.rotate=rotate;fake.reposition=reposition
    fake.refresh_costmaps=Mock();fake.recover_navigation_right=Mock()
    if change!='none':
        with pytest.raises(MissionError):MissionNode.navigate_goal(fake,1.13,1.12,0.,'rack A QR view')
        assert calls==['cancel']
        assert 'stop' in [c.args[0] for c in fake.set_source.call_args_list]
        return
    MissionNode.navigate_goal(fake,1.13,1.12,0.,'rack A QR view')
    assert calls==['cancel','rotate','move']
    assert math.dist(pose[:2],(1.13,1.12))<.06
    fake.recover_navigation_right.assert_not_called()


def test_recorded_recovery_never_sends_immediately_blocked_command(monkeypatch):
    fake,pose,clock=model('recovery_6');fake.p={};published=[]
    def spin():
        clock[0]+=.05;fake.scan_at=clock[0]
        fake.known_map.header.stamp.sec,fake.known_map.header.stamp.nanosec=divmod(round(clock[0]*1e9),1_000_000_000)
    fake.spin=spin
    def publish(cmd):
        g=fake.known_map;info=g.info
        assert not grid_collision(g.data,info.width,info.height,info.resolution,(info.origin.position.x,info.origin.position.y),pose,cmd.linear.x,cmd.linear.y,cmd.angular.z,False)
        published.append(cmd)
    fake.cmd=NS(publish=publish)
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',lambda:clock[0])
    MissionNode.recover_navigation_right(fake,(1.13,1.12))
    assert not published
    assert fake.transition.call_args.args[0]=='NAV_RECOVERY_PARTIAL'
    fake.stop.assert_called_once()
