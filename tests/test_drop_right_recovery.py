import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import sys
import pytest
pytest.importorskip('rclpy')
ROOT=Path(__file__).resolve().parents[1]
for package in ('jar_navigation','jar_mission_control'):
    sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from jar_mission_control.mission_node import MissionNode,MissionError

@pytest.mark.parametrize('loaded',[False,True])
@pytest.mark.parametrize('mode',['clear','drift','turn','blocked','stuck','stale'])
def test_recorded_loaded_right_recovery(monkeypatch,mode,loaded):
    f=json.loads((ROOT/'tests/fixtures/right_recovery.json').read_text())
    pose=list(f['pose']);initial=pose[:];clock=[0.];command=[None];published=[]
    data=f['data'] if mode!='blocked' else [-1]*len(f['data'])
    grid=NS(data=data,header=NS(stamp=NS(sec=0,nanosec=0)),info=NS(width=f['width'],height=f['height'],
        resolution=f['resolution'],origin=NS(position=NS(x=f['origin'][0],y=f['origin'][1]),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
    fake=NS(p={},loaded=loaded,set_source=Mock(),now=lambda:clock[0],known_map=grid,
        scan=object(),scan_at=0.,pose=lambda:tuple(pose),odom_pose=lambda:tuple(pose),
        transition=Mock(),motion_status='ready')
    def stop():command[0]=None
    def settled():stop();return tuple(pose)
    def publish(cmd):
        assert abs(cmd.linear.x)<=.03 and abs(cmd.angular.z)<=.12 and abs(cmd.linear.y)<=.04
        published.append(cmd.linear.y);command[0]=cmd
    def spin():
        clock[0]=round(clock[0]+.05,9)
        grid.header.stamp.sec,grid.header.stamp.nanosec=divmod(round((clock[0]-.001)*1e9),1_000_000_000)
        fake.scan_at=clock[0] if mode!='stale' else -2.
        if command[0] is not None and mode!='stuck':
            v=command[0].linear.y
            u=command[0].linear.x
            pose[0]+=(math.cos(pose[2])*u-math.sin(pose[2])*v)*.05
            pose[1]+=(math.sin(pose[2])*u+math.cos(pose[2])*v)*.05
            pose[2]+=((.025 if mode=='drift' else 0.)+command[0].angular.z)*.05
            if mode=='turn' and clock[0]==.5:pose[2]+=.12
    fake.spin=spin;fake.stop=stop;fake.wait_dock_stopped=settled;fake.cmd=NS(publish=publish)
    monkeypatch.setattr('jar_mission_control.mission_node.time.monotonic',lambda:clock[0])
    if mode in ('clear','drift','turn'):
        MissionNode.recover_navigation_right(fake)
        assert .145<=math.dist(initial[:2],pose[:2])<=.16
        assert pose[0]<initial[0] and pose[1]<initial[1]
        assert fake.transition.call_args.args[0]=='NAV_RIGHT_RECOVERED'
    else:
        with pytest.raises(MissionError):MissionNode.recover_navigation_right(fake)
        if mode in ('blocked','stale'):assert not published
    assert command[0] is None


@pytest.mark.parametrize('loaded',[False,True])
@pytest.mark.parametrize('heading',[0.,1.57,3.14,-1.57])
@pytest.mark.parametrize('blocked_count,expected',[(0,(0.,.15)),(3,(0.,-.15)),(6,(-.15,0.)),(10,None)])
def test_recovery_selects_only_clear_route(monkeypatch,loaded,heading,blocked_count,expected):
    grid=NS(data=[0],header=NS(stamp=NS(sec=10,nanosec=0)),info=NS(width=1,height=1,resolution=.02,
        origin=NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
    fake=NS(known_map=grid,now=lambda:10.,scan=object(),scan_at=10.,pose=lambda:(1.,1.,heading),loaded=loaded)
    collision=Mock(side_effect=[True]*blocked_count+[False])
    monkeypatch.setattr('jar_mission_control.mission_node.grid_collision',collision)
    if expected is None:
        with pytest.raises(MissionError,match='NO_CLEAR_CORRIDOR'):MissionNode.choose_recovery_step(fake)
    else:assert MissionNode.choose_recovery_step(fake)==expected
    for call in collision.call_args_list:
        assert call.args[5]==(1.,1.,heading) and call.args[-1]==loaded
