"""Skip a rack approach waypoint only through a fresh, verified corridor."""
import math
import sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
pytest.importorskip('rclpy')
ROOT=Path(__file__).resolve().parents[1]
for package in ('jar_navigation','jar_mission_control'):
    sys.path.insert(0,str(ROOT/'ros2_ws/src'/package))
from jar_mission_control.mission_node import MissionNode,LocalizationUnavailable
from nav_msgs.msg import OccupancyGrid


def approach_model():
    grid=OccupancyGrid();grid.info.width=grid.info.height=200;grid.info.resolution=.02
    grid.info.origin.orientation.w=1.;grid.data=[0]*40000;grid.header.stamp.sec=10
    return NS(p={'allow_lateral_motion':True,'lidar_mode':'full'},loaded=False,
        known_map=grid,scan=object(),scan_at=10.,now=lambda:10.,pose=lambda:(1.93,.69,math.pi),
        goto=Mock(),reposition=Mock(),transition=Mock())


@pytest.mark.parametrize('shift',[(0.,0.),(.5,.4)])
def test_clear_corridor_skips_intermediate_but_preserves_final_target(shift):
    fake=approach_model();dx,dy=shift
    fake.pose=lambda:(1.93+dx,.69+dy,math.pi)
    view=(1.52+dx,.68+dy);refine=(1.50+dx,.65+dy)
    MissionNode.approach_rack_view(fake,view,refine,math.pi,'rack example')
    fake.goto.assert_called_once_with(*refine,math.pi,'rack example')
    fake.reposition.assert_called_once_with(*refine,math.pi,position_tolerance=.015)
    assert fake.transition.call_args.args==('RACK_APPROACH_WAYPOINT_SKIPPED',)


@pytest.mark.parametrize('reason',['blocked','unknown','stale_map','stale_scan','missing_scan',
    'loaded','far','front120','online','no_lateral','no_refine'])
def test_uncertain_or_ineligible_shortcut_keeps_original_waypoint(reason):
    fake=approach_model();view=(1.52,.68);refine=(1.5,.65)
    if reason in ('blocked','unknown'):
        # A thin obstacle between endpoints must reject the complete corridor.
        for row in range(200):fake.known_map.data[row*200+85]=100 if reason=='blocked' else -1
    if reason=='stale_map':fake.known_map.header.stamp.sec=7
    if reason=='stale_scan':fake.scan_at=9.
    if reason=='missing_scan':fake.scan=None
    if reason=='loaded':fake.loaded=True
    if reason=='far':fake.pose=lambda:(2.5,.69,math.pi)
    if reason=='front120':fake.p['lidar_mode']='front120'
    if reason=='online':fake.p['online_slam']=True
    if reason=='no_lateral':fake.p['allow_lateral_motion']=False
    if reason=='no_refine':refine=[]
    MissionNode.approach_rack_view(fake,view,refine,math.pi,'rack example')
    fake.goto.assert_called_once_with(*view,math.pi,'rack example')
    fake.transition.assert_not_called()
    if refine:fake.reposition.assert_called_once_with(*refine,math.pi,position_tolerance=.015)
    else:fake.reposition.assert_not_called()


@pytest.mark.parametrize('distance',[0.,.003,.014])
def test_coarse_adjustment_already_in_tolerance_does_not_request_precise_rotation(distance):
    fake=NS(p={'allow_lateral_motion':True,'lidar_mode':'full'},
        pose=lambda:(distance,0.,.02),now=lambda:10.,spin=Mock(),
        rotate=Mock(),set_source=Mock(),stop=Mock(),cmd=Mock())
    MissionNode.reposition(fake,0.,0.,0.,position_tolerance=.015)
    fake.spin.assert_called_once();fake.stop.assert_called_once()
    fake.rotate.assert_not_called();fake.cmd.publish.assert_not_called()


def test_already_near_target_still_requires_fresh_pose_after_spin():
    fake=NS(p={'allow_lateral_motion':True,'lidar_mode':'full'},
        pose=Mock(side_effect=[(0.,0.,0.),LocalizationUnavailable('stale pose')]),
        now=lambda:10.,spin=Mock(),rotate=Mock(),set_source=Mock(),stop=Mock(),cmd=Mock())
    with pytest.raises(LocalizationUnavailable,match='stale pose'):
        MissionNode.reposition(fake,0.,0.,0.,position_tolerance=.015)
    fake.stop.assert_called_once();fake.cmd.publish.assert_not_called()


@pytest.mark.parametrize('position_tolerance,angle',[(.004,.02),(.015,.04)])
def test_outside_heading_tolerance_still_corrects(position_tolerance,angle):
    clock=[10.];poses=iter([(0.,0.,angle),(0.,0.,angle),(0.,0.,0.)])
    fake=NS(p={'allow_lateral_motion':True,'lidar_mode':'full'},
        pose=lambda:next(poses),now=lambda:clock[0],
        spin=lambda:clock.__setitem__(0,clock[0]+.05),
        rotate=Mock(),set_source=Mock(),stop=Mock(),cmd=Mock())
    MissionNode.reposition(fake,0.,0.,0.,position_tolerance=position_tolerance)
    assert fake.cmd.publish.call_args.args[0].angular.z<0.
    fake.stop.assert_called_once()


def test_recorded_b_approach_can_skip_the_36mm_intermediate_segment():
    import json
    f=json.loads((ROOT/'tests/fixtures/b_refine_rriPdj.json').read_text())
    fake=approach_model();g=f['grid'];grid=fake.known_map
    grid.info.width=g['width'];grid.info.height=g['height'];grid.info.resolution=g['resolution']
    grid.info.origin.position.x,grid.info.origin.position.y=g['origin'][:2]
    grid.data=[0]*(g['width']*g['height'])
    for i in f['occupied']:grid.data[i]=100
    for i in f['unknown']:grid.data[i]=-1
    pose=list(f['pose']);fake.pose=lambda:tuple(pose)
    fake.rotate=Mock(side_effect=lambda a:pose.__setitem__(2,a))
    fake.reposition.side_effect=lambda x,y,a,**kw:pose.__setitem__(slice(None),[x,y,a])
    fake.wait_dock_stopped=Mock();fake.navigate_goal=Mock()
    fake.goto=lambda *args:MissionNode.goto(fake,*args)
    MissionNode.approach_rack_view(fake,(1.52,.68),(1.50,.65),math.pi,'rack B')
    assert fake.transition.call_args_list[0].args==('RACK_APPROACH_WAYPOINT_SKIPPED',)
    fake.navigate_goal.assert_not_called()
    assert all(call.args[:2]==(1.50,.65) for call in fake.reposition.call_args_list)
    assert pose==[1.50,.65,math.pi]
