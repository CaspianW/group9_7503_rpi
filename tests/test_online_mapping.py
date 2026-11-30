"""Real input geometry, field alignment, and observed-space route regressions."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import pytest

SRC=Path(__file__).resolve().parents[1]/'ros2_ws/src'
sys.path.insert(0,str(SRC/'jar_navigation'))
sys.path.insert(0,str(SRC/'jar_mission_control'))
from jar_navigation.scan_geometry import normalize_scan, mask_rack_returns
from jar_mission_control.online_mapping import align_mission, approach_waypoint


def scan(count=451):
    return SimpleNamespace(ranges=[2.]*count,angle_min=.003,
        angle_increment=(2*math.pi-.01)/count,angle_max=2*math.pi-.007,
        intensities=[3.]*count,range_min=.05,range_max=12.,time_increment=.1/count,
        scan_time=.1,header=SimpleNamespace(stamp=123,frame_id='laser'))


@pytest.mark.parametrize('count',range(447,456))
def test_variable_scan_geometry_is_fixed_without_inventing_returns(count):
    source=scan(count);source.ranges[20]=float('nan');source.ranges[150]=0.
    out=normalize_scan(source)
    assert len(out.ranges)==450
    assert round((out.angle_max-out.angle_min)/out.angle_increment)+1==450
    assert out.angle_min==0.
    assert out.header.stamp==123 and out.time_increment==0.
    assert all(math.isnan(r) or r==2. for r in out.ranges)
    assert source.angle_min==.003 and len(source.ranges)==count
    assert math.isnan(out.ranges[20])


def test_rack_mask_preserves_background_and_obstacle_input():
    s=scan();s.angle_min=0.;s.angle_increment=2*math.pi/451
    s.ranges[0]=1.;s.ranges[1]=3.
    out=mask_rack_returns(s,(0.,0.,0.),[(1.,0.,0.)])
    assert math.isnan(out.ranges[0])
    assert out.ranges[1]==3. and s.ranges[0]==1.
    assert normalize_scan(s).ranges[0]==1.


@pytest.mark.parametrize('increment',[0.,-.01,float('nan'),1.])
def test_invalid_scan_is_rejected(increment):
    s=scan();s.angle_increment=increment
    with pytest.raises(ValueError):normalize_scan(s)


def test_alignment_rotates_every_target_and_preserves_original():
    p=dict(start_pose=[1.,2.,0.],end_pose=[3.,2.,0.],end_view_pose=[2.,2.,0.],
           use_start_exit_pose=True,start_exit_pose=[1.,3.,0.],
           rack_x=[2.],rack_y=[2.],rack_yaw=[0.],drop_x=[3.],drop_y=[2.],drop_yaw=[math.pi])
    q=align_mission(p,(0.,0.,math.pi/2))
    assert q['start_pose']==pytest.approx([0.,0.,math.pi/2])
    assert q['start_exit_pose']==pytest.approx([-1.,0.,math.pi/2])
    assert q['rack_x']==pytest.approx([0.]) and q['rack_y']==pytest.approx([1.])
    assert q['drop_yaw']==pytest.approx([-math.pi/2])
    assert p['rack_x']==[2.]


def test_unseen_target_advances_only_through_known_space():
    data=[0 if x<60 else -1 for y in range(80) for x in range(100)]
    waypoint=approach_waypoint(data,100,80,.02,(0.,0.),(.5,.8),(1.7,.8),.2)
    assert .8<waypoint[0]<1.01
    assert waypoint[1]==pytest.approx(.8,abs=.02)
    assert -1 in data  # Does not edit the input into an ideal/free map.


def test_known_route_needs_no_survey_and_disconnected_space_is_not_used():
    data=[0]*8000
    assert approach_waypoint(data,100,80,.02,(0.,0.),(.5,.8),(1.7,.8),.2) is None
    for y in range(80):data[y*100+40]=100
    with pytest.raises(ValueError,match='no observed corridor'):
        approach_waypoint(data,100,80,.02,(0.,0.),(.5,.8),(1.7,.8),.2)


def test_unknown_footprint_cannot_authorize_motion():
    with pytest.raises(ValueError,match='footprint'):
        approach_waypoint([-1]*8000,100,80,.02,(0.,0.),(.5,.8),(1.7,.8),.2)
