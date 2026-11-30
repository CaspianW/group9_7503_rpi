"""Post-braking release checks and bounded, supervised lane correction."""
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
from jar_mission_control.mission_node import MissionNode,MissionError,DropLaneBlocked
from jar_navigation.safety import base_for_rack


def test_recorded_stopped_pose_passes_relaxed_lane_check():
    f=json.loads((ROOT/'tests/fixtures/drop_lane_kDdXzM.json').read_text())
    p=f['parameters'];p['exit_obstacle_circle']=[0.,0.,0.]
    pose=list(f['before_stop'])
    fake=NS(p=p,delivered=[],pose=lambda:tuple(pose),stop=Mock(),
        wait_dock_stopped=lambda:pose.__setitem__(slice(None),f['after_stop']),
        drop_localization_quality=Mock(return_value={'ok':True}),correct_drop_lane=Mock())
    fake.remaining_drop_lanes_clear=lambda rack:MissionNode.remaining_drop_lanes_clear(fake,rack)
    fake.verified_release_pose=lambda planned:MissionNode.verified_release_pose(fake,planned)
    planned=(p['drop_x'][0],p['drop_y'][0],p['drop_yaw'][0])
    assert MissionNode.settled_release_pose(fake,planned)
    fake.correct_drop_lane.assert_not_called()


@pytest.mark.parametrize('outcome',['ready','corrected','still_blocked','outside_region','bad_localization'])
def test_release_waits_for_stop_and_only_retries_lane_failure(outcome):
    order=[];blocked=DropLaneBlocked('lane blocked')
    results={'ready':[(1.,1.,0.)], 'corrected':[blocked,(1.,1.,0.)],
             'still_blocked':[blocked,blocked], 'outside_region':[MissionError('outside region')],
             'bad_localization':[]}[outcome]
    fake=NS(p={'release_in_region':True},stop=Mock(),
        wait_dock_stopped=lambda:order.append('stopped'),
        drop_localization_quality=Mock(return_value={'ok':outcome!='bad_localization'}),
        correct_drop_lane=Mock(side_effect=lambda _:order.append('corrected')))
    def verify(_):
        assert order[-1]=='stopped'
        result=results.pop(0)
        if isinstance(result,Exception):raise result
        return result
    fake.verified_release_pose=Mock(side_effect=verify)
    if outcome in ('ready','corrected'):
        assert MissionNode.settled_release_pose(fake,(1.,1.,0.))==(1.,1.,0.)
    else:
        with pytest.raises(MissionError):MissionNode.settled_release_pose(fake,(1.,1.,0.))
    assert fake.correct_drop_lane.call_count==(1 if outcome in ('corrected','still_blocked') else 0)
    assert order==(['stopped','corrected','stopped'] if outcome in ('corrected','still_blocked') else ['stopped'])


@pytest.mark.parametrize('case',['clear','map_blocked','scan_blocked','unobserved','stale_scan',
                                 'stale_map','stuck','drift','heading','target_blocked','outside','too_far',
                                 'new_obstacle','scan_expires','timeout'])
def test_bounded_lane_correction_checks_live_clearance_and_progress(case):
    planned=(2.72,.57,math.pi)
    pose=list(base_for_rack(2.72,.62 if case!='too_far' else .67,math.pi))
    initial=pose[:];clock=[10.];command=[None];sent=[]
    q=NS(x=0.,y=0.,z=0.,w=1.)
    grid=NS(header=NS(stamp=NS(sec=10,nanosec=0)),data=[0]*(200*120),info=NS(
        width=200,height=120,resolution=.02,origin=NS(position=NS(x=0.,y=0.),orientation=q)))
    scan=NS(header=NS(frame_id='laser'),ranges=[float('inf')]*360,angle_min=-math.pi,
        angle_increment=math.pi/180,range_min=.01,range_max=10.)
    if case=='map_blocked':grid.data=[100]*len(grid.data)
    if case=='scan_blocked':scan.ranges[270]=.22  # +body y: swept loaded rack hits it.
    if case=='unobserved':scan.ranges=[float('nan')]*360
    fake=NS(p={'allow_lateral_motion':True,'lidar_mode':'full','drop_position_tolerance_m':.08,
        'rack_leg_x':.075,'rack_leg_y':.18,'rack_leg_radius':.016,
        'drop_region':[2.2,2.99,.3,1.7] if case!='outside' else [2.2,2.99,.4,1.7]},
        loaded=True,pose=lambda:tuple(pose),now=lambda:clock[0],known_map=grid,scan=scan,scan_at=10.,
        set_source=Mock(),transition=Mock(),motion_status='ready',
        remaining_drop_lanes_clear=Mock(return_value=case!='target_blocked'),
        tf=NS(lookup_transform=lambda *a:NS(transform=NS(translation=NS(x=0.,y=0.),rotation=q))))
    def stop():command[0]=None
    fake.stop=Mock(side_effect=stop)
    def publish(cmd):
        assert math.hypot(cmd.linear.x,cmd.linear.y)<=.03000001
        assert abs(cmd.angular.z)<=.1
        sent.append(cmd);command[0]=cmd
    fake.cmd=NS(publish=publish)
    def spin():
        clock[0]+= .05
        stamp=clock[0]-(3. if case=='stale_map' else .001)
        grid.header.stamp.sec,grid.header.stamp.nanosec=divmod(round(stamp*1e9),1_000_000_000)
        fake.scan_at=clock[0]-(1. if case=='stale_scan' else .001)
        if command[0] is not None and case!='stuck':
            v=command[0];c,s=math.cos(pose[2]),math.sin(pose[2])
            dt=.01 if case=='timeout' else .05
            pose[0]+=(c*v.linear.x-s*v.linear.y)*dt
            pose[1]+=(s*v.linear.x+c*v.linear.y)*dt
            pose[2]+=v.angular.z*.05
            if case=='drift':pose[0]+=.02
            if case=='heading':pose[2]+=.04
            if case=='new_obstacle':scan.ranges[270]=.22
            if case=='scan_expires':fake.scan_at=clock[0]-1.
    fake.spin=spin
    if case=='clear':
        MissionNode.correct_drop_lane(fake,planned)
        assert math.dist(pose[:2],base_for_rack(*planned)[:2])<=.004 and sent
        assert math.dist(initial[:2],pose[:2])<=.08
    else:
        reason={'map_blocked':'fresh clear map/scan','stale_scan':'fresh clear map/scan',
                'stale_map':'fresh clear map/scan','scan_expires':'fresh clear map/scan',
                'scan_blocked':'blocked in live scan','new_obstacle':'blocked in live scan',
                'unobserved':'scan direction unobserved','stuck':'no progress','timeout':'timeout',
                'drift':'deviation','heading':'deviation','target_blocked':'target remains blocked',
                'outside':'leave destination region','too_far':'8 cm bound'}[case]
        with pytest.raises(MissionError,match=reason):MissionNode.correct_drop_lane(fake,planned)
        if case not in ('stuck','drift','heading','new_obstacle','scan_expires','timeout'):assert not sent
        if case in ('new_obstacle','scan_expires'):assert len(sent)==1
    assert command[0] is None


def test_non_region_release_keeps_existing_verification():
    fake=NS(p={},verified_release_pose=Mock(return_value=(1.,2.,3.)))
    assert MissionNode.settled_release_pose(fake,(1.,2.,3.))==(1.,2.,3.)
