"""ROS message and mission gates for continuous mapping; no robot hardware."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
pytest.importorskip('rclpy')
SRC=Path(__file__).resolve().parents[1]/'ros2_ws/src'
for package in ('jar_navigation','jar_mission_control','jar_qr_scanner'):
    sys.path.insert(0,str(SRC/package))
from sensor_msgs.msg import LaserScan, CameraInfo
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from jar_navigation.scan_geometry import normalize_scan
from jar_qr_scanner.qr_scanner_node import QrScannerNode
from jar_mission_control.mission_node import LocalizationUnavailable, MissionNode, MissionError, MissionTimeout
import numpy as np


def test_normalized_ros_float32_metadata_has_exact_sample_count():
    msg=LaserScan();msg.ranges=[1.]*455;msg.angle_increment=2*math.pi/455
    msg.range_min=.05;msg.range_max=12.
    out=normalize_scan(msg)
    assert round((out.angle_max-out.angle_min)/out.angle_increment)+1==len(out.ranges)==450


def test_decode_evidence_without_calibration_never_publishes_fake_range():
    parameters=dict(stable_frames=1,require_camera_info=True)
    fake=SimpleNamespace(current_code='',stable_count=0,intrinsics=None,image_stamp=10.,
        get_parameter=lambda key:SimpleNamespace(value=parameters[key]),
        _report=Mock(),observation_pub=Mock(),get_logger=lambda:Mock())
    frame=np.zeros((100,100,3),np.uint8)
    QrScannerNode._on_code(fake,frame,'RACKA_ABCD',[(20,20),(60,20),(60,60),(20,60)])
    fake._report.assert_called_once()
    observation=json.loads(fake.observation_pub.publish.call_args.args[0].data)
    assert observation==dict(code='RACKA_ABCD',stamp=10.,metric_valid=False)


def test_uncalibrated_start_can_trigger_clock_but_clears_stale_rack_geometry():
    fake=SimpleNamespace(qr={},qr_geometry={'RACKA_ABCD':(.4,0.)},game_start=None,start_requested=True,
                         seen=lambda _:True,transition=Mock())
    MissionNode.qr_cb(fake,String(data=json.dumps(dict(code='RACKA_ABCD',stamp=10.,metric_valid=False))))
    assert not fake.qr_geometry
    MissionNode.qr_cb(fake,String(data=json.dumps(dict(code='START',stamp=10.,metric_valid=False))))
    assert fake.game_start==10.


def test_identity_mode_ignores_camera_intrinsics_even_with_calibration_available():
    parameters=dict(stable_frames=1)
    fake=SimpleNamespace(current_code='',stable_count=0,identity_only=True,
        intrinsics=(100.,100.,50.,50.,100,100),image_stamp=10.,
        get_parameter=lambda key:SimpleNamespace(value=parameters[key]),
        _report=Mock(),observation_pub=Mock())
    frame=np.zeros((100,100,3),np.uint8)
    QrScannerNode._on_code(fake,frame,'RACKA_ABCD',[(20,20),(60,20),(60,60),(20,60)])
    observation=json.loads(fake.observation_pub.publish.call_args.args[0].data)
    assert observation==dict(code='RACKA_ABCD',stamp=10.,metric_valid=False)


@pytest.mark.parametrize('fx',[0.,float('nan'),float('inf')])
def test_invalid_camera_info_revokes_old_intrinsics(fx):
    fake=SimpleNamespace(intrinsics=(1,1,1,1,100,100))
    msg=CameraInfo();msg.width=100;msg.height=100;msg.k=[fx,0.,50.,0.,60.,50.,0.,0.,1.]
    QrScannerNode.camera_info_cb(fake,msg)
    assert fake.intrinsics is None


def test_online_drop_requires_live_nonzero_slam_confidence_without_amcl_services():
    cov=[0.]*36;cov[0]=cov[7]=.0004;cov[35]=.0025
    fake=SimpleNamespace(p=dict(online_slam=True,drop_max_amcl_age_s=1.,drop_max_xy_sigma_m=.03,
        drop_max_yaw_sigma_rad=.08),pose=Mock(),scan=object(),scan_at=10.,now=lambda:10.,
        covariance=cov,amcl_stamp=9.9,transition=Mock(),amcl_update=Mock())
    assert MissionNode.drop_localization_quality(fake)['ok']
    fake.amcl_stamp=8.
    assert MissionNode.drop_localization_quality(fake)['reason']=='stale_slam'
    fake.amcl_stamp=9.9;cov[0]=0.
    assert not MissionNode.drop_localization_quality(fake)['ok']
    fake.amcl_update.call_async.assert_not_called()


def test_online_failure_cannot_fall_back_to_amcl_or_release():
    fake=SimpleNamespace(p=dict(online_slam=True),goto=Mock())
    with pytest.raises(MissionError,match='Online unloading'):
        MissionNode.recover_drop_localization(fake,dict(ok=False,reason='uncertain_slam'))
    fake.goto.assert_not_called()


def test_online_goto_observes_route_before_actual_goal():
    calls=[]
    fake=SimpleNamespace(p={'online_slam':True},observe_route=lambda *a:calls.append('observe'),
        navigate_goal=lambda *a:calls.append('navigate'))
    MissionNode.goto(fake,1.,2.,0.,'rack A')
    assert calls==['observe','navigate']


@pytest.mark.parametrize('loaded,cleared',[(True,True),(True,False),(False,False)])
def test_blocked_loaded_route_rechecks_one_fresh_map_without_moving(loaded,cleared):
    grid=OccupancyGrid()
    grid.info.width=grid.info.height=30
    grid.info.resolution=.05
    grid.data=[0]*900
    grid.data[7*30+7]=-1
    fake=SimpleNamespace(loaded=loaded,wall_map=grid,rack_positions={},spin=Mock(),
        online_route_pose=lambda:(.375,.375,0.),transition=Mock(),navigate_goal=Mock())

    def refresh():
        if cleared:
            grid.data=[0]*900

    fake.wait_for_new_map=Mock(side_effect=refresh)
    if cleared:
        MissionNode.observe_route(fake,1.,1.,0.,'unload aisle')
    else:
        with pytest.raises(MissionError,match='footprint is not fully observed free'):
            MissionNode.observe_route(fake,1.,1.,0.,'unload aisle')
    assert fake.wait_for_new_map.call_count==int(loaded)
    fake.navigate_goal.assert_not_called()


@pytest.mark.parametrize('failure',['arrived outside tolerance','timed out','stale localization'])
def test_online_nav_retries_from_a_fresh_map_after_missed_arrival(failure):
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time

    actions=[]
    result=Mock()
    result.result.return_value.status=GoalStatus.STATUS_SUCCEEDED
    handle=Mock(accepted=True,get_result_async=Mock(return_value=result))
    handle.cancel_goal_async.side_effect=lambda: actions.append('cancel') or Mock()
    future=Mock()
    future.result.return_value=handle
    nav=Mock()
    nav.send_goal_async.side_effect=lambda goal: actions.append('goal') or future

    def wait(predicate,timeout,label):
        if label=='Nav2 rack A' and actions==['goal']:
            if failure=='timed out':
                raise MissionTimeout(label+' timeout')
            if failure=='stale localization':
                result.done.return_value=False
                predicate()

    fake=SimpleNamespace(p=dict(online_slam=True,map_frame='map',behavior_tree='tree.xml',nav_timeout_s=5.),
        nav=nav,wait=wait,wait_for_new_map=lambda:actions.append('fresh map'),wall_map_at=12.,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=Time)),
        online_route_pose=Mock(side_effect=LocalizationUnavailable('Stale localization/odometry')),
        stop=Mock(),set_source=Mock(),transition=Mock(),rotate=Mock(),
        pose=Mock(side_effect=[(.75,1.,0.),(.76,1.,0.),(1.,1.,0.)] if failure=='arrived outside tolerance'
                              else [(.76,1.,0.),(1.,1.,0.)]))
    MissionNode.navigate_goal(fake,1.,1.,0.,'rack A')
    assert actions==['goal']+(['cancel'] if failure!='arrived outside tolerance' else [])+['fresh map','goal']


def test_online_recovery_waits_stopped_for_new_grid_and_matching_pose():
    fake=SimpleNamespace(now=Mock(side_effect=[10.,11.,11.,11.,11.]),wall_map=object(),wall_map_at=10.5,
        amcl_stamp=10.,set_source=Mock(),transition=Mock(),
        online_route_pose=Mock(side_effect=[LocalizationUnavailable('stale TF'),(0.,0.,0.)]))

    def wait(predicate,timeout,label):
        fake.set_source.assert_called_once_with('stop')
        assert not predicate()  # New grid alone cannot release the robot.
        fake.amcl_stamp=10.1
        assert not predicate()  # A newer but stale pose is also inadequate.
        fake.amcl_stamp=10.9
        assert not predicate()  # A pose message cannot replace live TF/odom.
        assert predicate()

    fake.wait=wait
    MissionNode.wait_for_new_map(fake)
    assert fake.transition.call_args.args==('LOCALIZATION_RECOVERED',)


def test_online_turn_keeps_map_target_after_localization_recovery():
    fake=SimpleNamespace(p={'online_slam':True},set_source=Mock(),wait_for_new_map=Mock(),
        pose=Mock(side_effect=[(0.,0.,.1),(0.,0.,.5)]),
        odom_pose=Mock(side_effect=[(0.,0.,.2),(0.,0.,.5)]),
        rotate_odom=Mock(side_effect=[LocalizationUnavailable('transient loss'),None]))
    MissionNode.rotate(fake,.6)
    fake.wait_for_new_map.assert_called_once_with()
    assert [call.args[0] for call in fake.rotate_odom.call_args_list]==pytest.approx([.6,.6])
    assert all(call.kwargs=={'require_localization':True} for call in fake.rotate_odom.call_args_list)


def test_active_online_turn_stops_publishing_motion_on_localization_loss():
    fake=SimpleNamespace(p={'online_slam':True},now=lambda:0.,set_source=Mock(),spin=Mock(),stop=Mock(),cmd=Mock(),
        odom_pose=Mock(return_value=(0.,0.,0.)),
        online_route_pose=Mock(side_effect=[(0.,0.,0.),LocalizationUnavailable('lost during turn')]))
    with pytest.raises(LocalizationUnavailable,match='lost during turn'):
        MissionNode.rotate_odom(fake,.3,require_localization=True)
    fake.cmd.publish.assert_called_once()
    fake.stop.assert_called_once_with()


def test_online_turn_uses_live_slam_heading_with_wrong_wheel_angle():
    clock=[0.]
    fake=SimpleNamespace(p={'online_slam':True},now=lambda:clock[0],set_source=Mock(),
        spin=lambda:clock.__setitem__(0,clock[0]+.1),stop=Mock(),cmd=Mock(),
        odom_pose=Mock(return_value=(0.,0.,-1.)),
        online_route_pose=lambda:(0.,0.,.2 if clock[0]<.2 else .3))
    MissionNode.rotate_odom(fake,.3,require_localization=True)
    commands=[call.args[0].angular.z for call in fake.cmd.publish.call_args_list]
    assert commands[0]==pytest.approx(.25) and all(value==0. for value in commands[1:])
    assert clock[0]>=.5
    fake.odom_pose.assert_not_called()
    fake.stop.assert_called_once()


def test_unload_lane_corrects_lateral_error_using_latest_pose_and_stops():
    fake=SimpleNamespace(p={},wall_map=object(),wall_map_at=5.,now=lambda:5.,
        set_source=Mock(),spin=Mock(),stop=Mock(),cmd=Mock(),
        pose=Mock(side_effect=[(.9,.9,0.),(.95,1.06,0.),(1.,1.,0.)]))
    MissionNode.follow_online_drop_lane(fake,1.,1.,0.)
    first,second=[call.args[0] for call in fake.cmd.publish.call_args_list]
    assert first.linear.y>0 and second.linear.y<0
    fake.stop.assert_called_once()


def test_obstructed_unload_lane_retries_from_aisle_once_with_new_map():
    calls=[]
    def blocked(*args):
        calls.append('lane')
        raise MissionTimeout('lane blocked')

    fake=SimpleNamespace(drop_field_start=(0.,0.,0.),p=dict(start_pose=[0.,0.,0.],
        online_drop_field_width_m=2.,drop_x=[2.7],drop_y=[.55]),goto=lambda *args:calls.append('aisle'),
        follow_online_drop_lane=blocked,wait_for_new_map=lambda:calls.append('fresh map'),
        transition=Mock(),set_source=Mock(),pose=lambda:(2.4,.55,math.pi),wall_map_at=5.)
    with pytest.raises(MissionTimeout,match='lane blocked'):
        MissionNode.stage_online_drop(fake,0,(2.7,.55,math.pi))
    assert calls==['aisle','lane','fresh map','aisle','lane']


@pytest.mark.parametrize('slot,offset',[(0,0.),(1,.05)])
def test_inner_drop_lane_hands_off_west_of_unchanged_release_target(slot,offset):
    # The mapping frame is rotated +90°, so field west is negative map y.
    fake=SimpleNamespace(drop_field_start=(0.,0.,0.),p=dict(start_pose=[0.,0.,math.pi/2],
        online_slam=True,online_drop_wall_localization=True,online_drop_stage_in_aisle=True,
        online_drop_field_width_m=2.,drop_x=[-.55,-.55],drop_y=[2.67,2.32]),
        transition=Mock(),goto=Mock(),follow_online_drop_lane=Mock(),verify_online_wall_drop=Mock())
    fake.stage_online_drop=lambda *args:MissionNode.stage_online_drop(fake,*args)
    release=(-.55,fake.p['drop_y'][slot]+.043,-math.pi/2)
    MissionNode.navigate_drop(fake,slot,release)
    assert fake.follow_online_drop_lane.call_args.args==pytest.approx((release[0],release[1]-offset,release[2]))
    fake.verify_online_wall_drop.assert_called_once_with(slot,release)


@pytest.mark.parametrize('values',[[],[-1]*4,[0]*3,[0]*4])
def test_only_nonempty_observed_maps_can_make_boot_ready(values):
    fake=SimpleNamespace(wall_map=None,publish_rack_map=Mock(),now=lambda:10.)
    msg=OccupancyGrid();msg.info.width=msg.info.height=2;msg.info.resolution=.05;msg.data=values
    MissionNode.wall_map_cb(fake,msg)
    assert (fake.wall_map is not None)==(values==[0]*4)
