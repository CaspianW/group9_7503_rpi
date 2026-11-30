"""Run in the sourced Jazzy environment; no simulator required."""
from pathlib import Path
from types import SimpleNamespace
import sys
from unittest.mock import Mock, call
import pytest

pytest.importorskip('rclpy')
SRC=Path(__file__).resolve().parents[1]/'ros2_ws/src'
for name in ('jar_qr_scanner','jar_mission_control','jar_gazebo','jar_navigation'): sys.path.insert(0,str(SRC/name))
from jar_qr_scanner.qr_scanner_node import QrScannerNode,rectified_points
from jar_mission_control.mission_node import MissionNode,MissionError,QrNotObserved
from jar_gazebo.eval_mission import corners
from geometry_msgs.msg import Pose
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from jar_navigation.supervisor import Supervisor
import cv2
import numpy as np


def test_motor_fault_precedes_stale_localization_and_stays_latched(monkeypatch):
    import json
    import jar_mission_control.mission_node as module
    fake=SimpleNamespace(motor_fault_reason=None,stop=Mock())
    message=SimpleNamespace(data=json.dumps(dict(motor_fault=3,motor_fault_wheel=4,
        motor_fault_latched=True,motor_fault_detail=dict(
            code=3,wheel=4,reason='no_encoder_feedback'))))
    MissionNode.v8_status_cb(fake,message)
    fake.stop.assert_called_once()
    assert 'code=3, wheel=4' in fake.motor_fault_reason
    MissionNode.v8_status_cb(fake,SimpleNamespace(data='{"motor_fault":0}'))
    with pytest.raises(MissionError,match='no_encoder_feedback'):
        MissionNode.pose(fake)
    monkeypatch.setattr(module.rclpy,'ok',lambda:True)
    monkeypatch.setattr(module.rclpy,'spin_once',lambda *a,**k:None)
    with pytest.raises(MissionError,match='code=3, wheel=4'):
        MissionNode.spin(fake)


@pytest.mark.parametrize('payload',['bad json','[]','null','{"motor_fault":0}'])
def test_unrelated_motor_status_does_not_abort(payload):
    fake=SimpleNamespace(motor_fault_reason=None,stop=Mock())
    MissionNode.v8_status_cb(fake,SimpleNamespace(data=payload))
    assert fake.motor_fault_reason is None
    fake.stop.assert_not_called()


@pytest.mark.parametrize('policy',['best_effort','reliable'])
def test_camera_subscription_uses_requested_reliability_and_latest_frame(policy,tmp_path):
    import rclpy
    from rclpy.qos import ReliabilityPolicy
    rclpy.init(args=['--ros-args','-p',f'image_reliability:={policy}',
                    '-p',f'save_dir:={tmp_path}'])
    scanner=None
    try:
        # Exercise the normal ROS parameter entry point without a camera.
        scanner=QrScannerNode()
        assert scanner.sub.qos_profile.depth==1
        assert scanner.sub.qos_profile.reliability==getattr(ReliabilityPolicy,policy.upper())
    finally:
        if scanner is not None:
            scanner.destroy_node()
        rclpy.try_shutdown()


def test_video_preserves_simulation_timeline_across_missing_and_reordered_frames(tmp_path):
    import io
    import importlib.util
    spec=importlib.util.spec_from_file_location('record_sim',SRC.parents[1]/'scripts/record_sim.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    output=io.BytesIO()
    fake=SimpleNamespace(first_stamp=None,last_stamp=None,source_frames=0,max_source_gap=0.,
        bridge=SimpleNamespace(imgmsg_to_cv2=lambda *_:np.zeros((480,640,3),np.uint8)),
        camera=None,camera_stamp=None,start_stamp=10.,state='START',mode='full',stage='mission',delivered=set(),
        lift=0.,last_qr='START',fps=10,frames=0,previous_frame=None,encoder=SimpleNamespace(stdin=output),
        stamp=module.Recorder.stamp)
    def msg(sec,nsec=0):return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec,nanosec=nsec)))
    module.Recorder.overview_cb(fake,msg(10))
    module.Recorder.overview_cb(fake,msg(10,300000000))
    module.Recorder.overview_cb(fake,msg(10,200000000))
    assert fake.frames==4 and fake.source_frames==2
    assert fake.max_source_gap==pytest.approx(.3)
    assert len(output.getvalue())==4*1280*720*3


def test_distorted_camera_corners_recover_metric_tag_width_and_bearing():
    matrix=np.array([[600.,0.,640.],[0.,600.,360.],[0.,0.,1.]])
    distortion=np.array([-.2,.03,.001,-.001,0.])
    corners=np.array([[.2,-.04,1.],[.28,-.04,1.],[.28,.04,1.],[.2,.04,1.]])
    pixels,_=cv2.projectPoints(corners,np.zeros(3),np.zeros(3),matrix,distortion)
    recovered=rectified_points(pixels,matrix,distortion,'plumb_bob')
    expected=corners[:,:2]*600.+np.array([640.,360.])
    assert np.max(np.abs(recovered-expected))<.001
    assert np.max(np.abs(pixels.reshape(-1,2)-expected))>1.
    with pytest.raises(ValueError):rectified_points(pixels,matrix,distortion,'unknown_model')


def test_qr_republishes_observations_but_archives_once(tmp_path):
    pub=Mock(); logger=Mock()
    fake=SimpleNamespace(qr_pub=pub,logged=set(),save_dir=str(tmp_path),
        get_logger=lambda:logger,get_parameter=lambda _:SimpleNamespace(value=str(tmp_path/'log.txt')))
    frame=np.zeros((80,80,3),dtype=np.uint8)
    QrScannerNode._report(fake,'START',frame)
    QrScannerNode._report(fake,'START',frame)
    assert pub.publish.call_count==2
    assert len(list(tmp_path.glob('*.png')))==1
    assert (tmp_path/'log.txt').read_text().count('START')==1


@pytest.mark.parametrize('code',['START','END','RACKA_4X6M','RACKB_AM9L','RACKC_K8Y3','RACKD_R983'])
def test_real_decoder_recognizes_generated_labels(code):
    frame=cv2.imread(str(SRC/'jar_gazebo/qr_codes'/(code+'.png')))
    result=QrScannerNode.decode(None,frame)
    assert result and result[0]==code


def test_missing_qr_is_failure_not_lift_permission():
    fake=SimpleNamespace(p={'sim_mode':False,'qr_timeout_s':0.},transition=Mock(),qr={},now=lambda:0.)
    with pytest.raises(MissionError,match='Required QR'):
        MissionNode.confirm_qr(fake,'RACKA_4X6M')


@pytest.mark.parametrize('mode,angle,first_dwell',[('front120',.25,1.),('full',.03,None)])
def test_qr_search_uses_bounded_dwell_without_accepting_missing_qr(mode,angle,first_dwell):
    code='RACKA_4X6M'
    confirm=Mock(side_effect=[QrNotObserved(),0.])
    fake=SimpleNamespace(p={'lidar_mode':mode,'qr_search_timeout_s':1.,
        'camera_x':.1325,'qr_face_offset':.076},confirm_qr=confirm,rotate=Mock(),
        qr_geometry={code:(.2515,0.)},confirmed_code=code,pose=lambda:(0.,0.,0.),transition=Mock())
    fake.confirm_qr_with_search=MissionNode.confirm_qr_with_search.__get__(fake)
    distance,heading=MissionNode.align_rack(fake,code,None,0.)
    from jar_navigation.safety import SUPPORT_X, SUPPORT_Y
    import math
    assert distance==pytest.approx(math.hypot(.46-SUPPORT_X,SUPPORT_Y))
    assert heading==pytest.approx(math.atan2(-SUPPORT_Y,.46-SUPPORT_X))
    assert [c.args[2] for c in confirm.call_args_list]==[first_dwell,1.]
    fake.rotate.assert_called_once_with(-angle)
    confirm.side_effect=QrNotObserved()
    with pytest.raises(MissionError,match='bounded visual search'):
        MissionNode.align_rack(fake,code,None,0.)


@pytest.mark.parametrize('last_read',[0.,QrNotObserved()])
def test_end_can_retry_two_angles_after_missing_first_view(last_read):
    fake=SimpleNamespace(p={'qr_search_timeout_s':1.},rotate=Mock(),transition=Mock(),
        confirm_qr=Mock(side_effect=[QrNotObserved(),QrNotObserved(),last_read]))
    if isinstance(last_read,QrNotObserved):
        with pytest.raises(QrNotObserved,match='bounded visual search: END'):
            MissionNode.confirm_qr_with_search(fake,'END',None,0.,.08)
    else:
        assert MissionNode.confirm_qr_with_search(fake,'END',None,0.,.08)==0.
    assert [c.args[0] for c in fake.rotate.call_args_list]==pytest.approx([-.08,.08])
    assert fake.confirm_qr.call_args_list==[call('END',None,None),call('END',None,1.),call('END',None,1.)]


def test_qr_search_propagates_invalid_geometry_without_moving():
    fake=SimpleNamespace(confirm_qr=Mock(side_effect=MissionError('Invalid camera geometry')),rotate=Mock())
    with pytest.raises(MissionError,match='Invalid camera geometry'):
        MissionNode.confirm_qr_with_search(fake,'RACKA_4X6M',None,0.,.08)
    fake.rotate.assert_not_called()


def test_alignment_corrects_heading_even_when_translation_is_already_close():
    fake=SimpleNamespace(p={'allow_lateral_motion':False},pose=lambda:(1.,1.,.12),rotate=Mock())
    MissionNode.reposition(fake,1.001,1.,0.)
    fake.rotate.assert_called_once_with(0.)


def test_aisle_waypoint_residual_does_not_request_a_blind_reverse_or_half_turn():
    import math
    clock=iter([0.,.1])
    poses=iter([(0.,-.007,-math.pi/2),(-.09,-.007,-math.pi/2)])
    fake=SimpleNamespace(odom_pose=lambda:next(poses),rotate_odom=Mock(),set_source=Mock(),
        now=lambda:next(clock),spin=Mock(),stop=Mock(),cmd=Mock(),p={'front_lateral_speed':.12})
    MissionNode.move_front_local(fake,-.1,0.,-math.pi/2,-math.pi/2,8.,position_tolerance=.02)
    # The only turn request is the final heading check, not an initial half-turn.
    fake.rotate_odom.assert_called_once_with(-math.pi/2)
    fake.cmd.publish.assert_not_called()


def test_stale_and_future_camera_timestamps_are_not_fresh():
    fake=SimpleNamespace(now=lambda:10.,p={'qr_stale_s':.5},qr={'old':(9.,0.),'future':(11.,0.),'fresh':(9.8,0.)})
    assert not MissionNode.seen(fake,'old')
    assert not MissionNode.seen(fake,'future')
    assert MissionNode.seen(fake,'fresh')


def test_unverified_lift_configuration_cannot_silently_succeed():
    fake=SimpleNamespace(stop=Mock(),lifter=Mock(),p={'require_lift_feedback':False})
    with pytest.raises(MissionError,match='feedback'):
        MissionNode.set_lift(fake,90)


def test_sim_lift_contact_waits_until_attachment_height_is_reached():
    fake=SimpleNamespace(p={'require_lift_feedback':True,'sim_mode':True,'lifter_contact_angle':74},
                         stop=Mock(),lifter=Mock(),now=lambda:1.,lift=71,lift_at=1.)

    def wait(predicate, timeout, label):
        assert not predicate()
        fake.lift=73
        assert predicate()

    fake.wait=wait
    MissionNode.set_lift(fake,74)


def test_rack_tracking_clears_obstacle_before_retrying_lateral_sweep():
    from jar_navigation.safety import SUPPORT_X, SUPPORT_Y
    fake=SimpleNamespace(p={'sim_mode':False},set_source=Mock(),stop=Mock(),transition=Mock(),
                         scan=None,motion_status='ready',motion_status_at=0.,cmd=Mock())
    samples=iter([(.48,-.03,0.)]*2+[(.25,-.03,0.)]*3+[(SUPPORT_X,SUPPORT_Y,0.)]*4)
    steps=iter(range(1,10))
    clock=[0.]

    def spin():
        step=next(steps)
        clock[0]=step*.1
        fake.scan=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0,nanosec=step*100_000_000)))
        if step==2:
            fake.motion_status='rotation_map_obstacle'
            fake.motion_status_at=clock[0]

    fake.now=lambda:clock[0]
    fake.odom_pose=lambda:(0.,0.,0.)
    fake.spin=spin
    fake.rack_pose_in_base=lambda *args,**kwargs:next(samples)
    MissionNode.dock_with_live_lidar(fake,(.49,-.03,0.))
    commands=[call.args[0] for call in fake.cmd.publish.call_args_list]
    lateral,advance,retry=commands[0],commands[1],commands[3]
    assert lateral.linear.x==0 and -.08<=lateral.linear.y<0
    assert advance.linear.y==0 and 0<advance.linear.x<=.035 and advance.angular.z==0
    assert retry.linear.x==0 and -.075<retry.linear.y<0
    assert [call.args[0] for call in fake.transition.call_args_list]==['RACK_DOCK_CLEAR_AISLE','RACK_DOCK_VERIFIED']


def test_rack_prediction_cannot_authorize_lifting():
    from jar_navigation.safety import SUPPORT_X, SUPPORT_Y
    clock=[0.];step=[0]
    fake=SimpleNamespace(p={'sim_mode':False},set_source=Mock(),stop=Mock(),transition=Mock(),
        cmd=Mock(),odom_pose=lambda:(0.,0.,0.),now=lambda:clock[0],scan=None,
        motion_status='ready',motion_status_at=0.)
    def spin():
        step[0]+=1;clock[0]=step[0]*.1
        fake.scan=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0,nanosec=step[0]*100_000_000)))
    def measure(*args,**kwargs):
        if step[0]==3:raise ValueError('one missing fit')
        return SUPPORT_X,SUPPORT_Y,0.
    fake.spin=spin;fake.rack_pose_in_base=measure
    MissionNode.dock_with_live_lidar(fake,(SUPPORT_X,SUPPORT_Y,0.))
    assert step[0]==6  # Three new measured frames after the missing fit.
    fake.cmd.publish.assert_not_called()


def test_rack_prediction_stops_after_brief_fit_loss():
    clock=[0.];step=[0];published=[];stopped=[]
    fake=SimpleNamespace(p={'sim_mode':False},set_source=Mock(),transition=Mock(),
        odom_pose=lambda:(0.,0.,0.),now=lambda:clock[0],scan=None,
        motion_status='ready',motion_status_at=0.)
    fake.stop=lambda:stopped.append(clock[0])
    fake.cmd=SimpleNamespace(publish=lambda msg:published.append(clock[0]))
    def spin():
        step[0]+=1;clock[0]=step[0]*.1
        fake.scan=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0,nanosec=step[0]*100_000_000)))
    def measure(*args,**kwargs):raise ValueError('missing legs')
    fake.spin=spin;fake.rack_pose_in_base=measure
    with pytest.raises(MissionError,match='TRACK_LOST'):
        MissionNode.dock_with_live_lidar(fake,(.4,0.,0.))
    assert published and max(published)<=.25
    assert min(stopped)==pytest.approx(.3)


@pytest.mark.parametrize('moves',[True,False])
def test_stopped_dock_waits_for_actual_step_after_enable_handshake(moves):
    from jar_navigation.safety import SUPPORT_X,SUPPORT_Y
    clock=[0.];angle=[0.];command=[Twist()];observations=[0]
    fake=SimpleNamespace(p={'sim_mode':False},set_source=Mock(),transition=Mock(),
        now=lambda:clock[0],odom_pose=lambda:(0.,0.,angle[0]),motion_status='ready')
    fake.cmd=SimpleNamespace(publish=lambda msg:command.__setitem__(0,msg))
    fake.stop=lambda:command.__setitem__(0,Twist())
    def spin():
        clock[0]+=.05
        if moves and clock[0]>.45:angle[0]+=command[0].angular.z*.05
    def measure(prior,timeout,tracking):
        observations[0]+=1
        assert tracking and abs(angle[0])>=.04
        return SUPPORT_X,SUPPORT_Y,0.
    fake.spin=spin;fake.measure_rack_legs=measure
    fake.wait_dock_stopped=lambda:fake.odom_pose()
    if moves:
        MissionNode.dock_with_stopped_lidar(fake,(SUPPORT_X,SUPPORT_Y,-.08))
        assert fake.transition.call_args.args[0]=='RACK_DOCK_VERIFIED'
        assert .45<clock[0]<2.5
    else:
        with pytest.raises(MissionError,match='STEP_NO_PROGRESS'):
            MissionNode.dock_with_stopped_lidar(fake,(SUPPORT_X,SUPPORT_Y,-.08))
        assert observations[0]==0
    assert command[0].angular.z==0.


def test_stopped_dock_missing_measurement_cannot_move_or_lift():
    from jar_navigation.safety import SUPPORT_X,SUPPORT_Y
    fake=SimpleNamespace(p={'sim_mode':False},set_source=Mock(),transition=Mock(),cmd=Mock(),
        now=lambda:0.,odom_pose=lambda:(0.,0.,0.),
        wait_dock_stopped=lambda:(0.,0.,0.),
        measure_rack_legs=Mock(side_effect=MissionError('no stable three-scan consensus')))
    with pytest.raises(MissionError,match='no stable'):
        MissionNode.dock_with_stopped_lidar(fake,(SUPPORT_X,SUPPORT_Y,0.))
    fake.cmd.publish.assert_not_called()
    assert all(c.args[0]!='RACK_DOCK_VERIFIED' for c in fake.transition.call_args_list)


def test_authorized_near_dock_uses_measured_prior_and_reports_odometry():
    from jar_navigation.safety import SUPPORT_X,SUPPORT_Y
    fake=SimpleNamespace(p={'sim_mode':False,'rack_dock_use_odom_finish':True},
        set_source=Mock(),transition=Mock(),cmd=Mock(),now=lambda:0.,odom_pose=lambda:(0.,0.,0.),
        wait_dock_stopped=lambda:(0.,0.,0.),
        measure_rack_legs=Mock(side_effect=AssertionError('unnecessary resampling')))
    MissionNode.dock_with_stopped_lidar(fake,(SUPPORT_X+.003,SUPPORT_Y+.001,.01))
    assert fake.transition.call_args.args[0]=='RACK_DOCK_ODOM_VERIFIED'
    fake.measure_rack_legs.assert_not_called()
    fake.cmd.publish.assert_not_called()


@pytest.mark.parametrize('end_visible',[True,False])
def test_real_profile_keeps_b_c_approaches_and_continues_through_end(tmp_path,end_visible):
    import yaml,math,json
    p=yaml.safe_load((SRC.parents[1]/'config/mission_real_20261124.yaml').read_text())['mission_control']['ros__parameters']
    p.update(report_path=str(tmp_path/'result.json'),lidar_mode='full',rack_a_view_left_m=0.)
    fake=SimpleNamespace(p=p,initialize=Mock(),delivered=[],events=[],state='READY',loaded=False,
        game_start=0.,now=lambda:1.,pose=lambda:(.26,1.06,math.pi/4),odom_pose=lambda:(0.,0.,0.),
        rack_positions=dict(zip(p['rack_names'],zip(p['rack_x'],p['rack_y'],p['rack_yaw']))),
        goto=Mock(),reposition=Mock(),align_rack_lidar=Mock(return_value=(.46,0.,0.)),
        publish_rack_map=Mock(),refresh_costmaps=Mock(),dock_with_live_lidar=Mock(),
        set_lift=Mock(),heartbeat=Mock(),navigate_drop=Mock(),verified_release_pose=lambda pose:pose,
        leave_released_rack=Mock(),drive=Mock(),restore_amcl=Mock(),end_gate=Mock(),goal_handle=None,stop=Mock(),get_logger=Mock())
    fake.wait_dock_stopped=Mock()
    fake.drop_localization_quality=Mock(return_value={'ok':True})
    fake.settled_release_pose=lambda pose:MissionNode.settled_release_pose(fake,pose)
    def transition(state,**details):fake.state=state;fake.events.append(dict(state=state,**details))
    fake.transition=transition
    def confirm(code,prefix,*args):
        if code=='END' and not end_visible:raise QrNotObserved('END missing')
        transition('QR_CONFIRMED',code=prefix or code)
    fake.confirm_qr_with_search=confirm
    assert MissionNode.run(fake)==end_visible
    assert fake.delivered==['A','B','C','D']
    fake.goto.assert_any_call(1.52,.68,math.pi,'rack B')
    fake.reposition.assert_any_call(1.50,.65,math.pi,position_tolerance=.015)
    assert fake.reposition.call_count==1
    assert not any(e['state']=='START_DEPARTURE' for e in fake.events)
    assert fake.goto.call_args_list[0].args[:2]==pytest.approx((1.13,1.12))
    assert fake.goto.call_args_list[0].args[2]==pytest.approx(math.atan2(.35,.75))
    assert fake.goto.call_args_list[0].args[-1]=='rack A QR view'
    fake.goto.assert_any_call(2.50,.31,math.pi,'rack C QR view')
    assert fake.goto.call_args.args==(*p['end_view_pose'],'final END view')
    assert fake.leave_released_rack.call_count==4
    assert fake.wait_dock_stopped.call_count==4
    assert [c.args[0] for c in fake.set_lift.call_args_list]==[5,180]*4
    if end_visible:
        assert fake.events[-2:]==[{'state':'QR_CONFIRMED','code':'END'},{'state':'DONE','delivered':['A','B','C','D']}]
    else:
        assert fake.events[-1]['state']=='FAILED' and fake.events[-1]['reason']=='END missing'
    assert json.loads((tmp_path/'result.json').read_text())['success']==end_visible
    fake.drive.assert_not_called()


@pytest.mark.parametrize('moves',[True,False])
def test_single_departure_restores_only_the_released_rack(moves):
    clock=[0.];snapshots=[]
    drop=(2.4,.65,3.14)
    fake=SimpleNamespace(p={'exit_distance':.34,'sim_mode':False},rack_positions={'A':(2.78,.57,3.14),'D':drop},
        transition=Mock(),set_source=Mock(),stop=Mock(),cmd=Mock(),now=lambda:clock[0],
        odom_pose=lambda:(clock[0]*.03 if moves else 0.,0.,0.))
    fake.publish_rack_map=lambda:snapshots.append(dict(fake.rack_positions))
    fake.spin=lambda:clock.__setitem__(0,clock[0]+.1)
    if moves:MissionNode.leave_released_rack(fake,'D',drop)
    else:
        with pytest.raises(MissionError,match='no progress'):
            MissionNode.leave_released_rack(fake,'D',drop)
    assert snapshots[0]=={'A':(2.78,.57,3.14)}
    assert snapshots[-1]['D']==drop
    fake.stop.assert_called_once()


def test_rack_small_overshoot_commands_bounded_correction_before_lift():
    from jar_navigation.safety import SUPPORT_X,SUPPORT_Y
    clock=[0.];step=[0]
    fake=SimpleNamespace(p={'sim_mode':False},set_source=Mock(),stop=Mock(),transition=Mock(),
        cmd=Mock(),odom_pose=lambda:(0.,0.,0.),now=lambda:clock[0],scan=None,
        motion_status='ready',motion_status_at=0.)
    def spin():
        step[0]+=1;clock[0]=step[0]*.1
        fake.scan=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0,nanosec=step[0]*100_000_000)))
    fake.spin=spin
    samples=iter([(SUPPORT_X-.012,SUPPORT_Y+.012,0.)]+[(SUPPORT_X,SUPPORT_Y,0.)]*3)
    fake.rack_pose_in_base=lambda *a,**kw:next(samples)
    MissionNode.dock_with_live_lidar(fake,(SUPPORT_X-.012,SUPPORT_Y+.012,0.))
    command=fake.cmd.publish.call_args.args[0]
    assert -.035<=command.linear.x<0 and 0<command.linear.y<=.025
    assert step[0]==4


def test_staged_unloading_rechecks_walls_between_bounded_corrections():
    wall_samples=iter([(1.,(.107,0.,0.),.002),(2.,(.107,0.,0.),.002),
                      (3.,(.029,0.,0.),.002),(4.,(.004,0.,0.),.002),
                      (5.,(.004,0.,0.),.002)])
    fake=SimpleNamespace(p={'online_drop_stage_in_aisle':True,'allow_lateral_motion':True,
                           'start_pose':(0.,0.,0.),'online_drop_field_width_m':2.},
                         drop_field_start=(0.,0.,0.),stop=Mock(),now=lambda:0.,pose=lambda:(1.,0.,0.),
                         sample_online_drop_walls=lambda *args:next(wall_samples),reposition=Mock(),transition=Mock())
    MissionNode.verify_online_wall_drop(fake,0,(0.,0.,0.))
    assert [call.kwargs['step_m'] for call in fake.transition.call_args_list[:-1]]==pytest.approx([.08,.029])
    assert fake.reposition.call_count==2
    assert fake.transition.call_args.args[0]=='DROP_LOCALIZATION'


def test_physical_evaluator_accounts_for_rotated_rack_corners():
    import math
    p=Pose();p.position.x=1.;p.position.y=1.;p.orientation.z=math.sin(math.pi/4);p.orientation.w=math.cos(math.pi/4)
    c=corners(p,.1,.2)
    assert max(x for x,y in c)==pytest.approx(1.2)
    assert max(y for x,y in c)==pytest.approx(1.1)


def test_shadowed_rendered_rack_decodes_after_local_thresholding():
    frame=cv2.imread(str(Path(__file__).parent/'fixtures/shadowed_rack_d.png'))
    result=QrScannerNode.decode(None,frame)
    assert result and result[0]=='RACKD_R983'


def test_end_decoder_is_disabled_until_final_gate_opens():
    frame=cv2.imread(str(SRC/'jar_gazebo/qr_codes/END.png'))
    fake=SimpleNamespace(allow_end=False)
    assert QrScannerNode.decode(fake,frame) is None
    fake.allow_end=True
    assert QrScannerNode.decode(fake,frame)[0]=='END'


def test_requested_qr_is_selected_among_other_visible_racks():
    frame=np.hstack([cv2.imread(str(SRC/'jar_gazebo/qr_codes'/f'{name}.png'))
                     for name in ('RACKC_K8Y3','RACKD_R983')])
    for expected in ('RACKC_', 'RACKD_R983'):
        scanner=SimpleNamespace(expected_code=expected)
        assert QrScannerNode.decode(scanner,frame)[0].startswith(expected)
    assert QrScannerNode.decode(SimpleNamespace(expected_code='RACKA_'),frame) is None


def test_live_docking_tries_two_new_views_and_still_requires_qr():
    confirm=Mock(side_effect=QrNotObserved())
    fake=SimpleNamespace(p={'lidar_mode':'full','qr_search_timeout_s':1.,'rack_docking_source':'lidar',
                            'rack_lidar_closed_loop':True},confirm_qr=confirm,rotate=Mock(),transition=Mock(),
                         reposition_rack_view=Mock(),align_rack_lidar=Mock())
    fake.confirm_qr_with_search=MissionNode.confirm_qr_with_search.__get__(fake)
    with pytest.raises(MissionError,match='bounded visual search'):
        MissionNode.align_rack(fake,'RACKC_K8Y3','RACKC_',0.)
    assert fake.reposition_rack_view.call_args_list == [
        call('RACKC_',0.,closer=False), call('RACKC_',0.,closer=True)]
    fake.align_rack_lidar.assert_not_called()


def test_nearer_rack_view_stays_outside_the_docking_approach():
    fake=SimpleNamespace(align_rack_lidar=Mock(return_value=(.51,.05,0.)),
                         pose=lambda:(1.,1.,0.),transition=Mock(),reposition=Mock())
    MissionNode.reposition_rack_view(fake,'RACKA_',0.,closer=True)
    assert fake.reposition.call_args.args == pytest.approx((1.08,1.05,0.))
    assert fake.transition.call_args.kwargs['standoff_m'] == pytest.approx(.43)


def test_shadowed_c_still_gets_threshold_retry_when_raw_frame_has_end():
    frame = cv2.imread(str(Path(__file__).parent/'fixtures/shadowed_rack_c_with_end.jpg'))
    scanner = SimpleNamespace(expected_code='RACKC_K8Y3', allow_end=False)
    assert QrScannerNode.decode(scanner, frame)[0] == 'RACKC_K8Y3'


def test_front_lateral_is_limited_and_map_checked_and_can_be_disabled():
    cmd=Twist();cmd.linear.y=.2
    scan=LaserScan();scan.ranges=[float('inf')]*120
    fake=SimpleNamespace(clock_value=9.,now=lambda:10.,commands={'dock':(cmd,10.)},source='dock',
        estop=False,manual=False,scan_at=10.,odom_at=10.,scan=scan,mode='front120',loaded=False,
        lx=.105,ly=0.,la=0.,pub=Mock(),status=Mock(),
        get_parameter=lambda _:SimpleNamespace(value=True),rotation_map_status=Mock(return_value='ready'))
    Supervisor.tick(fake)
    assert fake.pub.publish.call_args.args[0].linear.y==pytest.approx(.12)
    fake.rotation_map_status.assert_called_once()
    fake.rotation_map_status.return_value='rotation_map_obstacle'
    Supervisor.tick(fake)
    assert fake.pub.publish.call_args.args[0].linear.y==0.
    fake.get_parameter=lambda _:SimpleNamespace(value=False)
    Supervisor.tick(fake)
    assert fake.pub.publish.call_args.args[0].linear.y==0.
    assert fake.status.publish.call_args.args[0].data=='lateral_disabled'


@pytest.mark.parametrize('vx,vy,wz',[(-.05,0.,0.),(0.,.05,0.),(0.,0.,.4)])
def test_native_scan_self_shadows_do_not_bypass_autonomous_map_check(vx,vy,wz):
    import math
    cmd=Twist();cmd.linear.x=vx;cmd.linear.y=vy;cmd.angular.z=wz
    scan=LaserScan();scan.ranges=[float('inf')]*120
    scan.angle_min=-math.pi;scan.angle_increment=2*math.pi/119
    fake=SimpleNamespace(clock_value=9.,now=lambda:10.,commands={'dock':(cmd,10.)},source='dock',
        estop=False,manual=False,scan_at=10.,odom_at=10.,scan=scan,mode='full',loaded=False,
        lx=.105,ly=0.,la=0.,pub=Mock(),status=Mock(),
        get_parameter=lambda _:SimpleNamespace(value=True),rotation_map_status=Mock(return_value='rotation_map_obstacle'))
    Supervisor.tick(fake)
    fake.rotation_map_status.assert_called_once()
    out=fake.pub.publish.call_args.args[0]
    assert out.linear.x==out.linear.y==out.angular.z==0.


def test_real_lift_command_ack_does_not_replace_endpoint_feedback():
    import time
    def check(predicate,timeout,label):
        if not predicate():raise MissionError(label)
    fake=SimpleNamespace(stop=Mock(),lifter=Mock(),lift=90,lift_at=time.monotonic(),
        verified_lift=False,verified_lift_at=time.monotonic(),wait=check,
        p={'require_lift_feedback':True,'sim_mode':False,'require_verified_lift':True})
    with pytest.raises(MissionError,match='Verified lift endpoint'):
        MissionNode.set_lift(fake,90)


def test_auto_mapping_forward_motion_requires_a_fresh_swept_map():
    cmd=Twist();cmd.linear.x=.1
    scan=LaserScan();scan.angle_min=-3.14;scan.angle_increment=.02
    scan.range_min=.02;scan.range_max=12.;scan.ranges=[float('inf')]*315
    fake=SimpleNamespace(clock_value=9.,now=lambda:10.,commands={'mapping':(cmd,10.)},source='mapping',
        estop=False,manual=False,scan_at=10.,odom_at=10.,scan=scan,mode='full',loaded=False,
        lx=.105,ly=0.,la=0.,pub=Mock(),status=Mock(),
        get_parameter=lambda _:SimpleNamespace(value=True),rotation_map_status=Mock(return_value='rotation_map_unavailable'))
    Supervisor.tick(fake)
    fake.rotation_map_status.assert_called_once()
    assert fake.pub.publish.call_args.args[0].linear.x==0.
    fake.rotation_map_status.return_value='ready'
    Supervisor.tick(fake)
    assert fake.pub.publish.call_args.args[0].linear.x==.1


@pytest.mark.parametrize('lifter_down_angle', [0, 200])
def test_auto_mapping_health_rejects_stale_feedback_and_external_takeover(lifter_down_angle):
    import time
    from jar_navigation.auto_mapper import AutoMapper
    t=time.monotonic()
    fake=SimpleNamespace(owner_lost=False,loaded=False,lift=lifter_down_angle,lift_at=t,map_at=t,
        lifter_down_angle=lifter_down_angle,
        scan=SimpleNamespace(range_min=.02,range_max=12.,ranges=[1.]*360),
        scan_at=t,odom_at=t,status_at=t,scan_stamp=10.,odom_stamp=10.,now=lambda:10.,
        status='ready',started=t,cfg={'total_timeout':100.})
    AutoMapper.healthy(fake)
    fake.owner_lost=True
    with pytest.raises(RuntimeError,match='ownership'):AutoMapper.healthy(fake)
    fake.owner_lost=False;fake.scan_stamp=8.
    with pytest.raises(RuntimeError,match='Stale sensor'):AutoMapper.healthy(fake)
    fake.scan_stamp=10.;fake.lift_at=t-2.
    with pytest.raises(RuntimeError,match='lift-down'):AutoMapper.healthy(fake)


@pytest.mark.parametrize('accepted',[True,False])
def test_localization_restore_failure_cannot_start_next_delivery(accepted):
    future=SimpleNamespace(done=lambda:True,result=lambda:SimpleNamespace(results=[SimpleNamespace(successful=accepted)]))
    fake=SimpleNamespace(amcl_saved=['original thresholds'],
        amcl_parameters=SimpleNamespace(set_parameters=lambda _:future),wait=lambda *args:None,
        reseed_localization=Mock(),publish_rack_map=Mock())
    if accepted:
        MissionNode.restore_amcl(fake)
        assert fake.amcl_saved is None
    else:
        with pytest.raises(MissionError,match='restoration failed'):MissionNode.restore_amcl(fake)
        assert fake.amcl_saved is not None
    fake.reseed_localization.assert_called_once()
    assert fake.publish_rack_map.call_count==int(accepted)


def test_collision_map_updates_but_localization_map_is_deferred_during_hold():
    from nav_msgs.msg import OccupancyGrid
    from builtin_interfaces.msg import Time
    wall=OccupancyGrid();wall.info.width=100;wall.info.height=100;wall.info.resolution=.02
    wall.data=[0]*10000
    fake=SimpleNamespace(wall_map=wall,rack_positions={'A':(1.,1.,0.)},
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:Time())),
        rack_grid=Mock(),known_grid=Mock(),localization_grid=Mock(),amcl_saved=['held'],
        p={'rack_leg_x':.057,'rack_leg_y':.153,'rack_leg_radius':.008})
    MissionNode.publish_rack_map(fake)
    fake.rack_grid.publish.assert_called_once()
    fake.localization_grid.publish.assert_not_called()
    fake.amcl_saved=None
    MissionNode.publish_rack_map(fake)
    fake.localization_grid.publish.assert_called_once()


@pytest.mark.parametrize('eventual_success',[True,False])
def test_navigation_retries_transient_map_failure_at_most_twice(eventual_success):
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time
    calls=[]
    def send(goal):
        calls.append(goal)
        status=GoalStatus.STATUS_SUCCEEDED if eventual_success and len(calls)==2 else GoalStatus.STATUS_ABORTED
        result=SimpleNamespace(done=lambda:True,result=lambda:SimpleNamespace(status=status))
        handle=SimpleNamespace(accepted=True,get_result_async=lambda:result)
        return SimpleNamespace(done=lambda:True,result=lambda:handle)
    fake=SimpleNamespace(p={'map_frame':'map','behavior_tree':'tree.xml','nav_timeout_s':40.},
        transition=Mock(),set_source=Mock(),get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:Time())),
        nav=SimpleNamespace(send_goal_async=send),wait=lambda *args:None,stop=Mock(),
        refresh_costmaps=Mock(),rotate=Mock(),pose=lambda:(1.,1.,0.))
    fake.navigate_goal=lambda *args:MissionNode.navigate_goal(fake,*args)
    if eventual_success:MissionNode.goto(fake,1.,1.,0.,'END QR view')
    else:
        with pytest.raises(MissionError,match='Nav2 failed'):MissionNode.goto(fake,1.,1.,0.,'END QR view')
    assert len(calls)==(2 if eventual_success else 3)
    assert fake.refresh_costmaps.call_count==(1 if eventual_success else 2)
    assert all(goal.pose.header.frame_id=='map' for goal in calls)


@pytest.mark.parametrize('quality,recoveries,visits',[
    ([True,True],0,1), ([False,True],1,1), ([True,False,True],1,2)])
def test_direct_drop_only_detours_when_localization_is_uncertain(quality,recoveries,visits):
    fake=SimpleNamespace(p={'direct_drop_navigation':True,'lidar_mode':'full','drop_position_tolerance_m':.03},
        drop_localization_quality=Mock(side_effect=[dict(ok=q,reason='test') for q in quality]),
        recover_drop_localization=Mock(),goto=Mock(),transition=Mock(),pose=lambda:(2.72,.55,3.14159))
    MissionNode.navigate_drop(fake,0,(2.72,.55,3.14159))
    assert fake.recover_drop_localization.call_count==recoveries
    assert fake.goto.call_count==visits
    assert all(c.args[-1]=='drop slot 0' for c in fake.goto.call_args_list)


@pytest.mark.parametrize('stage',[[],[2.04,.58]])
def test_region_drop_turns_in_aisle_before_approach(stage):
    import math
    drop=(2.8293,.5716,-math.pi)
    fake=SimpleNamespace(p={'release_in_region':True,'drop_stage_xy':stage},
        goto=Mock(),approach_region_drop=Mock(),drop_localization_quality=Mock(return_value={'ok':True}))
    MissionNode.navigate_drop(fake,0,drop)
    expected=stage or [drop[0]-.35,drop[1]]
    args=fake.goto.call_args.args
    assert args[:2]==pytest.approx(expected)
    assert args[2:]==(drop[2],'unloading approach 0')
    fake.goto.assert_called_once()
    fake.approach_region_drop.assert_called_once_with(drop)
    assert fake.drop_localization_quality.call_count==2


@pytest.mark.parametrize('unsafe',['heading','too_far','stale','blocked'])
def test_region_approach_requires_aligned_clear_fresh_corridor(unsafe):
    import math
    from nav_msgs.msg import OccupancyGrid
    wall=OccupancyGrid();wall.info.width=200;wall.info.height=120;wall.info.resolution=.02
    wall.data=[0]*(200*120);wall.header.stamp.sec=10
    x=2.48 if unsafe!='too_far' else 1.9
    yaw=math.pi if unsafe!='heading' else 0.
    if unsafe=='stale':wall.header.stamp.sec=7
    if unsafe=='blocked':wall.data=[100]*(200*120)
    fake=SimpleNamespace(pose=lambda:(x,.57,yaw),known_map=wall,now=lambda:10.,
        reposition=Mock(),transition=Mock())
    drop=(2.83,.57,math.pi)
    with pytest.raises(MissionError):MissionNode.approach_region_drop(fake,drop)
    fake.reposition.assert_not_called()


def test_start_stand_is_in_planning_and_supervision_maps_only():
    import copy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.time import Time
    wall=OccupancyGrid();wall.info.width=wall.info.height=100;wall.info.resolution=.02
    wall.data=[0]*10000
    fake=SimpleNamespace(wall_map=wall,rack_positions={},
        get_clock=lambda:SimpleNamespace(now=lambda:Time()),
        rack_grid=Mock(),known_grid=Mock(),localization_grid=Mock(),amcl_saved=None,
        p={'rack_leg_x':.075,'rack_leg_y':.18,'rack_leg_radius':.016,
           'start_obstacle_circle':[.60,1.40,.12]})
    planning=[]
    fake.rack_grid.publish.side_effect=lambda grid:planning.append(copy.deepcopy(grid))
    MissionNode.publish_rack_map(fake)
    index=70*100+30
    assert planning[0].data[index]==100
    assert fake.known_grid.publish.call_args.args[0].data[index]==100
    assert fake.localization_grid.publish.call_args.args[0].data[index]==0
    assert wall.data[index]==0


def test_failed_release_confidence_recovery_is_bounded():
    fake=SimpleNamespace(p={'direct_drop_navigation':True,'lidar_mode':'full','drop_position_tolerance_m':.03},
        drop_localization_quality=Mock(side_effect=[dict(ok=q,reason='test') for q in [True,False,False]]),
        recover_drop_localization=Mock(),goto=Mock(),transition=Mock())
    with pytest.raises(MissionError,match='degraded after recovery'):
        MissionNode.navigate_drop(fake,0,(2.72,.55,3.14159))
    fake.recover_drop_localization.assert_called_once()


def test_unconfigured_wall_cannot_be_used_as_recovery_reference():
    fake=SimpleNamespace(p={'use_drop_wall_localization':False},goto=Mock())
    with pytest.raises(MissionError,match='fallback is disabled'):
        MissionNode.recover_drop_localization(fake,dict(ok=False,reason='uncertain_amcl'))
    fake.goto.assert_not_called()


def test_amcl_refresh_cannot_shift_release_pose_without_rechecking():
    fake=SimpleNamespace(p={'direct_drop_navigation':True,'lidar_mode':'full','drop_position_tolerance_m':.03},
        drop_localization_quality=Mock(return_value=dict(ok=True,reason='ready')),
        goto=Mock(),transition=Mock(),pose=lambda:(2.66,.55,3.14159))
    with pytest.raises(MissionError,match='pose shifted'):
        MissionNode.navigate_drop(fake,0,(2.72,.55,3.14159))


def test_invalid_covariance_does_not_authorize_driving_to_wall():
    fake=SimpleNamespace(p={'use_drop_wall_localization':True},goto=Mock())
    with pytest.raises(MissionError,match='Invalid localization'):
        MissionNode.recover_drop_localization(fake,dict(ok=False,reason='invalid_covariance'))
    fake.goto.assert_not_called()


def test_stationary_amcl_refresh_waits_for_a_new_estimate_without_wall_detour():
    from std_srvs.srv import Empty
    c=[0.]*36;c[0]=c[7]=.0001;c[35]=.001
    future=SimpleNamespace(done=lambda:True)
    fake=SimpleNamespace(p={'drop_max_amcl_age_s':1.,'drop_max_xy_sigma_m':.03,'drop_max_yaw_sigma_rad':.08},
        pose=Mock(),scan=object(),scan_at=10.,now=lambda:10.,amcl_stamp=8.,amcl_at=0.,
        covariance=c,transition=Mock(),amcl_update=Mock())
    fake.amcl_update.service_is_ready.return_value=True
    fake.amcl_update.call_async.return_value=future
    def wait(predicate,timeout,label):
        import time
        fake.amcl_at=time.monotonic()+.1;fake.amcl_stamp=10.
        assert predicate()
    fake.wait=wait
    assert MissionNode.drop_localization_quality(fake)['ok']
    assert isinstance(fake.amcl_update.call_async.call_args.args[0],Empty.Request)


def test_missing_laser_does_not_authorize_drop_or_wall_detour():
    fake=SimpleNamespace(pose=Mock(),scan=None)
    with pytest.raises(MissionError,match='Fresh laser'):
        MissionNode.drop_localization_quality(fake)


@pytest.mark.parametrize('converged',[True,False])
def test_wall_recovery_rechecks_confidence_before_resuming(converged):
    fake=SimpleNamespace(p={'use_drop_wall_localization':True,'end_view_pose':[2.5,1.,0.]},
        goto=Mock(),transition=Mock(),prepare_drop_localization=Mock(),
        drop_localization_quality=Mock(return_value=dict(ok=converged)))
    if converged:
        MissionNode.recover_drop_localization(fake,dict(ok=False,reason='uncertain_amcl'))
    else:
        with pytest.raises(MissionError,match='remains uncertain'):
            MissionNode.recover_drop_localization(fake,dict(ok=False,reason='uncertain_amcl'))
    fake.goto.assert_called_once_with(2.5,1.,0.,'wall localization recovery')
    fake.prepare_drop_localization.assert_called_once()
    fake.drop_localization_quality.assert_called_once()

@pytest.mark.parametrize('x,y,yaw,accepted',[
    (.042848375,.00010579114,0.,True),
    (0.,0.,0.,False),
    (.042848375,.025,0.,False),
    (.042848375,.00010579114,.12,False),
    (.042848375,.00010579114,3.141592653589793,True),
    (.042848375,.00010579114,3.261592653589793,False),
    (.042848375,.00010579114,1.5707963267948966,False),
])
def test_attachment_checks_step_bearing_center(x,y,yaw,accepted):
    import math
    from jar_gazebo.sim_rack_manager import SimRackManager
    robot=Pose();robot.orientation.w=1.
    rack=Pose();rack.position.x=x;rack.position.y=y
    rack.orientation.z=math.sin(yaw/2);rack.orientation.w=math.cos(yaw/2)
    publisher=Mock()
    fake=SimpleNamespace(robot=robot,poses={'rack_a':rack},lift=.0822,requested=None,
        attach={'rack_a':publisher},get_logger=lambda:Mock())
    SimRackManager.attach_cmd(fake,SimpleNamespace(data='rack_a'))
    assert publisher.publish.called==accepted

def test_slow_simulation_keeps_sensor_freshness_in_simulated_time():
    from jar_mission_control.mission_node import odom_stale,feedback_time,wall_scale
    from nav_msgs.msg import Odometry
    odom=Odometry();odom.header.stamp.sec=10
    fake=SimpleNamespace(p={'sim_mode':True,'sim_wall_timeout_scale':500.},odom=odom,odom_at=-1e6,now=lambda:10.2)
    assert not odom_stale(fake)
    assert feedback_time(fake)==10.2
    assert wall_scale(fake.p)==500.
    fake.now=lambda:10.6
    assert odom_stale(fake)
    fake.now=lambda:9.9
    assert odom_stale(fake)
    fake.p['sim_mode']=False
    assert odom_stale(fake)
    assert wall_scale(fake.p)==1.


def test_slow_simulation_does_not_extend_simulated_action_deadline(monkeypatch):
    import jar_mission_control.mission_node as module
    monkeypatch.setattr(module.time,'monotonic',lambda:0.)
    times=iter([0.,1.1])
    fake=SimpleNamespace(p={'sim_mode':True,'sim_wall_timeout_scale':500.},now=lambda:next(times),spin=Mock())
    with pytest.raises(MissionError,match='test timeout'):
        MissionNode.wait(fake,lambda:False,1.,'test')
    fake.spin.assert_not_called()


@pytest.mark.parametrize('offset,accepted',[(.07,True),(.09,False)])
def test_region_drop_position_tolerance(offset,accepted):
    fake=SimpleNamespace(p={'direct_drop_navigation':True,'lidar_mode':'full','drop_position_tolerance_m':.08},
        drop_localization_quality=Mock(return_value=dict(ok=True,reason='ready')),
        goto=Mock(),transition=Mock(),pose=lambda:(2.64-offset,.55,3.14159))
    if accepted:MissionNode.navigate_drop(fake,0,(2.64,.55,3.14159))
    else:
        with pytest.raises(MissionError,match='pose shifted'):
            MissionNode.navigate_drop(fake,0,(2.64,.55,3.14159))


@pytest.mark.parametrize('base_x,accepted',[(2.64,True),(2.26,False),(3.00,False)])
def test_release_requires_entire_rack_inside_destination(base_x,accepted):
    import math
    fake=SimpleNamespace(p={'drop_region':[2.2,2.99,.3,1.7],
        'rack_leg_x':.075,'rack_leg_y':.18,'rack_leg_radius':.016},
        pose=lambda:(base_x,.55,math.pi))
    if accepted:
        actual=MissionNode.verified_release_pose(fake,(2.6,.55,math.pi))
        assert actual[0]==pytest.approx(base_x-.042848375)
    else:
        with pytest.raises(MissionError,match='outside destination'):
            MissionNode.verified_release_pose(fake,(2.6,.55,math.pi))


def test_slow_rotation_can_progress_beyond_ten_seconds():
    t=[0.]
    fake=SimpleNamespace(p={},set_source=Mock(),now=lambda:t[0],
        spin=lambda:t.__setitem__(0,t[0]+1.),odom_pose=lambda:(0.,0.,min(1.,t[0]*.04)),
        cmd=SimpleNamespace(publish=Mock()),stop=Mock(),motion_status='ready')
    MissionNode.rotate_odom(fake,1.)
    assert t[0]>10.
    fake.stop.assert_called_once()


def test_stalled_rotation_stops_without_reporting_success():
    t=[0.]
    fake=SimpleNamespace(p={},set_source=Mock(),now=lambda:t[0],
        spin=lambda:t.__setitem__(0,t[0]+1.),odom_pose=lambda:(0.,0.,0.),
        cmd=SimpleNamespace(publish=Mock()),stop=Mock(),motion_status='obstacle')
    with pytest.raises(MissionError,match='no progress'):
        MissionNode.rotate_odom(fake,1.)
    fake.stop.assert_called_once()


@pytest.mark.parametrize('error,accepted',[(.06,True),(.16,False)])
def test_aborted_rack_navigation_uses_measured_approach_tolerance(error,accepted):
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time
    result=SimpleNamespace(done=lambda:True,result=lambda:SimpleNamespace(status=GoalStatus.STATUS_ABORTED))
    handle=SimpleNamespace(accepted=True,get_result_async=lambda:result)
    fake=SimpleNamespace(p={'map_frame':'map','behavior_tree':'tree.xml','nav_timeout_s':40.},
        transition=Mock(),set_source=Mock(),get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:Time())),
        nav=SimpleNamespace(send_goal_async=lambda _:SimpleNamespace(done=lambda:True,result=lambda:handle)),
        wait=lambda *args:None,stop=Mock(),refresh_costmaps=Mock(),rotate=Mock(),pose=lambda:(1.+error,1.,0.))
    if accepted:
        MissionNode.navigate_goal(fake,1.,1.,0.,'rack A')
        fake.rotate.assert_called_once_with(0.)
    else:
        with pytest.raises(MissionError,match='Nav2 failed'):
            MissionNode.navigate_goal(fake,1.,1.,0.,'rack A')


def test_rack_aligns_heading_outside_before_lateral_or_forward_motion():
    from jar_navigation.safety import SUPPORT_X,SUPPORT_Y
    clock=[0.];step=[0]
    fake=SimpleNamespace(p={'sim_mode':False},set_source=Mock(),stop=Mock(),transition=Mock(),
        cmd=Mock(),odom_pose=lambda:(0.,0.,0.),now=lambda:clock[0],scan=None,
        motion_status='ready',motion_status_at=0.)
    def spin():
        step[0]+=1;clock[0]=step[0]*.1
        fake.scan=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0,nanosec=step[0]*100_000_000)))
    fake.spin=spin
    samples=iter([(.36,.05,.09)]*3+[(SUPPORT_X,SUPPORT_Y,0.)]*4)
    fake.rack_pose_in_base=lambda *args,**kwargs:next(samples)
    MissionNode.dock_with_live_lidar(fake,(.36,.05,.09))
    for call in fake.cmd.publish.call_args_list[:3]:
        cmd=call.args[0]
        assert cmd.linear.x==0 and cmd.linear.y==0 and 0<cmd.angular.z<=.25


@pytest.mark.parametrize('source',['nav','dock'])
@pytest.mark.parametrize('map_status',['ready','rotation_map_obstacle','rotation_map_unavailable'])
def test_known_obstacles_mode_requires_map_for_forward_motion(source,map_status):
    cmd=Twist();cmd.linear.x=.1
    scan=LaserScan();scan.ranges=[.05]*120;scan.range_min=.01;scan.range_max=10.
    fake=SimpleNamespace(clock_value=9.,now=lambda:10.,commands={source:(cmd,10.)},source=source,
        estop=False,manual=False,scan_at=10.,odom_at=10.,scan=scan,mode='full',loaded=False,
        lx=.105,ly=0.,la=0.,pub=Mock(),status=Mock(),known_obstacles_only=True,
        get_parameter=lambda _:SimpleNamespace(value=False),rotation_map_status=Mock(return_value=map_status))
    Supervisor.tick(fake)
    fake.rotation_map_status.assert_called_once()
    assert fake.pub.publish.call_args.args[0].linear.x==(.1 if map_status=='ready' else 0.)
    fake.estop=True
    Supervisor.tick(fake)
    assert fake.pub.publish.call_args.args[0].linear.x==0.
    assert fake.status.publish.call_args.args[0].data=='emergency_stop'
    fake.estop=False;fake.scan_at=9.
    Supervisor.tick(fake)
    assert fake.pub.publish.call_args.args[0].linear.x==0.
    assert fake.status.publish.call_args.args[0].data=='sensor_timeout'

@pytest.mark.parametrize('known_value,expected', [(0,'ready'),(100,'rotation_map_obstacle'),(-1,'rotation_map_obstacle')])
def test_known_map_excludes_scan_costmap_but_preserves_known_obstacles(known_value,expected):
    from nav_msgs.msg import OccupancyGrid
    from geometry_msgs.msg import TransformStamped
    g=OccupancyGrid();g.header.frame_id='map';g.info.width=g.info.height=100;g.info.resolution=.02
    g.info.origin.position.x=g.info.origin.position.y=-1.;g.info.origin.orientation.w=1.
    g.data=[known_value]*10000
    fused=OccupancyGrid();fused.data=[100]*10000
    tf=TransformStamped();tf.transform.rotation.w=1.
    fake=SimpleNamespace(source='dock',known_obstacles_only=True,grid=fused,grid_at=10.,
        known_grid=g,known_grid_at=10.,now=lambda:10.,loaded=False,
        buffer=SimpleNamespace(lookup_transform=lambda *args:tf))
    cmd=Twist();cmd.linear.x=.05
    assert Supervisor.rotation_map_status(fake,cmd)==expected
    fake.known_grid_at=7.
    assert Supervisor.rotation_map_status(fake,cmd)=='rotation_map_unavailable'


def test_exit_rack_tracks_map_correction_without_changing_odom_anchor():
    from nav_msgs.msg import OccupancyGrid
    from rclpy.time import Time
    wall=OccupancyGrid();wall.info.width=wall.info.height=100;wall.info.resolution=.02
    wall.data=[0]*10000
    fake=SimpleNamespace(wall_map=wall,mission_aligned=True,
        get_clock=lambda:SimpleNamespace(now=lambda:Time()),
        exiting_rack='A',exiting_rack_odom=(.04,0.,0.),
        rack_positions={'A':(1.04,1.,0.)},pose=lambda:(1.,1.,0.),odom_pose=lambda:(0.,0.,0.),
        p={'rack_leg_x':.075,'rack_leg_y':.18,'rack_leg_radius':.016,'online_slam':False},
        rack_grid=Mock(),known_grid=Mock(),localization_grid=Mock(),amcl_saved=True)
    MissionNode.publish_rack_map(fake)
    assert fake.rack_positions['A']==pytest.approx((1.04,1.,0.))
    fake.pose=lambda:(1.,1.02,0.)
    MissionNode.publish_rack_map(fake)
    assert fake.rack_positions['A']==pytest.approx((1.04,1.02,0.))
    assert fake.exiting_rack_odom==(.04,0.,0.)


@pytest.mark.parametrize('label',['rack A QR view','rack B QR view','END QR view'])
@pytest.mark.parametrize('succeeded,error,accepted',[(False,.01,False),(False,.147,False),(True,.147,False),(True,.04,True)])
def test_qr_view_requires_nav_success_and_precise_arrival(label,succeeded,error,accepted):
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time
    result=SimpleNamespace(done=lambda:True,result=lambda:SimpleNamespace(status=
        GoalStatus.STATUS_SUCCEEDED if succeeded else GoalStatus.STATUS_ABORTED))
    handle=SimpleNamespace(accepted=True,get_result_async=lambda:result)
    send=Mock(return_value=SimpleNamespace(done=lambda:True,result=lambda:handle))
    fake=SimpleNamespace(p={'map_frame':'map','behavior_tree':'tree.xml','nav_timeout_s':40.,'allow_lateral_motion':True},
        transition=Mock(),set_source=Mock(),get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:Time())),
        nav=SimpleNamespace(send_goal_async=send),wait=lambda *a:None,stop=Mock(),
        refresh_costmaps=Mock(),recover_navigation_right=Mock(),rotate=Mock(),pose=lambda:(1.+error,1.,0.))
    if accepted:
        MissionNode.navigate_goal(fake,1.,1.,0.,label)
        assert send.call_count==1
        fake.recover_navigation_right.assert_not_called()
    else:
        with pytest.raises(MissionError):MissionNode.navigate_goal(fake,1.,1.,0.,label)
        assert send.call_count==3
        assert fake.recover_navigation_right.call_count==2
    assert not any(c.args[0]=='NAV_APPROACH_REACHED' for c in fake.transition.call_args_list)


@pytest.mark.parametrize('loaded,limit',[(True,.7),(False,1.6)])
@pytest.mark.parametrize('direction',[-1.,1.])
def test_faster_rotation_brakes_and_settles_with_firmware_acceleration(loaded,limit,direction):
    import math
    t=[0.];angle=[0.];speed=[0.];target=[0.];commands=[]
    def publish(cmd):
        target[0]=cmd.angular.z;commands.append(target[0])
    def spin():
        t[0]+=.025
        speed[0]+=max(-1.5*.025,min(1.5*.025,target[0]-speed[0]))
        angle[0]+=speed[0]*.025
        assert t[0]<20., 'rotation did not settle'
    fake=SimpleNamespace(p={},loaded=loaded,now=lambda:t[0],set_source=Mock(),spin=spin,
        odom_pose=lambda:(0.,0.,angle[0]),cmd=SimpleNamespace(publish=publish),
        stop=Mock(),motion_status='ready')
    MissionNode.rotate_odom(fake,direction*math.pi)
    assert max(abs(v) for v in commands)==pytest.approx(limit)
    assert abs(angle[0]-direction*math.pi)<.012
    assert abs(speed[0])<.01
    assert commands[-1]==0.
    fake.stop.assert_called_once()


@pytest.mark.parametrize('lateral',[-.07,.07])
def test_region_approach_keeps_acceptable_lateral_offset_and_stops(lateral):
    import math
    from nav_msgs.msg import OccupancyGrid
    wall=OccupancyGrid();wall.info.width=200;wall.info.height=120;wall.info.resolution=.02
    wall.data=[0]*(200*120);wall.header.stamp.sec=10
    t=[10.];x=[2.48];commands=[]
    def publish(cmd):
        commands.append(cmd)
        x[0]-=cmd.linear.x*.05
    fake=SimpleNamespace(p={'drop_position_tolerance_m':.08},
        pose=lambda:(x[0],.57+lateral,math.pi),known_map=wall,now=lambda:t[0],
        spin=lambda:t.__setitem__(0,t[0]+.05),transition=Mock(),set_source=Mock(),
        remaining_drop_lanes_clear=Mock(return_value=True),stop=Mock(),wait_dock_stopped=Mock(),
        cmd=SimpleNamespace(publish=publish),motion_status='ready')
    MissionNode.approach_region_drop(fake,(2.83,.57,math.pi))
    assert commands and all(abs(cmd.linear.y)<1e-10 and cmd.angular.z==0 for cmd in commands)
    assert abs(x[0]-2.83)<=.02
    fake.wait_dock_stopped.assert_called_once()


@pytest.mark.parametrize('depth,lateral,clear,accepted',[
    (.01,.07,True,True),(.01,-.07,True,True),(.04,0.,True,False),
    (.0,.09,True,False),(.0,.07,False,False)])
def test_region_release_accepts_offsets_only_with_wall_depth_and_future_clearance(depth,lateral,clear,accepted):
    import math
    from jar_navigation.safety import base_for_rack
    planned=(2.72,.7,math.pi)
    fake=SimpleNamespace(p={'release_in_region':True,'drop_region':[2.2,2.99,.3,1.7],
        'rack_leg_x':.075,'rack_leg_y':.18,'rack_leg_radius':.016,'drop_position_tolerance_m':.08},
        pose=lambda:base_for_rack(planned[0]-depth,planned[1]+lateral,math.pi),
        remaining_drop_lanes_clear=Mock(return_value=clear))
    if accepted:
        assert MissionNode.verified_release_pose(fake,planned)==pytest.approx((planned[0]-depth,planned[1]+lateral,math.pi))
    else:
        with pytest.raises(MissionError):MissionNode.verified_release_pose(fake,planned)


def test_remaining_drop_lane_checks_loaded_width_and_current_slot():
    import math
    fake=SimpleNamespace(p={'drop_x':[2.7,2.7],'drop_y':[.55,1.0],
        'drop_yaw':[math.pi,math.pi],'exit_distance':.34},delivered=[])
    assert MissionNode.remaining_drop_lanes_clear(fake,(2.7,.55,math.pi))
    assert not MissionNode.remaining_drop_lanes_clear(fake,(2.7,.63,math.pi))
    fake.delivered=['A']
    assert MissionNode.remaining_drop_lanes_clear(fake,(2.7,.63,math.pi))
