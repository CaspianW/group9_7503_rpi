import math
from pathlib import Path
import sys
import pytest
import yaml

SRC=Path(__file__).resolve().parents[1]/'ros2_ws/src'
sys.path.insert(0,str(SRC/'jar_navigation'))
from jar_navigation.self_filter import SelfReturnLearner,apply_profile,validate_profile
from jar_navigation.safety import front_wall_pose


def trained_profile():
    learner=SelfReturnLearner()
    # Four support directions remain fixed in the sensor frame; a nearby
    # external object changes range with pose and cannot form a stable mask.
    for step in range(60):
        ranges=[float('inf')]*360
        for beam,distance in ((82,.103),(278,.103),(155,.245),(205,.245)):
            ranges[beam]=distance+.0002*math.sin(step)
        ranges[100]=.04+.002*step
        learner.observe(ranges,0.,math.pi/180,(.004*step,0.,step*math.pi/12))
    return learner.profile()


def test_mapping_learns_four_supports_and_replays_only_near_range_gates():
    profile=trained_profile()
    masks=validate_profile(profile,(.105,0.,.1567,0.))
    assert set(masks)=={82,278,155,205}
    ranges=[float('inf')]*360
    ranges[82]=.103;ranges[278]=.60;ranges[100]=.12
    filtered=apply_profile(ranges,0.,math.pi/180,masks)
    assert math.isnan(filtered[82])
    assert filtered[278]==.60 and filtered[100]==.12
    assert math.isinf(filtered[0])


def test_stationary_or_rotation_only_samples_cannot_certify_a_self_mask():
    learner=SelfReturnLearner()
    for i in range(100):learner.observe([.1]*360,0.,math.pi/180,(0.,0.,0.))
    with pytest.raises(ValueError):learner.profile()
    for i in range(100):learner.observe([.1]*360,0.,math.pi/180,(0.,0.,i*.2))
    with pytest.raises(ValueError):learner.profile()


def test_saved_profile_roundtrip_and_mount_mismatch():
    profile=yaml.safe_load(yaml.safe_dump(trained_profile()))
    assert validate_profile(profile,(.105,0.,.1567,0.))
    with pytest.raises(ValueError,match='mounting'):
        validate_profile(profile,(.115,0.,.1567,0.))


@pytest.mark.parametrize('key,value',[('translation_span',float('nan')),('masks',[None]),('laser_mount',None),('heading_bins','24')])
def test_corrupt_saved_profile_is_rejected(key,value):
    profile=trained_profile();profile[key]=value
    with pytest.raises(ValueError):validate_profile(profile,(.105,0.,.1567,0.))


def test_wall_distance_and_heading_do_not_require_a_qr_code():
    yaw=.12;normal_distance=.52
    points=[(normal_distance/math.cos(yaw)+math.tan(yaw)*y,y) for y in [i*.01 for i in range(-35,36)]]
    measured_yaw,distance=front_wall_pose(points)
    assert measured_yaw==pytest.approx(yaw,abs=1e-6)
    assert distance==pytest.approx(normal_distance,abs=1e-6)


def test_start_board_faces_southwest_from_upper_right():
    cfg=yaml.safe_load((SRC/'jar_gazebo/config/field_config.yaml').read_text())
    board=cfg['boards']['start'];robot=cfg['robot_spawn']
    assert board['x']>robot['x'] and board['y']>robot['y']
    zone=cfg['zones']['start']
    assert (board['x'],board['y']) == (zone['x_max'],zone['y_max'])
    assert zone['x_min'] < robot['x'] < zone['x_max']
    assert zone['y_min'] < robot['y'] < zone['y_max']
    heading=math.atan2(robot['y']-board['y'],robot['x']-board['x'])
    assert abs(heading-board['yaw'])<.01


def test_end_board_faces_southwest_from_upper_left_corner():
    cfg=yaml.safe_load((SRC/'jar_gazebo/config/field_config.yaml').read_text())
    board=cfg['boards']['end'];zone=cfg['zones']['destination']
    assert (board['x'],board['y']) == (zone['x_min'],zone['y_max'])
    assert board['face'] == '+x'
    assert board['yaw'] == pytest.approx(-3*math.pi/4)
    x,y,yaw=cfg['mission']['end_view_pose']
    assert yaw == pytest.approx(math.atan2(board['y']-y,board['x']-x))
    assert board['yaw'] == pytest.approx(math.atan2(y-board['y'],x-board['x']))


def test_empty_sensor_cannot_certify_self_filter():
    learner = SelfReturnLearner()
    for i in range(60):
        assert not learner.observe([float('inf')]*360, 0., math.pi/180,
                                   (.004*i, 0., i*math.pi/12))
    with pytest.raises(ValueError):
        learner.profile()
