"""Survey geometry, closed-loop route and measured-map export (no ROS needed)."""
import copy
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/jar_navigation'))
from jar_navigation.mapping_plan import SurveyPlan, align_frames, inverse, transform, sample_grid, survey_velocity

spec = importlib.util.spec_from_file_location('auto_map_script', ROOT/'scripts/auto_map.py')
script = importlib.util.module_from_spec(spec)
spec.loader.exec_module(script)


@pytest.fixture
def field():
    return yaml.safe_load((ROOT/'ros2_ws/src/jar_gazebo/config/field_config.yaml').read_text(encoding='utf-8'))


@pytest.fixture
def plan(field):
    return SurveyPlan(field)


def grid(plan, fill=-1):
    return dict(width=plan.width, height=plan.height, resolution=plan.resolution,
                origin=(0.,0.,0.), data=[fill]*(plan.width*plan.height))


def test_frame_anchor_handles_pi_odometry_origin_and_nonzero_heading():
    prior = (.26,1.06,math.pi/4)
    actual = (-.1,.02,-.2)
    frame = align_frames(prior, actual)
    assert transform(prior, frame) == pytest.approx(actual)
    p = (2.72,1.45,math.pi)
    assert transform(transform(p, frame), inverse(frame)) == pytest.approx(p)


def test_calibration_translates_over_15cm_and_has_full_rotation_clearance(plan):
    target = plan.calibration_point()
    assert math.dist(plan.start[:2], target) >= .20
    assert plan.line_free(plan.start[:2], target)
    assert plan.free(target)
    assert all(math.dist(target,(x,y)) > r+plan.radius for x,y,r in plan.boards)


def test_route_covers_all_field_quadrants_returns_home_and_avoids_start_pillar(plan):
    points = [plan.start[:2],plan.calibration_point()]+plan.waypoints+[plan.start[:2]]
    for a,b in zip(points,points[1:]):
        path = plan.path(a,b)
        assert all(plan.line_free(x,y) for x,y in zip(path,path[1:]))
    assert {(int(x>plan.sx/2),int(y>plan.sy/2)) for x,y in plan.waypoints} == {(0,0),(0,1),(1,0),(1,1)}
    # The configured START pillar blocks a segment crossing its centre.
    x,y,_ = plan.boards[0]
    assert not plan.valid(plan.cell((x,y)))
    assert not plan.line_free(plan.start[:2],(x,y))


def test_measured_obstacle_overrides_prior_and_replans(plan):
    measured = grid(plan)
    i,j = plan.cell((1.5,1.0))
    measured['data'][j*plan.width+i] = 100
    plan.update(measured)
    assert not plan.free((1.5,1.0))
    path = plan.path((1.,1.),(2.,1.))
    assert len(path)>2
    assert all(plan.line_free(a,b) for a,b in zip(path,path[1:]))


def test_subcell_obstacle_and_corner_grazing_cannot_be_missed(plan):
    tiny=dict(width=1,height=1,resolution=.004,origin=(1.0,1.0,.3),data=[100])
    plan.update(tiny)
    assert not plan.free((1.,1.))
    plan.blocked={(1,1)}
    r=plan.resolution
    assert not plan.line_free((.5*r,1.499999*r),(1.5*r,2.499999*r))


def test_complete_barrier_fails_instead_of_skipping_survey(plan):
    measured = grid(plan)
    for j in range(plan.height):
        measured['data'][j*plan.width+plan.width//2] = 100
    plan.update(measured)
    with pytest.raises(ValueError,match='No collision-free'):
        plan.path((1.,1.),(2.,1.))


def test_coverage_uses_observations_only_not_prior_free_space(plan):
    unknown = grid(plan)
    cov = plan.coverage(unknown,(0.,0.,0.))
    assert cov['known_fraction']==cov['free_fraction']==0.
    occupied = grid(plan,100)
    cov = plan.coverage(occupied,(0.,0.,0.))
    assert cov['known_fraction']==1. and cov['free_fraction']==0.
    clear = grid(plan,0)
    cov = plan.coverage(clear,(0.,0.,0.))
    assert cov['known_fraction']==cov['free_fraction']==1.


def test_grid_sampling_honors_rotated_origin():
    data = dict(width=2,height=2,resolution=1.,origin=(3.,4.,math.pi/2),data=[0,100,-1,25])
    assert sample_grid(data,(2.5,5.5))==100
    assert sample_grid(data,(1.5,4.5))==-1
    assert sample_grid(data,(8.,8.))==-1


def test_map_export_retains_unknown_and_never_copies_prior_free(tmp_path,field,plan):
    measured = grid(plan)
    script.save_measured_map(tmp_path, measured, (0.,0.,0.), field)
    pixels = (tmp_path/'game.pgm').read_bytes().split(b'\n',3)[3]
    assert set(pixels)=={205}
    metadata=yaml.safe_load((tmp_path/'game.yaml').read_text())
    assert metadata['origin']==[-.2,-.2,0.] and metadata['mode']=='trinary'
    # Jazzy map_server must reload every 205-gray pixel as UNKNOWN, not FREE.
    probability=1.-205/255.
    assert metadata['free_thresh'] < probability < metadata['occupied_thresh']


def test_map_export_rotation_and_pgm_row_order(tmp_path,field):
    # One known occupied cell in a SLAM grid translated and rotated from prior.
    measured=dict(width=10,height=10,resolution=.1,origin=(0.,0.,0.),data=[-1]*100)
    frame=(.8,0.,math.pi/2)
    prior_point=(.25,.35)
    mapped=transform(prior_point,frame)
    i,j=int(mapped[0]/.1),int(mapped[1]/.1)
    measured['data'][j*10+i]=100
    script.save_measured_map(tmp_path,measured,frame,field)
    _,dims,_,pixels=(tmp_path/'game.pgm').read_bytes().split(b'\n',3)
    width,height=map(int,dims.split())
    x,y=int((prior_point[0]+.2)/.1),int((prior_point[1]+.2)/.1)
    assert pixels[(height-1-y)*width+x]==0
    assert 254 not in pixels


def test_empty_mapping_world_removes_racks_and_attachment_plugins_only(tmp_path):
    dest=tmp_path/'mapping.sdf'
    script.empty_world(ROOT/'ros2_ws/src/jar_gazebo/worlds/game_field.sdf',dest)
    root=ET.parse(dest).getroot()
    names=[e.findtext('name') for e in root.findall('.//include')]
    assert 'qr_start' in names and 'qr_end' in names
    assert not any((n or '').startswith('rack_') for n in names)
    robot=root.find('.//model[@name="jar_robot"]')
    assert robot is not None and robot.find('link[@name="base_link"]') is not None
    assert not any('detachable-joint' in p.get('filename','') for p in robot.findall('plugin'))
    assert any('mecanum' in p.get('filename','') for p in robot.findall('plugin'))


@pytest.mark.parametrize('key,value',[('linear_speed',1.),('known_fraction',.1),('angular_speed',float('nan')),
                                     ('extra_views',1.5),('laser_yaw',float('nan'))])
def test_invalid_motion_and_acceptance_config_is_rejected(key,value):
    cfg=yaml.safe_load((ROOT/'ros2_ws/src/jar_navigation/config/auto_mapping.yaml').read_text())
    cfg[key]=value
    with pytest.raises(ValueError):script.validate_config(cfg)


def test_bad_start_pose_does_not_move_or_snap_to_a_different_pose(field):
    field=copy.deepcopy(field);field['robot_spawn']['x']=.05
    with pytest.raises(ValueError,match='Start pose'):
        SurveyPlan(field)


def test_plan_only_runs_without_ros_and_refuses_overwrite(tmp_path):
    out=tmp_path/'plan'
    cmd=[sys.executable,str(ROOT/'scripts/auto_map.py'),'--plan-only','--output',str(out)]
    assert subprocess.run(cmd,capture_output=True).returncode==0
    assert (out/'plan.svg').is_file() and (out/'plan.json').is_file()
    assert not (out/'game.yaml').exists()
    before=(out/'plan.json').read_bytes()
    assert subprocess.run(cmd,capture_output=True).returncode!=0
    assert (out/'plan.json').read_bytes()==before


def test_closed_loop_kinematic_survey_completes_every_leg_without_body_collision(plan):
    # Deterministic planar kinematics exercises actual path/controller logic.
    # This is NOT Gazebo, ROS/SLAM or physical hardware acceptance.
    p=plan.start
    waypoints=[plan.calibration_point()]+plan.waypoints+[plan.start[:2]]
    dt=.10
    for target in waypoints:
        for _ in range(1800):
            distance=math.dist(p[:2],target)
            if distance<=.025:break
            path=plan.path(p[:2],target)
            vx,vy,wz=survey_velocity(p,path[1],distance,.10,.30)
            c,s=math.cos(p[2]),math.sin(p[2])
            p=(p[0]+(c*vx-s*vy)*dt,p[1]+(s*vx+c*vy)*dt,p[2]+wz*dt)
            assert plan.free(p[:2])
            # Independent analytic circle check against the field/pillars.
            assert min(p[0],p[1],plan.sx-p[0],plan.sy-p[1])>plan.radius
            assert all(math.dist(p[:2],(x,y))>r+plan.radius for x,y,r in plan.boards)
        else:
            pytest.fail('Survey controller did not converge to '+str(target))
    assert math.dist(p[:2],plan.start[:2])<=.025


def test_start_connector_escapes_inflation_without_crossing_wall(plan):
    # Locate a wall-adjacent pose that is inside circular inflation but outside
    # the conservative rectangular footprint; validate it without relaxing A*.
    poses = [(.20+i*.005, 1., 0.) for i in range(20)]
    connections = []
    for pose in poses:
        if plan.free(pose[:2]):
            continue
        try:
            endpoint = plan.start_connector(pose)
        except ValueError:
            continue
        assert plan.free(endpoint)
        assert math.dist(pose[:2], endpoint) <= .25
        connections.append(endpoint)
    assert connections
    with pytest.raises(ValueError, match='footprint'):
        plan.start_connector((0., 1., 0.))


def test_observation_target_preserves_free_goal_and_rejects_distant_goal(plan):
    start = plan.start[:2]
    assert plan.observation_target(start, start, .4) == start
    selected = plan.observation_target(start, (0., 1.), .4)
    assert plan.free(selected)
    assert plan.path(start, selected)
    with pytest.raises(ValueError, match='No reachable observation'):
        plan.observation_target(start, (-10., 1.), .4)


def test_failed_return_snapshot_has_an_oriented_connection_without_reducing_margin():
    from jar_navigation.safety import grid_collision
    evidence=json.loads((ROOT/'tests/fixtures/return_obstacle_snapshot.json').read_text())
    cfg=evidence['config']; measured=evidence['grid']
    measured['data']=[0]*(measured['width']*measured['height'])
    for k in evidence['occupied']:measured['data'][k]=100
    plan=SurveyPlan(evidence['field'],cfg['resolution'],cfg['clearance'],cfg['waypoint_spacing'])
    plan.update(measured,evidence['prior_to_map'])
    assert not plan.free(plan.start[:2])
    assert grid_collision(plan.data,plan.width,plan.height,plan.resolution,(0.,0.),plan.start,0.,0.,0.)
    approach,target=plan.terminal_connector(plan.start,cfg['position_tolerance'])
    assert math.dist(target[:2],plan.start[:2]) <= .75*cfg['position_tolerance']
    assert target[2]==plan.start[2]
    assert plan.path(evidence['failure_pose'][:2],approach)
    assert plan.translation_clear((*approach,target[2]),target[:2])
    # Every measured occupied cell survives at its exact original centre.
    native=plan.safety_grid()
    for k in evidence['occupied']:
        p=transform(((k%measured['width']+.5)*measured['resolution'],
                     (k//measured['width']+.5)*measured['resolution']),measured['origin'])
        assert sample_grid(native,transform(p,inverse(evidence['prior_to_map'])))==100
    # A true obstacle at the requested goal cannot be bypassed by tolerances.
    local=transform(transform(plan.start,evidence['prior_to_map']),inverse(measured['origin']))
    i,j=(math.floor(v/measured['resolution']) for v in local[:2])
    measured['data'][j*measured['width']+i]=100
    plan.update(measured,evidence['prior_to_map'])
    with pytest.raises(ValueError,match='original goal tolerance'):
        plan.terminal_connector(plan.start,cfg['position_tolerance'])


def test_terminal_connection_never_moves_goal_outside_field(plan):
    with pytest.raises(ValueError,match='original goal tolerance'):
        plan.terminal_connector((0.,1.,0.),.025)
