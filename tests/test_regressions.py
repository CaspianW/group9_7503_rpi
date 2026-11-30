"""Regression tests for defects that previously produced false success."""
import ast
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import yaml
import pytest

ROOT=Path(__file__).resolve().parents[1]
SRC=ROOT/'ros2_ws/src'
sys.path.insert(0,str(SRC/'jar_navigation'))
from jar_navigation.safety import filter_ranges,swept_collision,grid_collision,rack_overlay,front_wall_heading


def test_occluded_rays_are_unknown_not_free():
    a=filter_ranges([1.]*361,-math.pi,math.pi/180,'front120')
    assert sum(math.isfinite(r) for r in a)==121
    assert math.isnan(a[0]) and a[180]==1.
    assert not any(math.isinf(r) for r in a)


def test_full_mode_preserves_obstacles():
    a=[.3,1.,float('inf'),float('nan')]
    b=filter_ranges(a,-math.pi,math.pi/2,'full')
    assert b[:3]==a[:3] and math.isnan(b[3])


def test_invalid_mode_rejected():
    with pytest.raises(ValueError): filter_ranges([],0,1,'rear')


def test_end_wall_heading_rejects_legs_and_requires_a_broad_wall():
    for yaw in (-.25,0.,.18):
        wall=[(.5+math.tan(yaw)*y+.001*math.sin(i),y) for i in range(81) for y in [(i-40)*.01]]
        outliers=[(.25,.1+i*.001) for i in range(15)]
        assert front_wall_heading(wall+outliers)==pytest.approx(yaw,abs=.003)
    with pytest.raises(ValueError):front_wall_heading([(.3,i*.002) for i in range(30)])
    with pytest.raises(ValueError):front_wall_heading([])


def test_loaded_self_mask_does_not_erase_distant_obstacle():
    assert math.isnan(filter_ranges([.15],math.pi/2,.01,'full',True)[0])
    assert filter_ranges([.4],math.pi/2,.01,'full',True)[0]==.4


def test_swept_body_detects_front_rear_side_and_rotating_load():
    assert swept_collision([(.22,0)],.25,0,0)
    assert swept_collision([(-.22,0)],-.25,0,0)
    assert swept_collision([(0,.2)],0,.25,0)
    assert swept_collision([(.18,-.1)],0,0,1.2,loaded=True)
    assert not swept_collision([(.6,.6)],.2,0,.5)


def test_loaded_hull_covers_rack_offset_without_inventing_box_corners():
    for sx in (-1,1):
        for sy in (-1,1):
            assert swept_collision([(sx*.1425,sy*.128)],0,0,0,True)
            assert swept_collision([(.042848375+sx*(.0735+.012),.00010579114+sy*(.183+.012))],0,0,0,True)
    assert not swept_collision([(-.1425,.201)],0,0,0,True)


def test_map_guard_rejects_occluded_obstacle_and_unknown_during_rotation():
    data=[0]*10000;pose=(1.,1.,0.)
    assert not grid_collision(data,100,100,.02,(0,0),pose,0,0,1.2,True)
    index=52*100+40 # Behind the robot, beyond the visible front sector.
    data[index]=100
    assert grid_collision(data,100,100,.02,(0,0),pose,0,0,1.2,True)
    data[index]=-1
    assert grid_collision(data,100,100,.02,(0,0),pose,0,0,1.2,True)


def test_world_walls_have_matching_collision_poses():
    t=ET.parse(SRC/'jar_gazebo/worlds/game_field.sdf')
    link=t.find("world/model[@name='walls']/link")
    for v in link.findall('visual'):
        c=link.find("collision[@name='"+v.attrib['name']+"_col']")
        assert c.findtext('pose')==v.findtext('pose')


def test_lift_geometry_and_rack_clearance():
    t=ET.parse(SRC/'jar_gazebo/models/jar_robot/model.sdf')
    m=t.getroot().find('model')
    p=m.find("link[@name='lift_platform']")
    collision=p.find("collision[@name='cad_platform']")
    rest=float(p.findtext('pose').split()[2])+float(collision.findtext('pose').split()[2])+float(collision.findtext('geometry/box/size').split()[2])/2
    stroke=float(m.findtext("joint[@name='lift_joint']/axis/limit/upper"))
    assert rest==pytest.approx(.14273,abs=.001)
    assert stroke==pytest.approx(.10006)
    rack=ET.parse(SRC/'jar_gazebo/models/rack_a/model.sdf')
    under=float(rack.findtext("model/link/collision[@name='plate_collision']/pose").split()[2])-.004
    assert under>rest and rest+stroke-under>.015
    assert m.find("link[@name='fork']") is None


def test_attachment_bridge_matches_harmonic_string_type():
    bridge=yaml.safe_load((SRC/'jar_gazebo/config/bridge.yaml').read_text())
    states=[b for b in bridge if b['ros_topic_name'].endswith('_attached')]
    assert len(states)==4
    assert all(b['gz_type_name']=='gz.msgs.StringMsg' and b['ros_type_name']=='std_msgs/msg/String' for b in states)


def test_qr_material_texture_basenames_are_unique():
    names=[]
    for model in ('qr_start','qr_end','rack_a','rack_b','rack_c','rack_d'):
        t=ET.parse(SRC/'jar_gazebo/models'/model/'model.sdf')
        texture=t.find('.//albedo_map').text
        names.append(texture.split('/')[-1])
        assert (SRC/'jar_gazebo/models'/model/names[-1]).exists()
    assert len(set(names))==6 # Ogre caches textures by resource basename.


def test_front120_allows_slow_lateral_but_not_reverse():
    cfg=yaml.safe_load((SRC/'jar_gazebo/config/nav2_front120.yaml').read_text())
    d=cfg['controller_server']['ros__parameters']['FollowPath']
    assert d['allow_reversing'] is False
    limits=cfg['velocity_smoother']['ros__parameters']
    assert limits['min_velocity'][0]==0
    assert limits['min_velocity'][1]==-.12 and limits['max_velocity'][1]==.12


def test_mecanum_friction_frame_preserves_gazebo_namespace():
    source=(SRC/'jar_gazebo/models/jar_robot/model.sdf').read_text()
    assert source.count('gz:expressed_in="base_link"')==4
    assert 'scissor' not in source.lower()


def test_drop_slots_fit_destination_without_overlap():
    p=yaml.safe_load((SRC/'jar_gazebo/config/mission_params_sim.yaml').read_text())['mission_control']['ros__parameters']
    for x,y in zip(p['drop_x'],p['drop_y']):
        assert 2.20+.147/2<=x<=2.99-.147/2
        assert .30+.366/2<=y<=1.70-.366/2
    points=list(zip(p['drop_x'],p['drop_y']))
    for i,(x,y) in enumerate(points):
        for a,b in points[i+1:]: assert abs(x-a)>.147 or abs(y-b)>.366


def test_regeneration_preserves_validated_viewpoint_and_drop_geometry():
    import importlib.util
    path=SRC/'jar_gazebo/jar_gazebo/generate_field.py'
    spec=importlib.util.spec_from_file_location('field_generator',path)
    generator=importlib.util.module_from_spec(spec);spec.loader.exec_module(generator)
    cfg=yaml.safe_load((SRC/'jar_gazebo/config/field_config.yaml').read_text())
    cfg['robot_spawn']=dict(reversed(list(cfg['robot_spawn'].items())))
    generated=yaml.safe_load(generator.render_mission_params(cfg))['mission_control']['ros__parameters']
    current=yaml.safe_load((SRC/'jar_gazebo/config/mission_params_sim.yaml').read_text())['mission_control']['ros__parameters']
    for key in ('start_pose','end_view_pose','drop_x','drop_y','drop_yaw','rack_codes','rack_x','rack_y'):
        assert generated[key]==current[key]


def test_inner_drop_guard_rejects_unsafe_turns_and_keeps_exit_corridor():
    p=yaml.safe_load((SRC/'jar_gazebo/config/mission_params_sim.yaml').read_text())['mission_control']['ros__parameters']
    racks=[(x,y,math.pi) for x,y in zip(p['drop_x'][:2],p['drop_y'][:2])]
    data=rack_overlay([0]*(172*120),172,120,.02,(-.2,-.2),racks)
    for x,y in zip(p['drop_x'][2:],p['drop_y'][2:]):
        from jar_navigation.safety import base_for_rack
        bx,by,_=base_for_rack(x,y,math.pi)
        assert not grid_collision(data,172,120,.02,(-.2,-.2),(bx,by,math.pi),0,0,0,True)
        assert any(grid_collision(data,172,120,.02,(-.2,-.2),(bx,by,i*math.pi/32),0,0,.9,True) for i in range(64))
        heading=math.copysign(math.pi/2,y-1.)
        for step in range(21):
            xx=2.62+(x-2.62)*step/20
            assert not grid_collision(data,172,120,.02,(-.2,-.2),(xx,1.,heading),0,math.copysign(.12,y-1.),0,True)
            yy=1.+(y-1.)*step/20
            assert not grid_collision(data,172,120,.02,(-.2,-.2),(x,yy,heading),.12,0,0,True)


def test_every_python_source_parses():
    for p in SRC.rglob('*.py'): ast.parse(p.read_text(encoding='utf-8'),filename=str(p))


def test_movable_rack_maps_follow_saved_map_origin_and_clear_after_pickup():
    base=[0]*10000;base[0]=100
    args=(100,100,.02,(-2.,-1.))
    filled=rack_overlay(base,*args,[(-1.,0.,0.)])
    legs=rack_overlay(base,*args,[(-1.,0.,0.)],legs_only=True)
    assert filled[50*100+50]==100 and legs[50*100+50]==0
    assert 0<legs.count(100)<filled.count(100)
    assert rack_overlay(base,*args,[],legs_only=True)==base
