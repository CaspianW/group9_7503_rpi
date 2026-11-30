"""Replay the START stand and wall-turn failure from motion_trace_BlE7db."""
import json
import math
from pathlib import Path
import sys

import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'ros2_ws/src/jar_navigation'))
from jar_navigation.safety import base_for_rack,circle_overlay,grid_collision
from jar_navigation.safety import rack_overlay


def recorded_grid(key):
    fixture=json.loads((ROOT/'tests/fixtures/start_drop_BlE7db.json').read_text())[key]
    g=fixture['grid'];data=[0]*(g['width']*g['height'])
    for i in fixture['occupied']:data[i]=100
    for i in fixture['unknown']:data[i]=-1
    return fixture,data,(g['width'],g['height'],g['resolution'],g['origin'])


def test_start_stand_blocks_recorded_collision_but_keeps_southern_exit():
    fixture,data,args=recorded_grid('start')
    circle=yaml.safe_load((ROOT/'config/mission_real_20261124.yaml').read_text())['mission_control']['ros__parameters']['start_obstacle_circle']
    protected=circle_overlay(data,*args,circle)
    pose=fixture['collision_pose']
    assert not grid_collision(data,*args,pose,.04,-.02,.23,False)
    assert grid_collision(protected,*args,pose,.04,-.02,.23,False)
    # A continuous straight corridor to the original A QR viewpoint remains.
    for i in range(74):
        assert not grid_collision(protected,*args,(.40+i*.01,1.06,0.),.08,0.,0.,False)
    assert all(new>=old for new,old in zip(protected,data))


def test_loaded_turn_moves_from_wall_to_clear_aisle_then_preserves_drop():
    fixture,data,args=recorded_grid('drop_final')
    assert grid_collision(data,*args,fixture['pose'],0.,0.,.35,True)
    p=yaml.safe_load((ROOT/'config/mission_real_20261124.yaml').read_text())['mission_control']['ros__parameters']
    drop=base_for_rack(p['drop_x'][0],p['drop_y'][0],p['drop_yaw'][0])
    stage=(drop[0]+.35*math.cos(drop[2]),drop[1]+.35*math.sin(drop[2]),drop[2])
    for i in range(181):
        assert not grid_collision(data,*args,(*stage[:2],-math.pi+i*math.pi/90),0.,0.,.35,True)
    assert not grid_collision(data,*args,stage,-.35/.45,0.,0.,True)
    assert not grid_collision(data,*args,drop,p['exit_distance']/.45,0.,0.,False)


def test_circle_overlay_preserves_input_and_disabled_configuration():
    data=[0]*100;data[0]=100;data[-1]=-1
    assert circle_overlay(data,10,10,.1,(0.,0.),(.5,.5,0.))==data
    filled=circle_overlay(data,10,10,.1,(0.,0.),(.5,.5,.1))
    assert filled[55]==100 and data[55]==0
    assert filled[0]==100 and filled[-1]==-1


def test_all_four_surveyed_drop_corridors_keep_preceding_deliveries_clear():
    from PIL import Image
    p=yaml.safe_load((ROOT/'config/mission_real_20261124.yaml').read_text())['mission_control']['ros__parameters']
    image=Image.open(ROOT/'ros2_ws/src/jar_navigation/maps/course_prior.pgm')
    width,height=image.size;pixels=list(image.getdata())
    data=[100 if pixels[(height-1-j)*width+i]<100 else 0 for j in range(height) for i in range(width)]
    meta=yaml.safe_load((ROOT/'ros2_ws/src/jar_navigation/maps/course_prior.yaml').read_text())
    args=(width,height,meta['resolution'],meta['origin'][:2])
    racks=dict(zip(p['rack_names'],zip(p['rack_x'],p['rack_y'],p['rack_yaw'])))
    for i,name in enumerate(p['rack_names']):
        racks.pop(name)
        occupied=rack_overlay(data,*args,list(racks.values()))
        drop=base_for_rack(p['drop_x'][i],p['drop_y'][i],p['drop_yaw'][i])
        c,s=math.cos(drop[2]),math.sin(drop[2])
        stage=p['drop_stage_xy'][2*i:2*i+2]
        if not any(stage):stage=[drop[0]+.35*c,drop[1]+.35*s]
        for k in range(-90,91):
            assert not grid_collision(occupied,*args,(*stage,k*math.pi/90),0.,0.,.35,True),name
        dx,dy=drop[0]-stage[0],drop[1]-stage[1]
        assert not grid_collision(occupied,*args,(*stage,drop[2]),(c*dx+s*dy)/.45,(-s*dx+c*dy)/.45,0.,True),name
        assert not grid_collision(occupied,*args,drop,p['exit_distance']/.45,0.,0.,False),name
        racks[name]=(p['drop_x'][i],p['drop_y'][i],p['drop_yaw'][i])
