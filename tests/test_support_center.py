"""Geometric regressions for the STEP bearing center and transported envelope."""
import math
import sys
from pathlib import Path
import xml.etree.ElementTree as ET
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/jar_navigation'))
from jar_navigation.safety import (SUPPORT_X,SUPPORT_Y,base_for_rack,swept_collision,DOCK_TOL_X,DOCK_TOL_Y)


def test_rack_target_inverts_bearing_transform_at_all_headings():
    for yaw in (0.,math.pi/2,math.pi,-1.3):
        x,y,a=base_for_rack(1.2,.8,yaw)
        assert x+math.cos(a)*SUPPORT_X-math.sin(a)*SUPPORT_Y==pytest.approx(1.2)
        assert y+math.sin(a)*SUPPORT_X+math.cos(a)*SUPPORT_Y==pytest.approx(.8)


def test_bearing_center_is_inside_step_platform_collision():
    model=Path(__file__).resolve().parents[1]/'ros2_ws/src/jar_gazebo/models/jar_robot/model.sdf'
    collision=ET.parse(model).find("model/link[@name='lift_platform']/collision")
    pose=list(map(float,collision.findtext('pose').split()))
    size=list(map(float,collision.findtext('geometry/box/size').split()))
    assert abs(SUPPORT_X-pose[0])<.0002
    assert abs(SUPPORT_Y-pose[1])<.0002
    assert size[0]/2-DOCK_TOL_X>.055
    assert size[1]/2-DOCK_TOL_Y>.037


def test_loaded_sweep_contains_rotated_offset_rack_corners():
    for a in (-math.radians(5),0,math.radians(5)):
        for dx in (-DOCK_TOL_X,DOCK_TOL_X):
            for dy in (-DOCK_TOL_Y,DOCK_TOL_Y):
                for x in (-.0735,.0735):
                    for y in (-.183,.183):
                        point=(SUPPORT_X+dx+x*math.cos(a)-y*math.sin(a),SUPPORT_Y+dy+x*math.sin(a)+y*math.cos(a))
                        assert swept_collision([point],0,0,0,True,margin=0)


def test_bearing_constants_match_reproducible_mesh_measurement():
    import json
    root=Path(__file__).resolve().parents[1]
    data=json.loads((root/'docs/validation/step_support_geometry.json').read_text())
    center=data['lowered']['area_centroid_m']
    assert SUPPORT_X==pytest.approx(center[0],abs=1e-8)
    assert SUPPORT_Y==pytest.approx(center[1],abs=1e-8)
    raised=data['raised']['area_centroid_m']
    assert math.hypot(raised[0]-center[0],raised[1]-center[1])<.001
