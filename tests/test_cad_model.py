"""Cross-check CAD interfaces that caused mapping and lift failures."""
import ast
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import pytest
import yaml

ROOT=Path(__file__).resolve().parents[1]
PKG=ROOT/'ros2_ws/src/jar_gazebo'


def test_wheel_contact_uses_narrow_roller_patch_and_calibrated_kinematics():
    model=ET.parse(PKG/'models/jar_robot/model.sdf').getroot().find('model')
    drive=next(p for p in model.findall('plugin') if 'mecanum-drive' in p.get('filename',''))
    centers=[]
    for name in ('front_left','front_right','rear_left','rear_right'):
        wheel=model.find("link[@name='%s_wheel']"%name)
        pose=list(map(float,wheel.findtext('pose').split()))
        contact=wheel.find('collision/geometry/cylinder')
        assert contact is not None
        assert float(contact.findtext('length'))<=.002
        assert float(contact.findtext('radius'))==pytest.approx(.0325)
        assert wheel.find('visual/geometry/mesh') is not None
        centers.append(pose[:2])
    assert float(drive.findtext('wheelbase'))==pytest.approx(max(x for x,y in centers)-min(x for x,y in centers))
    # Effective separation uses the inner edge of the 1 mm contact patches.
    assert float(drive.findtext('wheel_separation'))==pytest.approx(max(y for x,y in centers)-min(y for x,y in centers)-.001)


def test_cad_sensor_poses_match_tf_and_mapping_mount():
    model=ET.parse(PKG/'models/jar_robot/model.sdf').getroot().find('model')
    source=ast.parse((PKG/'launch/sim_field.launch.py').read_text())
    mounts={}
    for node in ast.walk(source):
        if not isinstance(node,ast.Call):continue
        args={k.arg:k.value for k in node.keywords}
        name=args.get('name')
        if isinstance(name,ast.Constant) and name.value in ('tf_base_laser','tf_base_camera'):
            vals=ast.literal_eval(args['arguments'])
            mounts[name.value[len('tf_base_'):]]={vals[i][2:]:vals[i+1] for i in range(0,len(vals),2)}
    for name in ('laser','camera'):
        pose=list(map(float,model.findtext("link[@name='%s']/pose"%name).split()))
        for i,key in enumerate(('x','y','z','roll','pitch','yaw')):
            assert float(mounts[name][key])==pytest.approx(pose[i])
    cfg=yaml.safe_load((ROOT/'ros2_ws/src/jar_navigation/config/auto_mapping.yaml').read_text())
    for key in ('x','y','z','yaw'):
        assert cfg['laser_'+key]==pytest.approx(float(mounts['laser'][key]))
    mission=yaml.safe_load((PKG/'config/mission_params_sim.yaml').read_text())['mission_control']['ros__parameters']
    assert mission['camera_x']==pytest.approx(float(mounts['camera']['x']))
    assert mission['camera_y']==pytest.approx(float(mounts['camera']['y']))


def test_all_driven_cad_parts_have_bridge_controller_and_mesh():
    model=ET.parse(PKG/'models/jar_robot/model.sdf').getroot().find('model')
    parts=json.loads((PKG/'models/jar_robot/cad_kinematics.json').read_text())
    bridge=yaml.safe_load((PKG/'config/bridge.yaml').read_text())
    topics={x['gz_topic_name'] for x in bridge}
    joints={p.findtext('joint_name'):p.findtext('topic') for p in model.findall('plugin') if 'joint-position-controller' in p.get('filename','')}
    for part in parts:
        for axis in ('x','z','r'):
            joint='cad_%02d_%s_joint'%(part['index'],axis)
            assert model.find("joint[@name='%s']"%joint) is not None
            assert joints[joint] in topics
        assert model.find("link[@name='cad_%02d_r']/visual/geometry/mesh"%part['index']) is not None
    for mesh in model.findall('.//mesh/uri'):
        relative=mesh.text[len('model://jar_robot/'):] 
        assert (PKG/'models/jar_robot'/relative).is_file()

