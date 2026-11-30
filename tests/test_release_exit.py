import math
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/jar_navigation'))
from jar_navigation.safety import release_exit_clear,base_for_rack

END=[(2.2,1.65,.12)]
def test_old_diagonal_b_exit_hits_end_stand():
    assert not release_exit_clear((2.5445,1.4169,2.7777),.34,END,[])

def test_new_layout_has_clear_exits_as_racks_accumulate():
    delivered=[]
    for rack in [(2.6,.55,math.pi),(2.6,1.,math.pi),(2.3,1.3,math.pi),(2.3,.55,math.pi)]:
        assert release_exit_clear(base_for_rack(*rack),.34,END,delivered)
        delivered.append(rack)

def test_other_rack_in_exit_is_rejected():
    assert not release_exit_clear((2.6,1.,math.pi),.34,[],[(2.25,1.,0.)])


def test_recorded_drop_lane_accepts_one_cm_margin_but_rejects_overlap():
    import json
    from jar_navigation.safety import SUPPORT_X,SUPPORT_Y
    f=json.loads((Path(__file__).parent/'fixtures/drop_lane_kDdXzM.json').read_text())
    p=f['parameters'];x,y,a=f['after_stop'];c,s=math.cos(a),math.sin(a)
    rack=(x+c*SUPPORT_X-s*SUPPORT_Y,y+s*SUPPORT_X+c*SUPPORT_Y,a)
    b=base_for_rack(p['drop_x'][1],p['drop_y'][1],p['drop_yaw'][1])
    assert not release_exit_clear(b,.35,[],[rack],loaded=True)
    assert release_exit_clear(b,.35,[],[rack],loaded=True,margin=.01)
    overlapping=(rack[0],rack[1]+.04,rack[2])
    assert not release_exit_clear(b,.35,[],[overlapping],loaded=True,margin=.01)
    assert not release_exit_clear(b,.35,[],[overlapping],loaded=True,margin=0.)


def test_b_reverse_side_staging_clears_c():
    import yaml
    cfg=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/mission_real_20261124.yaml').read_text())['mission_control']['ros__parameters']
    i=cfg['rack_names'].index('B');yaw=cfg['rack_yaw'][i]
    assert yaw==math.pi
    c_rack=(cfg['rack_x'][2],cfg['rack_y'][2],cfg['rack_yaw'][2])
    for distance,offset in [(cfg['rack_qr_view_distance_m'],cfg['rack_qr_view_left_m'][i]),(cfg['dock_distance'],cfg['rack_dock_view_left_m'][i])]:
        x=cfg['rack_x'][i]-distance*math.cos(yaw)-offset*math.sin(yaw)
        y=cfg['rack_y'][i]-distance*math.sin(yaw)+offset*math.cos(yaw)
        assert x>cfg['rack_x'][i]
        assert release_exit_clear((x,y,yaw),0.,[],[c_rack])
    assert not release_exit_clear((1.64,.61,math.pi),0.,[],[c_rack])
