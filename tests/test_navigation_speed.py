"""Keep the navigation targets, prediction window and acceleration chain consistent."""
from pathlib import Path
import re
import yaml

ROOT=Path(__file__).resolve().parents[1]

def test_navigation_speed_chain_and_prediction_window():
    config=yaml.safe_load((ROOT/'ros2_ws/src/jar_navigation/config/nav2_omni.yaml').read_text())
    controller=config['controller_server']['ros__parameters']['FollowPath']
    smoother=config['velocity_smoother']['ros__parameters']
    firmware=(ROOT/'firmware/v8_s3/yahboom_robot_arduino/config.h').read_text()
    def value(name):return float(re.search(name+r' = ([0-9.]+)f',firmware).group(1))
    assert controller['vx_max']==controller['vy_max']==1.2
    assert controller['vx_min']==-1.2
    assert controller['wz_max']==.7
    assert smoother['max_velocity'][2]==1.6
    assert smoother['min_velocity'][2]==-1.6
    assert smoother['max_velocity'][:2]==[1.2,1.2]
    assert smoother['min_velocity'][:2]==[-1.2,-1.2]
    assert controller['wz_max']<=smoother['max_velocity'][2]
    for name in ('ax_max','ay_max'):
        assert controller[name]<=value('CHASSIS_MAX_ACCEL_XY_MPS2')
    assert smoother['max_accel'][:2]==[controller['ax_max'],controller['ay_max']]
    assert smoother['max_decel'][:2]==[controller['ax_min'],controller['ay_min']]
    local=config['local_costmap']['local_costmap']['ros__parameters']
    assert controller['time_steps']*controller['model_dt']*controller['vx_max'] < min(local['width'],local['height'])/2-.3

    assert controller['prune_distance']>=controller['time_steps']*controller['model_dt']*controller['vx_max']
    assert smoother['max_accel'][2]<=value('CHASSIS_MAX_ACCEL_WZ_RPS2')
