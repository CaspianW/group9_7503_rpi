"""Deployment handoff rejects stale/simulated bundles and preserves site inputs."""
import hashlib
import json
from pathlib import Path
import sys
import yaml
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from configure_pi import configure
from robot_session import load_config, checked_bundle, hardware_inputs, bringup_command


@pytest.fixture
def cfg(tmp_path):
    return load_config(configure(tmp_path/'site', '/dev/esp32', '/dev/ms200'))


def test_redeployment_preserves_measured_files_and_updates_devices(tmp_path):
    path = configure(tmp_path, '/dev/old', '/dev/lidar')
    data = yaml.safe_load(path.read_text())
    data.update(site_reviewed=True, odom_params='/measured/odom.yaml')
    path.write_text(yaml.safe_dump(data))
    mission = tmp_path/'mission.yaml'
    mission.write_text('measured custom contents')
    configure(tmp_path, '/dev/new', '/dev/lidar')
    current = yaml.safe_load(path.read_text())
    assert current['site_reviewed'] is True
    assert current['odom_params'] == '/measured/odom.yaml'
    assert current['serial_dev'] == '/dev/new'
    assert mission.read_text() == 'measured custom contents'


def test_commands_share_mount_and_odometry(cfg):
    cfg['odom_params'] = '/measured/odom.yaml'
    command = bringup_command(cfg, Path('/map/game.self_filter.yaml'))
    assert 'odom_params_file:=/measured/odom.yaml' in command
    assert 'self_filter_required:=true' in command
    mount = yaml.safe_load(Path(cfg['mapping']).read_text())
    assert all(key+':='+str(mount[key]) in command for key in ('laser_x','laser_y','laser_z','laser_yaw'))
    calibration = bringup_command(cfg)
    assert 'camera:=false' in calibration and 'self_filter_mode:=geometry' in calibration


@pytest.fixture
def bundle(tmp_path, cfg):
    out = tmp_path/'bundle'
    out.mkdir()
    mount = yaml.safe_load(Path(cfg['mapping']).read_text())
    profile = dict(version=1, frame_id='laser', samples=40, heading_bins=18,
        translation_span=.2, masks=[], laser_mount=[mount['laser_'+k] for k in ('x','y','z','yaw')])
    (out/'game.self_filter.yaml').write_text(yaml.safe_dump(profile))
    (out/'game.yaml').write_text('image: game.pgm\n')
    (out/'game.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    (out/'field.yaml').write_bytes(Path(cfg['field']).read_bytes())
    mission = yaml.safe_load(Path(cfg['mission']).read_text())['mission_control']['ros__parameters']
    (out/'frames.yaml').write_text(yaml.safe_dump(dict(start_pose=mission['start_pose'])))
    files = {p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in out.iterdir()}
    (out/'mapping_report.json').write_text(json.dumps(dict(success=True, mode='pi', files=files)))
    (out/'hardware_inputs.json').write_text(json.dumps(hardware_inputs(cfg)))
    return out


def test_matching_bundle_accepted_but_tampering_rejected(bundle, cfg):
    assert checked_bundle(bundle, cfg) == bundle
    with (bundle/'game.pgm').open('ab') as stream:
        stream.write(b'tampered')
    with pytest.raises(ValueError, match='hash mismatch'):
        checked_bundle(bundle, cfg)


def test_sim_map_and_changed_calibration_rejected(bundle, cfg):
    path = bundle/'mapping_report.json'
    report = json.loads(path.read_text()); report['mode'] = 'sim'
    path.write_text(json.dumps(report))
    with pytest.raises(ValueError, match='REAL Pi map'):
        checked_bundle(bundle, cfg)
    report['mode'] = 'pi'; path.write_text(json.dumps(report))
    cfg['odom_params'] = str(bundle/'new_odom.yaml')
    Path(cfg['odom_params']).write_text('new calibration')
    with pytest.raises(ValueError, match='configuration changed'):
        checked_bundle(bundle, cfg)


def test_wrong_start_pose_rejected(bundle, cfg):
    path = Path(cfg['mission']); data = yaml.safe_load(path.read_text())
    data['mission_control']['ros__parameters']['start_pose'][0] += .03
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='start_pose'):
        checked_bundle(bundle, cfg)


def test_old_lift_endpoint_rejected(cfg, tmp_path):
    path = Path(cfg['mission']); data = yaml.safe_load(path.read_text())
    data['mission_control']['ros__parameters']['lifter_down_angle'] = 250
    path.write_text(yaml.safe_dump(data))
    config = tmp_path/'bad.yaml'; config.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match='180'):
        load_config(config)


def test_python_mission_entry_delegates_without_loading_old_map(tmp_path,monkeypatch):
    import robot_session
    command=[]
    class Executed(Exception):pass
    def execute(*args):
        command.append(args)
        raise Executed()
    monkeypatch.setattr(robot_session.os,'execvpe',execute)
    config=tmp_path/'not-yet-read.yaml'
    monkeypatch.setattr(sys,'argv',['robot_session.py','--config',str(config),'mission','map:=/measured/map.yaml'])
    with pytest.raises(Executed):robot_session.main()
    assert command[0][0]=='bash'
    assert command[0][1]==['bash',str(robot_session.ROOT/'start_mission.sh'),'map:=/measured/map.yaml']
    assert command[0][2]['JAR_PI_CONFIG']==str(config)


@pytest.mark.skipif(sys.platform != 'linux', reason='Linux process groups and flock')
def test_session_lock_prevents_duplicate_start(cfg, tmp_path, monkeypatch):
    import fcntl
    import robot_session
    cfg['runs'] = str(tmp_path/'runs')
    Path(cfg['runs']).mkdir()
    with (Path(cfg['runs'])/'session.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        preflight = []
        monkeypatch.setattr(robot_session,'preflight',lambda *args:preflight.append(args))
        with pytest.raises(RuntimeError,match='already running'):
            robot_session.run(cfg,'check')
        assert not preflight


@pytest.mark.skipif(sys.platform != 'linux', reason='Linux process groups and flock')
@pytest.mark.parametrize('interrupt', [False, True])
def test_failed_live_gate_cleans_up_owned_processes(cfg, tmp_path, monkeypatch, interrupt):
    import os
    import robot_session
    cfg['runs'] = str(tmp_path/'runs')
    monkeypatch.setattr(robot_session,'preflight',lambda *args:None)
    monkeypatch.setattr(robot_session,'bringup_command',lambda *args:[sys.executable,'-c','import time; time.sleep(90)'])
    children = []
    original = robot_session.subprocess.Popen
    def launch(*args, **kwargs):
        child = original(*args, **kwargs); children.append(child); return child
    monkeypatch.setattr(robot_session.subprocess,'Popen',launch)
    def gate(*args, **kwargs):
        raise KeyboardInterrupt() if interrupt else RuntimeError('missing camera')
    monkeypatch.setattr(robot_session,'wait_live',gate)
    with pytest.raises(KeyboardInterrupt if interrupt else RuntimeError):
        robot_session.run(cfg,'calibrate')
    assert len(children)==1 and children[0].poll() is not None
    with pytest.raises(ProcessLookupError):
        os.kill(children[0].pid,0)
