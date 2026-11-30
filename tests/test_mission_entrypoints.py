"""Run the real shell entrypoints with fake ROS processes; never open devices."""
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import sys
import time

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(
    sys.platform != 'linux' or not Path('/opt/ros/jazzy/setup.bash').exists(),
    reason='requires Linux/Jazzy shell environment, with mocked ROS commands')


@pytest.fixture
def session(tmp_path):
    repo = tmp_path/'repo with spaces'
    repo.mkdir()
    for name in ('start_mission.sh', 'prepare_online.sh', 'robot.sh'):
        shutil.copy2(ROOT/name, repo/name)
    (repo/'config').mkdir()
    shutil.copy2(ROOT/'config/mission_real_20261124.yaml', repo/'config/mission_real_20261124.yaml')
    home = tmp_path/'home'
    home.mkdir()
    site = tmp_path/'site'
    site.mkdir()
    (site/'mapping.yaml').write_text(yaml.safe_dump(dict(laser_x=.10819, laser_y=-.0049, laser_z=.094, laser_yaw=0.)))
    (site/'camera.yaml').write_text('camera: {}\n')
    runs = tmp_path/'configured runs'
    config = site/'pi.yaml'
    config.write_text(yaml.safe_dump(dict(serial_dev='/dev/null', lidar_dev='/dev/zero',
        mapping=str(site/'mapping.yaml'), camera=str(site/'camera.yaml'), runs=str(runs), odom_params='')))
    bin_dir = tmp_path/'bin'
    bin_dir.mkdir()
    # Prevent the legacy stale-process cleanup and DDS cleanup from touching the host.
    for name, code in (('pgrep', 1), ('rm', 0)):
        command = bin_dir/name
        command.write_text('#!/bin/sh\nexit '+str(code)+'\n')
        command.chmod(0o755)
    ros = bin_dir/'ros2'
    ros.write_text('''#!/usr/bin/python3
import json, os, signal, sys, time
from pathlib import Path
args = sys.argv[1:]
case = os.environ.get('FAKE_CASE', 'success')
root = Path(os.environ['FAKE_ROOT'])
kind = 'bag' if args[0] == 'bag' else ('bringup' if args[1] == 'jar_bringup' else 'mission')
(root/(kind+'.json')).write_text(json.dumps(dict(pid=os.getpid(), args=args)))
if kind == 'bringup': print('[qr_scanner_node] QR code decoded: RACKA_TEST', flush=True)
signal.signal(signal.SIGINT, signal.default_int_handler)
if case == 'stubborn' and kind != 'mission':
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    signal.signal(signal.SIGINT, signal.SIG_IGN)
if case == 'recorder_failed' and kind == 'bag':
    time.sleep(.15)
    sys.exit(2)
if case == 'bringup_exited' and kind == 'bringup':
    time.sleep(.15)
    sys.exit(0)
if kind == 'mission' and case not in ('hold', 'recorder_failed', 'bringup_exited'):
    time.sleep(.6)
    report = next(Path(a.split(':=',1)[1]) for a in args if a.startswith('report_path:='))
    result = dict(success=True, delivered=['A','B','C','D'], events=[dict(state='QR_CONFIRMED',code='END')])
    if case == 'missing_end': result['events'] = []
    if case == 'failed': result.update(success=False, reason='test mission failure')
    if case != 'no_report': report.write_text(json.dumps(result))
    print('FAKE_MISSION_EXIT', flush=True)
    sys.exit(0)
while True: time.sleep(.1)
''')
    ros.chmod(0o755)
    setup = repo/'ros2_ws/install/setup.bash'
    setup.parent.mkdir(parents=True)
    setup.write_text('export PATH='+shlex.quote(str(bin_dir))+':"$PATH"\n')
    env = dict(os.environ, HOME=str(home), JAR_PI_CONFIG=str(config), FAKE_ROOT=str(tmp_path))
    for key in ('JAR_MISSION_CONFIG','JAR_DRIVERS_WORKSPACE','JAR_CAMERA_WORKSPACE'):
        env.pop(key, None)
    children = []
    def start(entry='start_mission.sh', args=(), case='success'):
        process = subprocess.Popen(['bash', str(repo/entry), *args], env=dict(env, FAKE_CASE=case),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        children.append(process)
        return process
    yield dict(root=tmp_path, repo=repo, config=config, runs=runs, start=start)
    for process in children:
        if process.poll() is None:
            process.terminate()
            try: process.communicate(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.communicate(timeout=3)
    for name in ('bringup','mission','bag'):
        marker = tmp_path/(name+'.json')
        if marker.exists():
            try: os.killpg(json.loads(marker.read_text())['pid'], signal.SIGKILL)
            except ProcessLookupError: pass


def finish(process):
    output, _ = process.communicate(timeout=12)
    return process.returncode, output


def wait_started(session):
    deadline = time.monotonic()+5
    while time.monotonic() < deadline:
        if all((session['root']/(name+'.json')).exists() for name in ('bringup','mission','bag')):
            return
        time.sleep(.02)
    pytest.fail('mock ROS processes did not start')


@pytest.mark.parametrize('entry,args', [('start_mission.sh',()), ('robot.sh',('mission',))])
def test_direct_entries_use_same_profile_and_configured_runs(session, entry, args):
    code, output = finish(session['start'](entry, args))
    assert code == 0, output
    assert '另一终端' not in output
    assert '[扫码成功] RACKA_TEST' in output
    traces = list(session['runs'].glob('motion_trace_*'))
    assert len(traces) == 1
    assert json.loads((traces[0]/'mission_result.json').read_text())['success'] is True
    assert 'FAKE_MISSION_EXIT' in (traces[0]/'mission.log').read_text()
    command = json.loads((session['root']/'mission.json').read_text())['args']
    assert 'wait_for_start_command:=false' in command
    profile = Path(next(a.split(':=',1)[1] for a in command if a.startswith('mission_params:=')))
    assert profile.read_bytes() == (session['repo']/'config/mission_real_20261124.yaml').read_bytes()


def test_prepare_waits_and_uses_overridden_profile_for_hardware(session):
    profile = session['root']/'alternative mission.yaml'
    data = yaml.safe_load((session['repo']/'config/mission_real_20261124.yaml').read_text())
    data['mission_control']['ros__parameters']['rack_leg_x'] = .08
    profile.write_text(yaml.safe_dump(data))
    code, output = finish(session['start']('prepare_online.sh', ['mission_params:='+str(profile)]))
    assert code == 0, output
    assert '另一终端' in output
    command = json.loads((session['root']/'bringup.json').read_text())['args']
    assert 'rack_leg_x:=0.08' in command
    command = json.loads((session['root']/'mission.json').read_text())['args']
    assert 'wait_for_start_command:=true' in command


@pytest.mark.parametrize('case', ['missing_end','no_report','failed','recorder_failed','bringup_exited'])
def test_incomplete_mission_or_support_exit_never_reports_success(session, case):
    code, output = finish(session['start'](case=case))
    assert code != 0, output
    assert '[完成]' not in output


@pytest.mark.parametrize('args', [('report_path:=/tmp/wrong.json',), ('--map','old-map'), ('unknown:=true',)])
def test_invalid_launch_options_fail_before_starting_hardware(session, args):
    code, output = finish(session['start'](args=args))
    assert code != 0, output
    assert not (session['root']/'bringup.json').exists()


@pytest.mark.parametrize('fault',['missing_camera','missing_odometry','same_device','old_lift','sim_time'])
def test_invalid_configuration_stops_before_starting_hardware(session,fault):
    config=yaml.safe_load(session['config'].read_text())
    mission_path=session['repo']/'config/mission_real_20261124.yaml'
    mission=yaml.safe_load(mission_path.read_text())
    if fault=='missing_camera':config['camera']='/not/a/camera.yaml'
    elif fault=='missing_odometry':config['odom_params']='/not/an/odometry.yaml'
    elif fault=='same_device':config['lidar_dev']=config['serial_dev']
    elif fault=='old_lift':mission['mission_control']['ros__parameters']['lifter_up_angle']=25
    else:mission['mission_control']['ros__parameters']['use_sim_time']=True
    session['config'].write_text(yaml.safe_dump(config))
    mission_path.write_text(yaml.safe_dump(mission))
    code,output=finish(session['start']())
    assert code!=0,output
    assert not (session['root']/'bringup.json').exists()


def test_duplicate_session_and_interrupt_cleanup(session):
    first = session['start'](case='hold')
    wait_started(session)
    code, output = finish(session['start']())
    assert code != 0 and '会话' in output
    first.send_signal(signal.SIGINT)
    code, output = finish(first)
    assert code == 130, output
    for name in ('bringup','mission','bag'):
        with pytest.raises(ProcessLookupError):
            os.kill(json.loads((session['root']/(name+'.json')).read_text())['pid'], 0)
    code, output = finish(session['start']())
    assert code == 0, output


def test_cleanup_is_bounded_when_a_child_ignores_shutdown(session):
    code, output = finish(session['start'](case='stubborn'))
    assert code == 0, output
    for name in ('bringup','bag'):
        with pytest.raises(ProcessLookupError):
            os.kill(json.loads((session['root']/(name+'.json')).read_text())['pid'], 0)
