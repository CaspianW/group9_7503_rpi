#!/usr/bin/env python3
"""Launch one isolated ROS/Gazebo mission and retain unmodified evidence."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

p=argparse.ArgumentParser()
p.add_argument('--mode',choices=['native','full','front120'],default='native',help='native: real body shadows, no artificial angular crop; full is its legacy name')
p.add_argument('--output',required=True)
p.add_argument('--timeout',type=float,default=1200)
p.add_argument('--domain',type=int,default=73)
p.add_argument('--controller-mode',choices=['omni','forward'],default='omni')
p.add_argument('--record',action='store_true',help='Record actual cameras to mission.mp4 (requires ffmpeg)')
p.add_argument('--map',help='Measured map YAML from automatic mapping')
p.add_argument('--self-filter-profile',help='Reuse a profile learned during mapping; required when supplied')
args=p.parse_args()
repo=Path(__file__).resolve().parents[1]
out=Path(args.output).resolve(); out.mkdir(parents=True,exist_ok=False)
config_name='omni' if args.controller_mode=='omni' and args.mode!='front120' else ('front120' if args.mode=='front120' else 'full')
config_path=repo/'ros2_ws/src/jar_gazebo/config'/('nav2_'+config_name+'.yaml')
(out/'used_nav2.yaml').write_bytes(config_path.read_bytes())
source_paths=[config_path,repo/'ros2_ws/src/jar_navigation/jar_navigation/safety.py',
    repo/'ros2_ws/src/jar_navigation/jar_navigation/supervisor.py',
    repo/'ros2_ws/src/jar_mission_control/jar_mission_control/mission_node.py',
    repo/'ros2_ws/src/jar_navigation/jar_navigation/pickup_order.py',
    repo/'ros2_ws/src/jar_gazebo/jar_gazebo/sim_rack_manager.py',
    repo/'ros2_ws/src/jar_gazebo/jar_gazebo/eval_mission.py',
    repo/'ros2_ws/src/jar_gazebo/models/jar_robot/model.sdf',
    repo/'ros2_ws/src/jar_gazebo/config/mission_params_sim.yaml']
(out/'source_manifest.json').write_text(json.dumps({str(f.relative_to(repo)):
    hashlib.sha256(f.read_bytes().replace(b'\r\n',b'\n')).hexdigest() for f in source_paths},indent=2))
expected_profile_sha=None
expected_map=None
if args.map:
    import cv2
    import yaml
    map_path=Path(args.map).resolve()
    metadata=yaml.safe_load(map_path.read_text())
    image_path=map_path.parent/metadata['image']
    pixels=cv2.imread(str(image_path),cv2.IMREAD_GRAYSCALE)
    if pixels is None:raise RuntimeError('Cannot decode measured map')
    probability=(pixels.astype('float64')/255. if metadata.get('negate',0) else 1.-pixels.astype('float64')/255.)
    cells=[100 if v>metadata['occupied_thresh'] else (0 if v<metadata['free_thresh'] else -1) for v in probability[::-1].flat]
    expected_map=dict(width=pixels.shape[1],height=pixels.shape[0],resolution=metadata['resolution'],
        origin=metadata['origin'][:2],cells_sha256=hashlib.sha256(bytes(v+1 for v in cells)).hexdigest(),
        yaml_sha256=hashlib.sha256(map_path.read_bytes()).hexdigest(),image_sha256=hashlib.sha256(image_path.read_bytes()).hexdigest())
    (out/'used_map.yaml').write_bytes(map_path.read_bytes())
    (out/image_path.name).write_bytes(image_path.read_bytes())
if args.self_filter_profile:
    profile_bytes=Path(args.self_filter_profile).resolve().read_bytes()
    expected_profile_sha=hashlib.sha256(profile_bytes).hexdigest()
    (out/'reused.self_filter.yaml').write_bytes(profile_bytes)
env=dict(os.environ,HOME=str(out),ROS_DOMAIN_ID=str(args.domain),GZ_PARTITION='jar_'+out.name,
         ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
start=time.monotonic(); report=None
recorder=None
recorder_log=None
if args.record:
    recorder_log=(out/'recorder.log').open('w')
    recorder=subprocess.Popen(['bash','-c','source /opt/ros/jazzy/setup.bash; exec python3 "$@"',
                               'bash',str(repo/'scripts/record_sim.py'),'--output',str(out),'--mode',args.mode],
                              stdout=recorder_log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
    ready_until=time.monotonic()+30
    while not (out/'recorder.ready').exists():
        if recorder.poll() is not None or time.monotonic()>ready_until:
            recorder.terminate();recorder.wait(timeout=10)
            raise RuntimeError('Recorder failed to become ready; inspect recorder.log')
        time.sleep(.1)
with (out/'launch.log').open('w') as log:
    command=['bash',str(repo/'scripts/run_sim.sh'),args.mode,'controller_mode:='+args.controller_mode]
    if args.map:
        map_path=Path(args.map).resolve()
        if not map_path.is_file(): raise FileNotFoundError(map_path)
        command+=['map:='+str(map_path)]
    if args.self_filter_profile:
        command+=['self_filter_profile:='+str(Path(args.self_filter_profile).resolve()),'self_filter_required:=true']
    process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
    try:
        while time.monotonic()-start<args.timeout:
            f=out/'physical_result.json'
            if f.exists():
                try:
                    report=json.loads(f.read_text())
                    if recorder is not None: time.sleep(3)
                    break
                except json.JSONDecodeError: pass
            if process.poll() is not None: break
            if recorder is not None and recorder.poll() is not None: break
            time.sleep(1)
    finally:
        try: os.killpg(process.pid,signal.SIGINT)
        except ProcessLookupError: pass
        try: process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM)
            try: process.wait(timeout=10)
            except subprocess.TimeoutExpired: os.killpg(process.pid,signal.SIGKILL)
        if recorder is not None:
            try: recorder.send_signal(signal.SIGINT)
            except ProcessLookupError: pass
            try: recorder.wait(timeout=40)
            except subprocess.TimeoutExpired:
                os.killpg(recorder.pid,signal.SIGKILL);recorder.wait()
            recorder_log.close()
summary=dict(controller_mode=args.controller_mode,mode=args.mode,success=bool(report and report['success']),wall_seconds=time.monotonic()-start,physical=report)
if expected_map:
    summary['expected_map']=expected_map
    observed=report.get('static_map',{}) if report else {}
    matched=all(observed.get(k)==expected_map[k] for k in ('width','height','cells_sha256'))
    summary['measured_map_reused']=matched
    summary['success']=summary['success'] and matched
if args.self_filter_profile:
    summary['expected_profile_sha256']=expected_profile_sha
    summary['success']=summary['success'] and bool(report and report.get('self_filter',{}).get('loaded') and report['self_filter'].get('masked_returns',0)>0 and report['self_filter'].get('sha256')==expected_profile_sha)
if args.record:
    recording_file=out/'recording.json'
    summary['recording']=json.loads(recording_file.read_text()) if recording_file.exists() else None
    summary['success']=summary['success'] and bool(summary['recording'] and summary['recording']['complete'])
(out/'validation.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary),flush=True)
raise SystemExit(0 if summary['success'] else 1)
