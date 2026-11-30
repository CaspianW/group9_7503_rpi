"""Record a real Gazebo/SLAM/RViz run in an isolated virtual machine."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
import yaml

parser=argparse.ArgumentParser(description='Record real Gazebo + online SLAM + RViz; explicitly simulation')
parser.add_argument('--output',required=True,help='New output directory')
parser.add_argument('--geometry-self-filter',action='store_true',help='Use measured chassis and carried-leg geometry without a learned profile')
parser.add_argument('--odom-drift',action='store_true',help='Inject simulated encoder scale and yaw drift')
parser.add_argument('--odom-linear-scale',type=float,default=1.012)
parser.add_argument('--odom-angular-scale',type=float,default=1.0)
parser.add_argument('--odom-yaw-bias-rad-per-m',type=float,default=.018)
parser.add_argument('--odom-drift-seed', type=int, default=0)
parser.add_argument('--odom-linear-scale-jitter', type=float, default=0.0)
parser.add_argument('--odom-yaw-jitter-rad-per-m', type=float, default=0.0)
parser.add_argument('--turn-scan-drop-rate', type=float, default=0.0)
parser.add_argument('--evidence-only', action='store_true',
                    help='Save map checkpoints, motion trace and mission verdict without a video')
args=parser.parse_args()
if not 0 <= args.turn_scan_drop_rate <= 1 or (args.turn_scan_drop_rate and not args.odom_drift):
    parser.error('Turn scan loss requires --odom-drift and a probability in [0, 1]')
repo=Path(__file__).resolve().parents[1]
out=Path(args.output).resolve()
for key,value in dict(ROS_DOMAIN_ID='85',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
    RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',LIBGL_ALWAYS_SOFTWARE='1',LP_NUM_THREADS='2',
    OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',QT_QPA_PLATFORM='offscreen').items():os.environ.setdefault(key,value)
# A 1280x720 RGB image is 2.76 MB. Request receive capacity for a complete
# image instead of the small kernel default, within this VM's 4 MB limit.
os.environ.setdefault('CYCLONEDDS_URI',
    '<CycloneDDS><Domain><Internal><SocketReceiveBufferSize min="4MB"/>'
    '</Internal></Domain></CycloneDDS>')
display = os.environ.get('JAR_SIM_DISPLAY')
if display is None:
    display=next(':'+str(n) for n in range(88,100) if not Path('/tmp/.X11-unix/X'+str(n)).exists() and not Path('/tmp/.X'+str(n)+'-lock').exists())
out.mkdir(parents=True,exist_ok=False)
filter_mode='geometry' if args.geometry_self_filter else 'profile'
drift_parameters = {name: getattr(args, name) for name in (
    'odom_linear_scale', 'odom_angular_scale', 'odom_yaw_bias_rad_per_m', 'odom_drift_seed',
    'odom_linear_scale_jitter', 'odom_yaw_jitter_rad_per_m')}
(out/'experiment.json').write_text(json.dumps(dict(self_filter_mode=filter_mode, odom_drift=args.odom_drift,
    evidence_only=args.evidence_only, turn_scan_drop_rate=args.turn_scan_drop_rate, **drift_parameters),indent=2))
processes=[]
handles=[]
def interrupted(*_):raise KeyboardInterrupt
signal.signal(signal.SIGINT,interrupted)
signal.signal(signal.SIGTERM,interrupted)
def start(name,command,extra=None):
    log=(out/(name+'.log')).open('w');handles.append(log)
    env=os.environ.copy();env.update(extra or {})
    p=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
    processes.append((name,p));return p

def stop(p):
    if p.poll() is not None:return
    os.killpg(p.pid,signal.SIGINT)
    try:p.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid,signal.SIGTERM)
        try:p.wait(timeout=5)
        except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()

gazebo=repo/'ros2_ws/src/jar_gazebo'
config=yaml.safe_load((gazebo/'config/mission_params_sim.yaml').read_text())
config['mission_control']['ros__parameters'].update(use_drop_wall_localization=False,
    report_path=str(out/'mission_result.json'),sim_wall_timeout_scale=20.)
(out/'mission.yaml').write_text(yaml.safe_dump(config))
rviz=yaml.safe_load((repo/'ros2_ws/src/jar_navigation/rviz/online_mission.rviz').read_text())
field_config=yaml.safe_load((gazebo/'config/field_config.yaml').read_text())['field']
x,y,yaw=config['mission_control']['ros__parameters']['start_pose']
dx,dy=field_config['size_x']/2-x,field_config['size_y']/2-y
rviz['Visualization Manager']['Views']['Current'].update(
    X=math.cos(yaw)*dx+math.sin(yaw)*dy,Y=-math.sin(yaw)*dx+math.cos(yaw)*dy)
(out/'online.rviz').write_text(yaml.safe_dump(rviz))
try:
    xvfb=start('xvfb',['Xvfb',display,'-screen','0','960x720x24','-ac','+extension','GLX','+render','-noreset'])
    time.sleep(1.)
    if xvfb.poll() is not None:raise RuntimeError('Virtual display failed; see xvfb.log')
    field_options = []
    if args.evidence_only:
        # The evaluation overview is independent of the robot camera and lidar.
        world = ET.parse(gazebo / 'worlds' / 'game_field.sdf')
        world.find(".//sensor[@name='overview']/update_rate").text = '2'
        world_path = out / 'evidence_world.sdf'
        world.write(world_path, encoding='unicode')
        field_options.append(f'world:={world_path}')
    else:
        start('rviz',['rviz2','-d',str(out/'online.rviz'),'--ros-args','-p','use_sim_time:=true'],
              {'DISPLAY':display,'QT_QPA_PLATFORM':'xcb'})
        recorder=start('recorder',['python3',str(repo/'scripts/record_sim.py'),'--output',str(out),
            '--mode','full','--rviz-display',display+'.0'])
        time.sleep(2.)
        if recorder.poll() is not None:raise RuntimeError('Recorder exited before simulation')
    field=(gazebo/'launch/sim_field.launch.py').read_text()
    (out/'sim_field_x11.launch.py').write_text(field.replace(', "--headless-rendering"',''))
    start('field',['ros2','launch',str(out/'sim_field_x11.launch.py'),'gui:=false',
        'self_filter_mode:='+filter_mode,'odom_drift:='+str(args.odom_drift).lower(),
        *(f'{name}:={value}' for name, value in drift_parameters.items()), *field_options],
          {'DISPLAY':display,'QT_QPA_PLATFORM':'xcb'})
    deadline=time.monotonic()+180.
    if args.evidence_only:
        clock = start('clock_probe', ['ros2', 'topic', 'echo', '--once', '/clock', 'rosgraph_msgs/msg/Clock'])
        if clock.wait(timeout=180) != 0:
            raise RuntimeError('Gazebo clock probe failed')
    else:
        while not (out/'recording_progress.json').exists():
            if time.monotonic()>deadline:raise RuntimeError('No Gazebo overview images within 180 wall seconds')
            time.sleep(1.)
    start('evaluation',['ros2','run','jar_gazebo','eval_mission','--ros-args',
        '-p','use_sim_time:=true','-p','trace_directory:='+str(out),
        '-p','min_carry_wall_clearance_m:=0.11',
        '-p','save_map_snapshots:=true',
        '-p','report_path:='+str(out/'physical_result.json')])
    start('online',['ros2','launch','jar_mission_control','online_mission.launch.py',
        'use_sim_time:=true','rviz:=false','start_at_known_pose:=true','mission_params:='+str(out/'mission.yaml'),
        f'turn_scan_drop_rate:={args.turn_scan_drop_rate}', f'turn_scan_drop_seed:={args.odom_drift_seed}'])
    start('qr',['ros2','run','jar_qr_scanner','qr_scanner_node','--ros-args',
        '--params-file',str(repo/'ros2_ws/src/jar_qr_scanner/config/params.yaml'),
        '-p','use_sim_time:=true','-p','identity_only:=true','-p','camera_topic:=/camera',
        '-p','image_reliability:=reliable',
        '-p','save_dir:='+str(out/'qr_captures'),'-p','log_file:='+str(out/'qr_log.txt')])
    deadline=time.monotonic()+1500.
    while not (out/'mission_result.json').exists():
        if time.monotonic()>deadline:raise RuntimeError('Simulation run exceeded 1500 wall seconds')
        time.sleep(1.)
    physical_deadline = time.monotonic() + 20.0
    while not (out/'physical_result.json').exists() and time.monotonic() < physical_deadline:
        time.sleep(0.5)
    time.sleep(2.)
finally:
    for name,p in reversed(processes):stop(p)
    for handle in handles:handle.close()
    (out/'runner_finished.json').write_text(json.dumps({name:p.returncode for name,p in processes},indent=2))

result=json.loads((out/'mission_result.json').read_text())
video_complete = None if args.evidence_only else json.loads((out/'recording.json').read_text())['complete']
physical=json.loads((out/'physical_result.json').read_text())
print(json.dumps({'success':result['success'],'reason':result.get('reason'),
                  'video_complete':video_complete,'physical_success':physical['success'],
                  'output':str(out)}))
raise SystemExit(0 if result['success'] and video_complete is not False and physical['success'] else 1)
