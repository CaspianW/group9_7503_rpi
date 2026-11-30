#!/usr/bin/env python3
"""One command: launch SLAM, calibrate, survey, validate and save a measured map.

Run --plan-only without ROS to inspect the prior-based route. Runtime requires
Linux / Jazzy and a sourced workspace. Each output directory must be new.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/jar_navigation'))
from jar_navigation.mapping_plan import SurveyPlan, sample_grid, transform


def validate_config(cfg):
    bounds = {'linear_speed': (.02, .15), 'angular_speed': (.1, .4),
              'position_tolerance': (.01, .03), 'known_fraction': (.95, 1.),
              'free_fraction': (.85, 1.), 'startup_timeout': (10., 300.),
              'leg_timeout': (60., 600.), 'total_timeout': (300., 7200.),
              'waypoint_spacing': (.3, .8), 'extra_views': (0, 10)}
    for k, (lo, hi) in bounds.items():
        if not isinstance(cfg.get(k), (int, float)) or not math.isfinite(cfg[k]) or not lo <= cfg[k] <= hi:
            raise ValueError('Invalid auto-mapping parameter: '+k)
    if int(cfg['extra_views']) != cfg['extra_views']:
        raise ValueError('extra_views must be an integer')
    for k in ('laser_x', 'laser_y', 'laser_z', 'laser_yaw'):
        if not isinstance(cfg.get(k), (int, float)) or not math.isfinite(cfg[k]):
            raise ValueError('Invalid laser mounting: '+k)
    for k in ('range_tolerance', 'range_padding'):
        if not isinstance(cfg.get(k), (int, float)) or not 0 < cfg[k] <= .020:
            raise ValueError('Invalid self-return range gate: '+k)


def empty_world(source, destination):
    ET.register_namespace('gz','http://gazebosim.org/schema')
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    removed = []
    for element in list(world.findall('include')):
        name = element.findtext('name', '')
        if name.startswith('rack_'):
            removed.append(name)
            world.remove(element)
    if len(removed) != 4:
        raise ValueError('Expected four movable racks in the simulation field')
    # The original robot has four detachable-joint systems referencing racks.
    # Embed a mapping-only copy without those systems, keeping original assets.
    robot_include = next(e for e in world.findall('include') if e.findtext('name') == 'jar_robot')
    robot = ET.parse(source.parent.parent/'models/jar_robot/model.sdf').getroot().find('model')
    robot.find('pose').text = robot_include.findtext('pose')
    for plugin in list(robot.findall('plugin')):
        if 'detachable-joint' in plugin.get('filename', ''):
            robot.remove(plugin)
    world.remove(robot_include)
    world.append(robot)
    tree.write(destination, encoding='utf-8', xml_declaration=True)


def save_measured_map(out, measured, frame, field):
    """Resample SLAM cells into the surveyed field frame; NEVER fill from prior.

    Axis-aligning the output lets the existing mission's rack/drop coordinates
    keep their field-axis convention. Even outside observed space stays unknown.
    """
    resolution, margin = measured['resolution'], .20
    width = math.ceil((field['field']['size_x']+2*margin)/resolution)
    height = math.ceil((field['field']['size_y']+2*margin)/resolution)
    pixels = bytearray()
    for j in reversed(range(height)):
        for i in range(width):
            p = (-margin+(i+.5)*resolution, -margin+(j+.5)*resolution)
            value = sample_grid(measured, transform(p, frame))
            pixels.append(254 if 0 <= value <= 25 else (0 if value >= 65 else 205))
    (out/'game.pgm').write_bytes(('P5\n%d %d\n255\n' % (width, height)).encode('ascii')+pixels)
    metadata = dict(image='game.pgm', mode='trinary', resolution=resolution,
                    origin=[-margin, -margin, 0.], negate=0, occupied_thresh=.65, free_thresh=.196)
    (out/'game.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False), encoding='utf-8')
    # A machine-readable record of the re-expression, not a mission-time TF.
    (out/'frames.yaml').write_text(yaml.safe_dump(dict(prior_to_slam=list(frame),
        saved_map_frame='surveyed field axes', start_pose=[field['robot_spawn'][k] for k in ('x','y','yaw')],
        note='game.pgm contains only measured SLAM cells; unknown cells remain unknown'), sort_keys=False), encoding='utf-8')
    cells = []
    for j in reversed(range(height)):
        cells.extend(0 if v==254 else (100 if v==0 else -1) for v in pixels[j*width:(j+1)*width])
    return dict(width=width, height=height, resolution=resolution, origin=(-margin,-margin,0.), data=cells)


def preview(plan, out):
    points = [plan.start[:2], plan.calibration_point()] + plan.waypoints + [plan.start[:2]]
    route = [points[0]]
    for p in points[1:]:
        route.extend(plan.path(route[-1], p)[1:])
    data = dict(start=plan.start, calibration_point=plan.calibration_point(), waypoints=plan.waypoints,
                nominal_route=route, nominal_distance_m=sum(math.dist(a,b) for a,b in zip(route,route[1:])),
                note='Prior route only, not measured mapping evidence. Live obstacles may change it.')
    (out/'plan.json').write_text(json.dumps(data, indent=2), encoding='utf-8')
    # Small inspectable route graphic; no plotting dependencies on Raspberry Pi.
    scale = 220
    def xy(p):
        return (30+scale*p[0], 30+scale*(plan.sy-p[1]))
    elements = ['<rect width="100%" height="100%" fill="white"/>',
        '<rect x="30" y="30" width="%s" height="%s" fill="#eef7fa" stroke="black"/>' % (plan.sx*scale,plan.sy*scale)]
    elements.append('<polyline points="%s" fill="none" stroke="#178675" stroke-width="2"/>' %
                    ' '.join('%.2f,%.2f' % xy(p) for p in route))
    for x,y,r in plan.boards:
        px,py=xy((x,y))
        elements.append('<circle cx="%s" cy="%s" r="%s" fill="#555"/>' % (px,py,r*scale))
    for i,p in enumerate(points):
        x,y=xy(p)
        elements.append('<circle cx="%s" cy="%s" r="3" fill="#e57524"/><text x="%s" y="%s" font-size="12">%s</text>' % (x,y,x+4,y-4,i))
    (out/'plan.svg').write_text('<svg xmlns="http://www.w3.org/2000/svg" width="%s" height="%s">%s</svg>' %
        (60+plan.sx*scale,60+plan.sy*scale,''.join(elements)), encoding='utf-8')
    return data


def stop_process(proc, leader_only=False):
    # Signal the entire process group even if ros2 launch itself has exited.
    # Recorder owns ffmpeg's stdin: let it close/drain that pipe itself.
    if leader_only and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=40)
            return
        except subprocess.TimeoutExpired:
            pass
    for sig, timeout in ((signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            proc.poll()  # Reap the launcher even when children remain.
            try:
                os.killpg(proc.pid,0)
            except ProcessLookupError:
                return
            time.sleep(.1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['sim', 'pi'], default='sim')
    parser.add_argument('--output', required=True, help='NEW directory, never overwrites an accepted map')
    parser.add_argument('--field', type=Path, default=ROOT/'ros2_ws/src/jar_gazebo/config/field_config.yaml')
    parser.add_argument('--config', type=Path, default=ROOT/'ros2_ws/src/jar_navigation/config/auto_mapping.yaml')
    parser.add_argument('--plan-only', action='store_true')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--record', action='store_true', help='Record complete simulation mapping cameras')
    parser.add_argument('--pose-source', choices=['odometry','scan_matching'], default='scan_matching',
                        help='Normal SLAM scan matching, or odometry-only occupancy mapping for diagnostics')
    parser.add_argument('--base-transport', choices=['v8', 'microros'], default='v8',
                        help='ESP32 serial transport for hardware mapping')
    parser.add_argument('--serial-dev', help='Override the ESP32 serial port for hardware mapping')
    parser.add_argument('--odom-params-file', help='Accepted v8 odometry calibration YAML')
    parser.add_argument('--lidar-dev', default=os.environ.get('JAR_MS200', '/dev/ttyACM0'))
    args = parser.parse_args()
    field = yaml.safe_load(args.field.read_text(encoding='utf-8'))
    cfg = yaml.safe_load(args.config.read_text(encoding='utf-8'))
    validate_config(cfg)
    plan = SurveyPlan(field, cfg['resolution'], cfg['clearance'], cfg['waypoint_spacing'])
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=False)
    preview(plan, out)
    (out/'field.yaml').write_text(yaml.safe_dump(field, sort_keys=False), encoding='utf-8')
    (out/'config.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False), encoding='utf-8')
    if args.plan_only:
        print('Route preview (no robot movement): '+str(out/'plan.svg'))
        return 0
    if os.name != 'posix' or os.environ.get('ROS_DISTRO') != 'jazzy':
        raise RuntimeError('Source ROS 2 Jazzy and the built workspace on Linux; --plan-only works offline')
    profile = 'self_filter_profile:='+str(out/'game.self_filter.yaml')
    mount = [k+':='+str(cfg[k]) for k in ('laser_x','laser_y','laser_z','laser_yaw')]
    processes, logs = [], []
    recorder=None
    result = dict(success=False, mode=args.mode, source='measured SLAM, aligned to prior field axes')
    def launch(command, name):
        log = (out/(name+'.log')).open('w', encoding='utf-8'); logs.append(log)
        proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(proc)
        return proc
    def interrupted(signum, _):
        raise KeyboardInterrupt('Signal '+str(signum))
    signal.signal(signal.SIGTERM, interrupted)
    try:
        active = subprocess.run(['ros2','node','list','--no-daemon'], capture_output=True, text=True, check=True, timeout=15)
        if any(word in active.stdout for word in ('motion_supervisor','slam_toolbox','amcl','mission_control','prior_auto_mapper','controller_server')):
            raise RuntimeError('Existing control/localization nodes in this ROS domain; stop them before auto mapping')
        if args.mode == 'sim':
            if args.record:
                recorder=launch(['python3',str(ROOT/'scripts/record_sim.py'),'--output',str(out),'--mode','native'],'recorder')
                ready=time.monotonic()+30
                while not (out/'recorder.ready').exists():
                    if time.monotonic()>ready:raise RuntimeError('Mapping recorder not ready')
                    time.sleep(.1)
            expected = yaml.safe_load((ROOT/'ros2_ws/src/jar_gazebo/config/field_config.yaml').read_text(encoding='utf-8'))
            if any(field[key] != expected[key] for key in ('field','boards','robot_spawn')):
                raise ValueError('Custom simulation geometry requires regenerating the Gazebo field first')
            if any(abs(cfg[k]-v)>1e-8 for k,v in zip(('laser_x','laser_y','laser_z','laser_yaw'),(.10819,-.0049,.094,0.))):
                raise ValueError('Simulated laser mount is fixed in the SDF; do not change just the mapping config')
            empty_world(ROOT/'ros2_ws/src/jar_gazebo/worlds/game_field.sdf', out/'mapping_world.sdf')
            launch(['ros2','launch','jar_gazebo','sim_field.launch.py',profile,'lidar_mode:=full',
                    'world:='+str(out/'mapping_world.sdf'),'gui:='+str(args.gui).lower()], 'bringup')
        else:
            serial_options = ['base_transport:='+args.base_transport]
            if args.serial_dev:
                serial_options.append('serial_dev:='+args.serial_dev)
            if args.odom_params_file:
                serial_options.append('odom_params_file:='+str(Path(args.odom_params_file).expanduser().resolve()))
            launch(['ros2','launch','jar_bringup','bringup.launch.py',profile,'lidar_mode:=full',
                    'camera:=false','qr_scanner:=false','self_filter_required:=false',
                    'lidar_dev:='+args.lidar_dev]+serial_options+mount, 'bringup')
        sim = str(args.mode == 'sim').lower()
        lifter_down_angle = 160 if args.mode == 'pi' and args.base_transport == 'v8' else 0
        slam=yaml.safe_load((ROOT/'ros2_ws/src/jar_navigation/config/slam_toolbox_params.yaml').read_text())
        slam['slam_toolbox']['ros__parameters'].update(use_scan_matching=args.pose_source=='scan_matching',
            do_loop_closing=args.pose_source=='scan_matching',use_scan_barycenter=False)
        slam_file=out/'slam_params.yaml'
        slam_file.write_text(yaml.safe_dump(slam,sort_keys=False))
        result['mapping_pose_source']=args.pose_source
        launch(['ros2','launch','jar_navigation','slam.launch.py',profile,'rviz:=false','learn_self_filter:=true',
                'params_file:='+str(slam_file),
                'use_sim_time:='+sim,'range_tolerance:='+str(cfg['range_tolerance']),
                'range_padding:='+str(cfg['range_padding'])]+mount, 'slam')
        controller = launch(['ros2','run','jar_navigation','auto_mapper','--field',str(out/'field.yaml'),
                             '--config',str(out/'config.yaml'),'--output',str(out),
                             '--ros-args','-p','use_sim_time:='+sim,
                             '-p',f'lifter_down_angle:={lifter_down_angle}'], 'survey')
        controller.wait(timeout=cfg['total_timeout']+cfg['startup_timeout']+30)
        if controller.returncode != 0:
            raise RuntimeError('Survey failed; see survey.json / survey.log')
        result.update(json.loads((out/'survey.json').read_text(encoding='utf-8')))
        result['success'] = False  # A survey alone is not a saved, accepted map.
        measured = json.loads((out/'slam_snapshot.json').read_text(encoding='utf-8'))
        aligned=save_measured_map(out, measured, result['prior_to_map'], field)
        result['slam_start_pose']=result['start_pose_map']
        result['start_pose_map']=list(plan.start)
        result['final_pose_map']=list(result['final_pose_prior'])
        result['prior_to_slam']=list(result['prior_to_map'])
        result['coordinate_note']='game.yaml uses surveyed field axes; prior_to_map is the legacy name for prior_to_slam'
        coverage=plan.coverage(aligned,(0.,0.,0.))
        result['saved_map_coverage']={k:v for k,v in coverage.items() if k!='unknown'}
        if coverage['known_fraction']<cfg['known_fraction'] or coverage['free_fraction']<cfg['free_fraction']:
            raise RuntimeError('Saved map failed coverage after coordinate resampling')
        result['files'] = {name:hashlib.sha256((out/name).read_bytes()).hexdigest()
                           for name in ('game.yaml','game.pgm','game.self_filter.yaml','frames.yaml')}
        result['success'] = True
    except (Exception, KeyboardInterrupt) as exc:
        result['error'] = str(exc) or type(exc).__name__
    finally:
        for proc in reversed(processes):
            stop_process(proc, leader_only=proc is recorder)
        for log in logs:
            log.close()
        if args.record:
            recording=out/'recording.json'
            recorded=json.loads(recording.read_text()) if recording.exists() else {}
            result['recording']=recorded
            if not recorded.get('complete'):
                result['success']=False
                result['recording_error']='Full mapping recording missing or incomplete'
            if (out/'mission.mp4').exists():(out/'mission.mp4').rename(out/'mapping.mp4')
        (out/'mapping_report.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        print(json.dumps(result, indent=2))
    return 0 if result['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
