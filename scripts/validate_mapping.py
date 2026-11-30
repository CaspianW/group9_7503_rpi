#!/usr/bin/env python3
"""Exercise real SLAM scans, map saving and lifecycle map reload in simulation.

Run with the Jazzy workspace sourced. Uses its own ROS domain/Gazebo partition.
This checks the mapping pipeline, not the coverage of a surveyed real field.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import yaml

p = argparse.ArgumentParser()
p.add_argument('--output', required=True)
p.add_argument('--domain', type=int, default=75)
args = p.parse_args()
out = Path(args.output).resolve()
out.mkdir(parents=True, exist_ok=False)
os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                  GZ_PARTITION='mapping_' + out.name, HOME=str(out),
                  LIBGL_ALWAYS_SOFTWARE='1', LP_NUM_THREADS='4', OMP_NUM_THREADS='1',
                  OPENBLAS_NUM_THREADS='1', QT_QPA_PLATFORM='offscreen')
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from lifecycle_msgs.srv import ChangeState
from rclpy.qos import QoSProfile, DurabilityPolicy

repo = Path(__file__).resolve().parents[1]
processes = []
logs = []


def launch(command, name):
    log = (out / name).open('w'); logs.append(log)
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(proc)
    return proc


def stop(proc):
    if proc.poll() is not None: return
    os.killpg(proc.pid, signal.SIGINT)
    try: proc.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGTERM)
        try: proc.wait(timeout=10)
        except subprocess.TimeoutExpired: os.killpg(proc.pid, signal.SIGKILL)


rclpy.init()
n = rclpy.create_node('mapping_acceptance')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
maps = []
motion = {'yaw': None, 'rotation': 0., 'status': '', 'xy': None}
def odometry(msg):
    q=msg.pose.pose.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    if motion['yaw'] is not None:
        delta=yaw-motion['yaw']
        motion['rotation']+=abs(math.atan2(math.sin(delta),math.cos(delta)))
    motion['yaw']=yaw
    motion['xy']=(msg.pose.pose.position.x,msg.pose.pose.position.y)
n.create_subscription(Odometry,'/odom',odometry,10)
n.create_subscription(String,'/motion_status',lambda m:motion.update(status=m.data),10)
n.create_subscription(OccupancyGrid, '/map', maps.append,
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
owner = n.create_publisher(String, '/motion_source', 10)
velocity = n.create_publisher(Twist, '/cmd_vel_teleop', 10)


def wait(predicate, seconds, command=None):
    deadline = time.monotonic() + seconds
    while not predicate():
        if time.monotonic() > deadline: raise RuntimeError('Mapping operation timed out')
        if command is not None:
            owner.publish(String(data='teleop')); velocity.publish(command)
        rclpy.spin_once(n, timeout_sec=.05)


result = {'success': False}
try:
    profile_path=out/'self_filter.yaml'
    sim = launch(['ros2', 'launch', 'jar_gazebo', 'sim_slam.launch.py',
                  'gui:=false', 'rviz:=false','self_filter_profile:='+str(profile_path)], 'slam.log')
    wait(lambda: bool(maps), 150)
    turn = Twist(); turn.angular.z = .35
    # Face into the empty central aisle after an initial sweep, then translate
    # so slam_toolbox integrates scans from more than one laser origin.
    wait(lambda: motion['rotation'] >= 2*math.pi, 180, turn)
    velocity.publish(Twist())
    origin=motion['xy'];forward=Twist();forward.linear.x=.08
    wait(lambda: math.hypot(motion['xy'][0]-origin[0],motion['xy'][1]-origin[1])>=.18,60,forward)
    velocity.publish(Twist())
    wait(lambda: motion['rotation'] >= 4*math.pi,180,turn)
    velocity.publish(Twist())
    wait(profile_path.exists,30)
    profile=yaml.safe_load(profile_path.read_text())
    assert profile['samples']>=40 and profile['masks'], 'Mapping did not learn the simulated support returns'
    subprocess.run(['bash', str(repo / 'scripts/save_map.sh'), str(out / 'measured'), 'true',str(profile_path)],
                   check=True, timeout=60, stdout=(out / 'save.log').open('w'), stderr=subprocess.STDOUT)
    original = maps[-1]
    assert (out/'measured.self_filter.yaml').read_bytes()==profile_path.read_bytes()
    assert any(v == 0 for v in original.data) and any(v >= 65 for v in original.data)
    stop(sim)
    maps.clear()
    server = launch(['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
                     '-p', 'yaml_filename:=' + str(out / 'measured.yaml')], 'reload.log')
    lifecycle=n.create_client(ChangeState,'/map_server/change_state')
    wait(lifecycle.service_is_ready,30)
    for transition in ('configure', 'activate'):
        subprocess.run(['ros2', 'lifecycle', 'set', '/map_server', transition], check=True, timeout=40)
    wait(lambda: bool(maps), 30)
    loaded = maps[-1]
    assert loaded.info.width == original.info.width
    assert loaded.info.height == original.info.height
    assert abs(loaded.info.resolution - original.info.resolution) < 1e-6
    assert any(v == 0 for v in loaded.data) and any(v == 100 for v in loaded.data)
    result.update(success=True, width=loaded.info.width, height=loaded.info.height,
                  resolution=loaded.info.resolution, free_cells=sum(v == 0 for v in loaded.data),
                  occupied_cells=sum(v == 100 for v in loaded.data),rotation_rad=motion['rotation'],
                  self_filter_profile=str(profile_path),learned_bins=len(profile['masks']),
                  calibration_samples=profile['samples'])
except Exception as exc:
    result['error'] = str(exc)
    result['motion'] = motion
finally:
    velocity.publish(Twist())
    for proc in reversed(processes): stop(proc)
    for log in logs: log.close()
    n.destroy_node(); rclpy.shutdown()
    (out / 'validation.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result))
raise SystemExit(0 if result['success'] else 1)
