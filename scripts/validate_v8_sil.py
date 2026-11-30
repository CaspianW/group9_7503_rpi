#!/usr/bin/env python3
"""Linux PTY + unmodified v8 ROS bridge + Gazebo plant integration.

Protocol/state model only: does NOT execute ESP32 machine code or emulate
CP2102 electronics, flash, power, encoder interrupts or servo torque.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import struct
import statistics
import tty
import subprocess
import time
import yaml
import rclpy
import serial
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32
from auto_map import stop_process

ROOT = Path(__file__).resolve().parents[1]


class Board(Node):
    def __init__(self, out):
        super().__init__('v8_protocol_model')
        self.master, self.slave = os.openpty()
        os.set_blocking(self.master, False)
        self.device = out/'esp32_uart'
        self.device.symlink_to(os.ttyname(self.slave))
        self.lidar_master, self.lidar_slave = os.openpty()
        tty.setraw(self.lidar_slave)
        os.set_blocking(self.lidar_master, False)
        self.lidar_device = out/'ms200_uart'
        self.lidar_device.symlink_to(os.ttyname(self.lidar_slave))
        self.lidar_drop = self.lidar_bad_crc = False
        self.raw_scan = None
        self.create_subscription(LaserScan, '/sil/raw_scan', self.on_scan, rclpy.qos.qos_profile_sensor_data)
        self.buffer = bytearray()
        self.commands = []
        self.drop = False
        self.mask = 15
        self.enabled = False
        self.angle = 200
        self.lift_state = 0
        self.lift_until = 0.
        self.last_velocity = -1e9
        self.target = Twist()
        self.actual = Twist()
        self.plant_seen = False
        self.plant = self.create_publisher(Twist, '/sil/actuated', 10)
        self.create_subscription(Odometry, '/sil/plant_odom', self.on_odom, 10)
        self.create_timer(.01, self.tick)

    def on_scan(self, msg):
        """MS200 frames per the pinned driver's packed OradarLidarFrame."""
        self.raw_scan = msg
        if self.lidar_drop:
            return
        # Sort sensor bearings into the protocol's increasing 0..360 convention.
        # Hardware bearings run clockwise; the production driver reverses them.
        points = sorted(((-math.degrees(msg.angle_min+i*msg.angle_increment)%360, r)
                         for i,r in enumerate(msg.ranges)), key=lambda p:p[0])
        for i in range(0, len(points)-11, 12):
            batch = points[i:i+12]
            frame = bytearray(struct.pack('<BBHH', 0x54, 0x2c, 3600, round(batch[0][0]*100)%36000))
            for _, r in batch:
                mm = round(r*1000) if math.isfinite(r) and r>0 else 0
                frame.extend(struct.pack('<HB', min(65535,mm), 200))
            frame.extend(struct.pack('<HH', round(batch[-1][0]*100)%36000,
                                     int(time.monotonic()*1000)%30000))
            crc = 0
            for value in frame:
                crc ^= value
                for _ in range(8):
                    crc = ((crc << 1) ^ (0x4d if crc & 0x80 else 0)) & 255
            frame.append(crc ^ int(self.lidar_bad_crc))
            try:
                os.write(self.lidar_master, frame)
            except BlockingIOError:
                break

    def on_odom(self, msg):
        self.actual = msg.twist.twist
        self.plant_seen = True

    def reply(self, text):
        if not self.drop:
            os.write(self.master, (text+'\n').encode())

    def stop(self):
        self.enabled = False
        self.target = Twist()

    def replug(self):
        self.stop()
        os.close(self.master)
        os.close(self.slave)
        self.master, self.slave = os.openpty()
        os.set_blocking(self.master, False)
        self.device.unlink()
        self.device.symlink_to(os.ttyname(self.slave))
        self.buffer.clear()

    def replug_lidar(self):
        os.close(self.lidar_master)
        os.close(self.lidar_slave)
        self.lidar_master, self.lidar_slave = os.openpty()
        tty.setraw(self.lidar_slave)
        os.set_blocking(self.lidar_master, False)
        self.lidar_device.unlink()
        self.lidar_device.symlink_to(os.ttyname(self.lidar_slave))

    def reset(self):
        self.stop()
        self.lift_state = 0
        self.reply('READY,YAHBOOM_ESP32_CONTROL,8')

    def command(self, line):
        self.commands.append((time.monotonic(), line))
        parts = line.split(',')
        name = parts[0]
        if name == 'STOP':
            self.stop()
            self.reply('OK,STOP')
        elif name == 'STATUS':
            v = self.actual
            x,y,z = v.linear.x,v.linear.y,.205*v.angular.z
            wheels = (x-y-z,x+y-z,x+y+z,x-y+z)
            inhibited = int(time.monotonic() < self.lift_until)
            self.reply(f'STATUS,{int(self.enabled)},{inhibited},{self.lift_state},0,{self.angle:.1f}\n'
                       +f'MOTOR,0,0,{self.mask},0,1,1,-1,-1,'+','.join(f'{w:.5f}' for w in wheels))
        elif name == 'E':
            self.stop()
            self.last_velocity = time.monotonic()
            self.enabled = parts[1]=='1' and self.mask==15 and time.monotonic()>=self.lift_until
            self.reply('OK,E')
        elif name == 'A':
            self.stop()
            target = int(parts[1])
            # Match firmware guard + nominal 45 deg/s slew + settle duration.
            self.lift_until = time.monotonic()+1.+abs(target-self.angle)/45.
            self.angle = target
            self.lift_state = 7
            self.reply('OK,A')
        elif name == 'V':
            if self.enabled:
                self.target.linear.x,self.target.linear.y,self.target.angular.z = map(float, parts[1:])
                self.last_velocity = time.monotonic()
            self.reply('OK,V')
        else:
            self.stop()
            self.reply('ERR,UNKNOWN')

    def tick(self):
        try:
            self.buffer.extend(os.read(self.master, 4096))
        except BlockingIOError:
            pass
        while b'\n' in self.buffer:
            line, _, remaining = self.buffer.partition(b'\n')
            self.buffer = bytearray(remaining)
            self.command(line.decode().strip())
        now = time.monotonic()
        if self.lift_state == 7 and now>=self.lift_until:
            self.lift_state = {200:1,25:3}.get(self.angle,5)
        if now-self.last_velocity>.15:
            self.stop()
        self.plant.publish(self.target if self.enabled else Twist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=False)
    sources = [Path(__file__), ROOT/'scripts/install_ms200.sh',
               ROOT/'ros2_ws/src/jar_bringup/jar_bringup/v8_serial_bridge.py']
    (out/'source_manifest.json').write_text(json.dumps({str(p.relative_to(ROOT)):
        hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}, indent=2))
    env = dict(os.environ)
    models = ROOT/'ros2_ws/src/jar_gazebo/models'
    env['GZ_SIM_RESOURCE_PATH'] = str(models)+os.pathsep+env.get('GZ_SIM_RESOURCE_PATH','')
    config = yaml.safe_load((ROOT/'ros2_ws/src/jar_gazebo/config/bridge.yaml').read_text())
    config = [item for item in config if item['ros_topic_name'] in ('/cmd_vel','/odom','/scan')]
    for item in config:
        item['ros_topic_name'] = {'/cmd_vel':'/sil/actuated','/odom':'/sil/plant_odom','/scan':'/sil/raw_scan'}[item['ros_topic_name']]
    bridge_file = out/'bridge.yaml'
    bridge_file.write_text(yaml.safe_dump(config))
    processes, logs = [], []
    def launch(command, name):
        log = (out/(name+'.log')).open('w'); logs.append(log)
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   env=env, start_new_session=True)
        processes.append(process)
        return process
    rclpy.init()
    board = Board(out)
    velocity = board.create_publisher(Twist, '/cmd_vel', 10)
    lift = board.create_publisher(Int32, '/lifter_command', 10)
    feedback = {'lift':None, 'odom':0, 'scan':0, 'finite':0, 'decoded':None}
    board.create_subscription(Int32, '/lifter_state', lambda m: feedback.update(lift=m.data), 10)
    board.create_subscription(Odometry, '/odom', lambda m: feedback.update(odom=feedback['odom']+1), 10)
    board.create_subscription(LaserScan, '/sil/decoded_scan', lambda m: feedback.update(
        scan=feedback['scan']+1, finite=sum(math.isfinite(v) and v>0 for v in m.ranges), decoded=m), 10)
    results, measurements = {}, {}
    def run(seconds, moving=False):
        end = time.monotonic()+seconds
        count = len(board.commands)
        while time.monotonic()<end:
            if moving:
                msg = Twist(); msg.linear.x=.03
                velocity.publish(msg)
            rclpy.spin_once(board, timeout_sec=.01)
        return [line for _,line in board.commands[count:]]

    def wait_scan(before, label):
        started = time.monotonic()
        while feedback['scan']==before and time.monotonic()-started<10.:
            run(.1)
        measurements[label+'_seconds'] = time.monotonic()-started
        return feedback['scan']>before
    try:
        launch(['gz','sim','-s','-r',str(ROOT/'ros2_ws/src/jar_gazebo/worlds/game_field.sdf')], 'gazebo')
        launch(['ros2','run','ros_gz_bridge','parameter_bridge','--ros-args','-p','config_file:='+str(bridge_file)], 'plant_bridge')
        lidar = launch(['ros2','run','oradar_lidar','oradar_scan','--ros-args',
            '-p','port_name:='+str(board.lidar_device), '-p','baudrate:=230400',
            '-p','device_model:=MS200','-p','scan_topic:=/sil/decoded_scan',
            '-p','frame_id:=laser'], 'ms200_driver')
        bridge = launch(['ros2','run','jar_bringup','v8_serial_bridge','--ros-args','-p','serial_dev:='+str(board.device)], 'v8_bridge')
        ready_until = time.monotonic()+30.
        while time.monotonic()<ready_until and not (
                feedback['scan']>5 and feedback['finite']>10 and board.plant_seen and feedback['odom']>0):
            run(.1)
        results['lidar_decoding'] = feedback['scan']>5 and feedback['finite']>10
        errors = []
        raw, decoded = board.raw_scan, feedback['decoded']
        if raw is not None and decoded is not None:
            for i, r in enumerate(decoded.ranges):
                angle = decoded.angle_min+i*decoded.angle_increment
                angle = math.atan2(math.sin(angle), math.cos(angle))
                j = round((angle-raw.angle_min)/raw.angle_increment)
                if (0 <= j < len(raw.ranges) and math.isfinite(r) and r>0
                        and math.isfinite(raw.ranges[j]) and raw.ranges[j]>0):
                    errors.append(abs(r-raw.ranges[j]))
        measurements['lidar_paired_rays'] = len(errors)
        measurements['lidar_median_error_m'] = statistics.median(errors) if errors else None
        results['lidar_geometry'] = len(errors)>40 and statistics.median(errors)<.04
        results['handshake'] = any(c=='STOP' for _,c in board.commands) and feedback['odom']>0 and board.plant_seen
        try:
            duplicate = serial.Serial(str(board.device), 921600, exclusive=True)
        except serial.SerialException:
            results['serial_exclusive'] = True
        else:
            duplicate.close()
            results['serial_exclusive'] = False
        board.mask=0;run(.5)
        results['uncalibrated_inhibit'] = not any(c.startswith('V,') for c in run(1.,True))
        board.mask=15;run(.5)
        lift.publish(Int32(data=200));run(2.)
        results['lower_200_feedback'] = feedback['lift']==200
        cmds=run(2.,True)
        results['lowered_drive'] = any(c.startswith('V,') for c in cmds) and abs(board.actual.linear.x)>.005
        lift.publish(Int32(data=25));run(.2)
        results['moving_lift_inhibit'] = not any(c.startswith('V,') for c in run(.5,True))
        run(5.)
        results['raise_25_feedback'] = feedback['lift']==25
        run(1.,True);board.drop=True;run(.8)
        results['lost_status_stop'] = not board.enabled
        board.drop=False;run(3.)
        results['reconnect_no_replay'] = not board.enabled
        run(1.,True)
        results['reconnect_new_command'] = board.enabled
        board.reset();run(2.)
        results['reset_no_replay'] = not board.enabled
        run(1., True)
        board.replug()
        run(3.)
        results['serial_replug_no_replay'] = not board.enabled
        run(1., True)
        results['serial_replug_new_command'] = board.enabled
        board.lidar_bad_crc=True
        run(1.5); before=feedback['scan'];run(1.)
        results['lidar_crc_rejected'] = feedback['scan']==before
        board.lidar_bad_crc=False
        results['lidar_crc_recovery'] = wait_scan(before, 'lidar_crc_recovery')
        board.lidar_drop=True
        run(1.5);before=feedback['scan'];run(1.)
        results['lidar_dropout'] = feedback['scan']==before
        board.lidar_drop=False
        results['lidar_resumed'] = wait_scan(before, 'lidar_resumed')
        # Kill the entire bridge process group: no graceful STOP is available.
        run(1.,True)
        os.killpg(bridge.pid, signal.SIGKILL)
        run(.4)
        results['firmware_watchdog_model'] = not board.enabled
        stop_process(lidar)
        results['lidar_clean_shutdown'] = lidar.returncode == 0
    finally:
        board.stop()
        board.plant.publish(Twist())
        for process in reversed(processes):stop_process(process)
        for log in logs:log.close()
        (out/'serial_commands.json').write_text(json.dumps(board.commands,indent=2))
        (out/'report.json').write_text(json.dumps(dict(checks=results, measurements=measurements,
            scope='Protocol model + real Linux PTY + production ROS bridge + real MS200 driver + Gazebo, not ESP32 firmware execution'),indent=2))
        board.destroy_node();rclpy.shutdown()
        os.close(board.master);os.close(board.slave)
        os.close(board.lidar_master);os.close(board.lidar_slave)
    return 0 if len(results)==21 and all(results.values()) else 1


if __name__=='__main__':
    raise SystemExit(main())
