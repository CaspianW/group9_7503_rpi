#!/usr/bin/env python3
"""Record actual Gazebo camera streams at 1x simulation time (no truth rendering)."""
import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, JointState, LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String


class Recorder(Node):
    def __init__(self, output, mode, rviz_display=None):
        super().__init__('simulation_video_recorder')
        self.output, self.mode = Path(output), mode
        self.bridge = CvBridge()
        self.camera = None
        self.camera_stamp = None
        self.state = 'WAITING FOR START'
        self.last_qr = '-'
        self.events = []
        self.stage='mission'
        self.waypoint=None
        self.delivered = set()
        self.start_stamp = None
        self.first_stamp = None
        self.last_stamp = None
        self.frames = 0
        self.source_frames = 0
        self.max_source_gap = 0.0
        self.previous_frame = None
        self.lift = 0.0
        self.scans = {}
        self.odom_headings = {}
        self.yaw_error_deg = None
        self.map_summary = 'waiting'
        self.map_updates = 0
        self.fps = 10
        self.rviz_frame = None
        self.rviz_at = None
        self.rviz_process = None
        self.width = 2240 if rviz_display else 1280
        if rviz_display:
            self.rviz_process = subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error',
                '-f','x11grab','-framerate','5','-video_size','960x720','-i',rviz_display,
                '-f','rawvideo','-pix_fmt','bgr24','-threads','1','pipe:1'],stdout=subprocess.PIPE,
                stderr=(self.output/'rviz_capture.log').open('w'),start_new_session=True)
            threading.Thread(target=self.read_rviz,daemon=True).start()
        self.encoder_log = (self.output / 'encoder.log').open('w')
        self.encoder = subprocess.Popen([
            'ffmpeg', '-hide_banner', '-loglevel', 'warning', '-y',
            '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{self.width}x720',
            '-r', str(self.fps), '-i', 'pipe:0', '-an', '-c:v', 'libx264',
            '-preset', 'ultrafast', '-crf', '22', '-threads', '2',
            '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
            str(self.output / 'mission.mp4')], stdin=subprocess.PIPE,
            stdout=self.encoder_log, stderr=self.encoder_log,start_new_session=True)
        image_qos = QoSProfile(depth=1)
        self.create_subscription(Image, '/overview', self.overview_cb, image_qos)
        self.create_subscription(Image, '/camera', self.camera_cb, image_qos)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, qos_profile_sensor_data)
        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/mission_state', self.state_cb, latched)
        for topic in ('/scan','/scan_slam'):
            self.create_subscription(LaserScan,topic,lambda msg,t=topic:self.scan_cb(msg,t),qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/map',self.map_cb,latched)
        for topic in ('/odom','/sim/odom_nominal'):
            self.create_subscription(Odometry,topic,lambda msg,t=topic:self.odom_cb(msg,t),
                                     qos_profile_sensor_data)
        (self.output / 'recorder.ready').write_text('ready\n')

    def read_rviz(self):
        size=960*720*3
        while True:
            data=self.rviz_process.stdout.read(size)
            if len(data)!=size:return
            self.rviz_frame=np.frombuffer(data,np.uint8).reshape(720,960,3).copy()
            self.rviz_at=time.monotonic()

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def scan_cb(self,msg,topic):
        self.scans[topic]=(self.stamp(msg),sum(math.isfinite(v) and msg.range_min<=v<=msg.range_max
                                             for v in msg.ranges),len(msg.ranges))

    def map_cb(self,msg):
        self.map_updates+=1
        self.map_summary=f'{msg.info.width}x{msg.info.height} #{self.map_updates}'

    def camera_cb(self, msg):
        self.camera = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.camera_stamp = self.stamp(msg)

    def odom_cb(self,msg,topic):
        q=msg.pose.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.odom_headings[topic]=(self.stamp(msg),yaw)
        if len(self.odom_headings)==2:
            wheel,reference=(self.odom_headings[t] for t in ('/odom','/sim/odom_nominal'))
            if abs(wheel[0]-reference[0])<=.05:
                self.yaw_error_deg=math.degrees(math.remainder(wheel[1]-reference[1],math.tau))

    def joint_cb(self, msg):
        for name, value in zip(msg.name, msg.position):
            if 'lift' in name or 'fork' in name:
                self.lift = value

    def state_cb(self, msg):
        event = json.loads(msg.data)
        self.stage=event.get('stage',self.stage)
        if 'index' in event:self.waypoint=event['index']
        self.events.append(event)
        self.state = event['state']
        if event.get('mission_start') is not None:self.start_stamp=event['mission_start']
        if isinstance(event.get('delivered'),list):self.delivered.update(event['delivered'])
        if self.state == 'START':
            self.start_stamp = event.get('camera_stamp', event['time'])
            self.last_qr = 'START'
        if self.state == 'QR_CONFIRMED':
            self.last_qr = event['code']
        if self.state == 'DELIVERED':
            self.delivered.add(event.get('rack', len(self.delivered)))

    def overview_cb(self, msg):
        stamp = self.stamp(msg)
        if self.first_stamp is None:
            self.first_stamp = stamp
        if self.last_stamp is not None:
            if stamp <= self.last_stamp:
                return
            self.max_source_gap = max(self.max_source_gap, stamp - self.last_stamp)
        self.last_stamp = stamp
        self.source_frames += 1
        frame = np.zeros((720, getattr(self,'width',1280), 3), np.uint8)
        frame[:, :960] = cv2.resize(self.bridge.imgmsg_to_cv2(msg, 'bgr8'), (960, 720))
        frame[:, 960:1280] = (28, 24, 20)
        if getattr(self,'rviz_frame',None) is not None:
            frame[:,1280:]=self.rviz_frame
            cv2.rectangle(frame,(1280,0),(2240,36),(25,25,25),-1)
            cv2.putText(frame,'SIMULATION | RViz live SLAM',(1294,25),cv2.FONT_HERSHEY_SIMPLEX,
                        .65,(255,255,255),1,cv2.LINE_AA)
            if time.monotonic()-self.rviz_at>1.:
                cv2.putText(frame,'RVIZ CAPTURE STALE',(1294,64),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,0,255),2)
        if self.camera is not None:
            frame[110:350, 960:1280] = cv2.resize(self.camera, (320, 240))
        elapsed = max(0.0, stamp - self.start_stamp) if self.start_stamp is not None else 0.0
        lines = [
            ('JAZZY / GAZEBO', 32), (f'Lidar: {self.mode} + body mask', 65),
            ('Robot camera (live)', 98),
            ((f'Mapping: {elapsed:06.1f} s' if self.stage=='mapping' else f'Mission: {elapsed:06.1f} / 180 s'), 390),
            (f'State: {self.state}', 425),
            ((f'Survey waypoint: {self.waypoint}' if self.stage=='mapping' else f'Delivered: {len(self.delivered)} / 4'), 460),
            (f'Lift stroke: {self.lift * 1000:.1f} mm', 495),
            (f'Last QR: {self.last_qr}', 530),
            ((f'Wheel yaw error: {self.yaw_error_deg:+.1f} deg'
              if getattr(self,'yaw_error_deg',None) is not None else '1x SIM time / 10 fps'), 565),
            (f'Map: {getattr(self,"map_summary","waiting")}', 600),
            (f'ROS clock: {stamp:.1f} s', 700),
        ]
        for topic,label,y in (('/scan','Raw',630),('/scan_slam','SLAM',660)):
            sample=getattr(self,'scans',{}).get(topic)
            status='waiting' if sample is None else f'{sample[1]}/{sample[2]} age {max(0,stamp-sample[0]):.1f}s'
            lines.append((f'{label}: {status}',y))
        if self.camera_stamp is not None and stamp - self.camera_stamp > .5:
            lines.append(('CAMERA FRAME STALE', 685))
        for text, y in lines:
            cv2.putText(frame, text, (972, y), cv2.FONT_HERSHEY_SIMPLEX,
                        .52, (235, 235, 235), 1, cv2.LINE_AA)
        # Keep the original simulation timeline. Repeat only the last received
        # frame across sensor gaps; expose the maximum gap in recording.json.
        target = int(math.floor((stamp - self.first_stamp) * self.fps + 1e-6))
        while self.frames < target:
            self.encoder.stdin.write((self.previous_frame if self.previous_frame is not None else frame).tobytes())
            self.frames += 1
        if self.frames == target:
            self.encoder.stdin.write(frame.tobytes())
            self.frames += 1
        self.previous_frame = frame
        if self.source_frames % 10 == 0:
            (self.output / 'recording_progress.json').write_text(json.dumps(dict(
                first_ros_stamp=self.first_stamp,last_ros_stamp=stamp,frames=self.frames,
                state=self.state,delivered=len(self.delivered),start_stamp=self.start_stamp,
                max_source_gap_seconds=self.max_source_gap)))

    def finish(self):
        if self.rviz_process is not None:
            self.rviz_process.terminate()
            self.rviz_process.wait(timeout=10)
        self.encoder.stdin.close()
        try:
            code = self.encoder.wait(timeout=30)
        except subprocess.TimeoutExpired:
            self.encoder.kill()
            code = self.encoder.wait()
        self.encoder_log.close()
        states = [event['state'] for event in self.events]
        complete = (code == 0 and self.frames > 0 and 'START' in states
                    and 'DONE' in states and self.first_stamp <= self.start_stamp
                    and self.last_stamp >= max(e['time'] for e in self.events if e['state'] == 'DONE'))
        result = dict(mode=self.mode, complete=complete, encoder_exit_code=code,
                      fps=self.fps, frames=self.frames, duration_seconds=self.frames / self.fps,
                      first_ros_stamp=self.first_stamp, last_ros_stamp=self.last_stamp,
                      source_frames=self.source_frames, max_source_gap_seconds=self.max_source_gap,
                      events=self.events)
        (self.output / 'recording.json').write_text(json.dumps(result, indent=2))
        return complete


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--mode', choices=['native', 'full', 'front120'], required=True)
    parser.add_argument('--rviz-display',help='Capture actual 960x720 RViz X11 display beside Gazebo video')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    rclpy.init()
    node = Recorder(args.output, args.mode, args.rviz_display)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        complete = node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if complete else 1)


if __name__ == '__main__':
    main()
