"""Exercise real DDS freshness/camera/profile gates without moving hardware."""
import hashlib
import json
from pathlib import Path
import sys
import threading
import time
import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Image, CameraInfo
from std_msgs.msg import String
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from robot_session import wait_live


@pytest.mark.parametrize('fault', [None, 'stale_odom', 'empty_scan', 'uncalibrated_camera', 'wrong_profile'])
def test_live_readiness_requires_real_fresh_inputs(tmp_path, monkeypatch, fault):
    profile=tmp_path/'profile.yaml'; profile.write_text('test profile bytes')
    digest=hashlib.sha256(profile.read_bytes()).hexdigest()
    rclpy.init()
    producer=rclpy.create_node('session_gate_test_inputs')
    messages = {
        '/cmd_vel': Twist(), '/odom': Odometry(), '/scan': LaserScan(),
        '/scan_filtered': LaserScan(), '/camera/image_raw': Image(),
        '/camera/camera_info': CameraInfo(), '/self_filter_status': String()}
    pubs={topic:producer.create_publisher(type(message),topic,10) for topic,message in messages.items()}
    stop=threading.Event()
    def publish():
        while not stop.wait(.05) and rclpy.ok():
            for topic,msg in messages.items():
                if hasattr(msg,'header'):
                    msg.header.stamp=producer.get_clock().now().to_msg()
                if topic=='/odom' and fault=='stale_odom': msg.header.stamp.sec-=10
                if isinstance(msg,LaserScan):
                    msg.range_min=.05; msg.range_max=10.
                    msg.ranges=[float('inf') if fault=='empty_scan' else 1.]*30
                if isinstance(msg,Image): msg.width=1;msg.height=1;msg.data=[1]
                if isinstance(msg,CameraInfo): msg.k=[0. if fault=='uncalibrated_camera' else 100.,0.,0.,0.,100.,0.,0.,0.,1.]
                if isinstance(msg,String): msg.data=json.dumps(dict(loaded=True,sha256='wrong' if fault=='wrong_profile' else digest))
                pubs[topic].publish(msg)
    worker=threading.Thread(target=publish)
    monkeypatch.setattr(rclpy,'init',lambda:None)
    original_shutdown=rclpy.try_shutdown
    monkeypatch.setattr(rclpy,'try_shutdown',lambda:None)
    worker.start()
    try:
        if fault:
            with pytest.raises(RuntimeError,match='missing/stale'):
                wait_live(profile,timeout=2.)
        else:
            wait_live(profile,timeout=5.)
    finally:
        stop.set();worker.join();producer.destroy_node();original_shutdown()
