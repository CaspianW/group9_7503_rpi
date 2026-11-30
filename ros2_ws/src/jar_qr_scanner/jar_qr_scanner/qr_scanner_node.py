#!/usr/bin/env python3
"""QR code scanner node for the DASE7503 logistics robot.

Decodes QR codes from the camera feed, publishes the decoded string on
/qr_code and saves annotated screenshots of every decoded code (required
for the course submission) plus a plain-text log.

Valid code formats on the game field:
    START
    RACKA_XXXX / RACKB_XXXX / RACKC_XXXX / RACKD_XXXX   (XXXX: 4 chars, unique per team)
    END
"""

import json
import math
import os
import re
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String, Bool

try:
    from pyzbar import pyzbar
except ImportError:  # pragma: no cover
    pyzbar = None
    print("WARNING: pyzbar is not installed. QR decoding is disabled.\n"
          "  sudo apt install libzbar0 && pip3 install pyzbar")

CODE_PATTERN = re.compile(r"^(START|END|RACK[A-D]_[A-Za-z0-9]{4})$")


def rectified_points(points, matrix, distortion, model):
    """Correct decoded corner coordinates without resampling a whole image."""
    points=np.asarray(points,dtype=np.float64).reshape(-1,1,2)
    coefficients=np.asarray(distortion,dtype=np.float64)
    if coefficients.size and np.any(coefficients):
        if model not in ('plumb_bob','rational_polynomial'):
            raise ValueError('Unsupported camera distortion model: '+model)
        points=cv2.undistortPoints(points,matrix,coefficients,P=matrix)
    return points.reshape(-1,2)


class QrScannerNode(Node):
    def __init__(self):
        super().__init__("qr_scanner")

        self.declare_parameter("camera_topic", "/image_raw")
        self.declare_parameter("save_dir", os.path.expanduser("~/qr_captures"))
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("stable_frames", 3)
        self.declare_parameter("log_file", os.path.expanduser("~/qr_captures/qr_log.txt"))

        self.declare_parameter("horizontal_fov", 1.0471975512)
        self.declare_parameter("tag_size_m", .05)
        self.declare_parameter("start_tag_size_m", .085)
        self.declare_parameter("end_tag_size_m", .105)
        self.declare_parameter("camera_pitch_up", .12)
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("require_camera_info", False)
        self.identity_only = self.declare_parameter("identity_only", False).value
        self.intrinsics=None
        self.distortion=[];self.distortion_model='plumb_bob'
        self.create_subscription(CameraInfo,self.get_parameter('camera_info_topic').value,self.camera_info_cb,qos_profile_sensor_data)
        self.bridge = CvBridge()
        self.observation_pub = self.create_publisher(String, "/qr_observation", 10)
        self.status_pub = self.create_publisher(String, '/qr_status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1., self.publish_status)
        self.image_received_at = None
        self.geometry_error = ''
        self.current_code = ""
        self.stable_count = 0
        self.logged = set()
        self.image_stamp = 0.0
        self.image_count = 0
        self.decoded_count = 0
        mission_gated=self.declare_parameter('mission_gated',True).value
        self.allow_end=not mission_gated
        self.expected_code = 'START' if mission_gated else ''
        if mission_gated:
            self.create_subscription(String,'/mission_state',self.mission_state_cb,
                                     QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(Bool,'/qr_end_enabled',lambda m:setattr(self,'allow_end',m.data),
                                     QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))

        reliability = self.declare_parameter('image_reliability', 'best_effort').value
        policies = {'best_effort': ReliabilityPolicy.BEST_EFFORT,
                    'reliable': ReliabilityPolicy.RELIABLE}
        if reliability not in policies:
            raise ValueError('image_reliability must be best_effort or reliable')
        self.sub = self.create_subscription(
            Image, self.get_parameter("camera_topic").value, self.image_cb,
            QoSProfile(depth=1, reliability=policies[reliability]))
        self.qr_pub = self.create_publisher(String, "/qr_code", 10)
        self.debug_pub = self.create_publisher(
            Image, "/qr_code/debug_image", 1)

        self.save_dir = os.path.expanduser(self.get_parameter("save_dir").value)
        os.makedirs(self.save_dir, exist_ok=True)

        self.get_logger().info(
            f"QR scanner ready. Camera: {self.get_parameter('camera_topic').value}, "
            f"captures saved to {self.save_dir}")

    def image_cb(self, msg: Image):
        self.image_received_at = time.monotonic()
        self.image_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.image_count += 1
        if pyzbar is None:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"cv_bridge conversion failed: {e}")
            return

        decoded = self.decode(frame)
        if decoded is not None:
            self.decoded_count += 1
            code, pts = decoded
            self._on_code(frame, code, pts)
        elif self.current_code:
            # lost sight of the code
            self.current_code = ""
            self.stable_count = 0

        if self.get_parameter("publish_debug_image").value:
            try:
                self.debug_pub.publish(self.bridge.cv2_to_imgmsg(frame, encoding="bgr8"))
            except Exception:
                pass

    def mission_state_cb(self, msg):
        try:
            event = json.loads(msg.data)
            if event['state'] in ('BOOT_WAIT', 'FIELD_ALIGNED', 'WAIT_START', 'START'):
                expected = 'START'
            else:
                expected = event.get('expected', '') if event['state'] == 'CONFIRM_QR' else ''
        except (TypeError, ValueError, KeyError):
            return
        if isinstance(expected, str) and expected != self.expected_code:
            self.expected_code = expected
            self.current_code = ''
            self.stable_count = 0

    def decode(self, frame):
        """Return (text, corner_points) of a valid QR code, or None."""
        expected = getattr(self,'expected_code','')

        def select(objects):
            for obj in objects:
                text = obj.data.decode('utf-8', errors='ignore').strip()
                if not CODE_PATTERN.fullmatch(text) or (text == 'END' and not getattr(self,'allow_end',True)):
                    continue
                if not expected or text == expected or (expected.endswith('_') and text.startswith(expected)):
                    return text, [(p.x, p.y) for p in obj.polygon]
            return None

        objects = pyzbar.decode(frame)
        result = select(objects)
        if result is not None or (objects and not expected):
            return result
        gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        binary = cv2.adaptiveThreshold(gray,255,cv2.ADAPTIVE_THRESH_GAUSSIAN_C,cv2.THRESH_BINARY,31,5)
        return select(pyzbar.decode(binary))

    def camera_info_cb(self,msg):
        if (all(math.isfinite(v) for v in list(msg.k)+list(msg.d))
                and msg.k[0]>0 and msg.k[4]>0 and msg.width>0 and msg.height>0
                and 0 <= msg.k[2] < msg.width and 0 <= msg.k[5] < msg.height):
            self.intrinsics=(msg.k[0],msg.k[4],msg.k[2],msg.k[5],msg.width,msg.height)
            self.distortion=list(msg.d);self.distortion_model=msg.distortion_model
        else:
            self.intrinsics=None

    def publish_status(self):
        age = None if self.image_received_at is None else time.monotonic()-self.image_received_at
        reason = ('NO_DECODER' if pyzbar is None else 'NO_IMAGE' if age is None or age > 1.
                  else 'READY_IDENTITY_ONLY' if self.identity_only
                  else 'CAMERA_CALIBRATION_REQUIRED' if self.intrinsics is None
                  else self.geometry_error or 'READY')
        self.status_pub.publish(String(data=json.dumps(dict(state=reason, image_age_s=age,
            calibrated=self.intrinsics is not None, last_code=self.current_code,
            image_stamp=self.image_stamp,
            stamp_age_s=self.get_clock().now().nanoseconds*1e-9-self.image_stamp,
            images=self.image_count, decoded=self.decoded_count, stable_frames=self.stable_count,
            expected=self.expected_code))))

    def _on_code(self, frame, code, pts):
        if code == self.current_code:
            self.stable_count += 1
        else:
            self.current_code = code
            self.stable_count = 1

        # Draw detection box on the frame
        pts = np.array(pts, dtype=np.int32)
        cv2.polylines(frame, [pts], True, (0, 255, 0), 3)
        cv2.putText(frame, code, (pts[0][0], pts[0][1] - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)

        required_frames = 1 if code == 'START' else self.get_parameter("stable_frames").value
        if self.stable_count >= required_frames:
            # Identification/evidence does not require metric camera calibration.
            self._report(code, frame)
            if getattr(self,'identity_only',False):
                self.observation_pub.publish(String(data=json.dumps(dict(
                    code=code, stamp=self.image_stamp, metric_valid=False))))
                return
            if self.get_parameter('require_camera_info').value and self.intrinsics is None:
                self.observation_pub.publish(String(data=json.dumps(dict(
                    code=code, stamp=self.image_stamp, metric_valid=False))))
                self.get_logger().warning('CAMERA_CALIBRATION_REQUIRED: QR decoded; metric docking unavailable',
                                          throttle_duration_sec=5.)
                return
            fx = frame.shape[1] / (2 * math.tan(self.get_parameter('horizontal_fov').value / 2))
            fy=fx;principal_x=frame.shape[1]/2;principal_y=frame.shape[0]/2
            if self.intrinsics is not None:
                ix,iy,px,py,w,h=self.intrinsics
                if self.get_parameter('require_camera_info').value and (w,h) != (frame.shape[1],frame.shape[0]):
                    self.geometry_error='CAMERA_RESOLUTION_MISMATCH'
                    self.observation_pub.publish(String(data=json.dumps(dict(
                        code=code, stamp=self.image_stamp, metric_valid=False))))
                    return
                fx=ix*frame.shape[1]/w;fy=iy*frame.shape[0]/h
                principal_x=px*frame.shape[1]/w;principal_y=py*frame.shape[0]/h
            matrix=np.array([[fx,0.,principal_x],[0.,fy,principal_y],[0.,0.,1.]])
            try:metric_pts=rectified_points(pts,matrix,self.distortion,self.distortion_model)
            except (ValueError,cv2.error) as exc:
                self.geometry_error='CAMERA_GEOMETRY_INVALID'
                self.observation_pub.publish(String(data=json.dumps(dict(
                    code=code, stamp=self.image_stamp, metric_valid=False))))
                self.get_logger().error('Camera calibration cannot produce QR geometry: '+str(exc),once=True)
                return
            self.geometry_error=''
            cx=float(np.mean(metric_pts[:,0]))
            bearing = -math.atan2(cx-principal_x, fx)
            # Decoder corners exclude the four-module quiet border. Recover
            # its physical code width (21 modules for these version-1 tags).
            width=float(np.max(metric_pts[:,0])-np.min(metric_pts[:,0]))
            size_key={'START':'start_tag_size_m','END':'end_tag_size_m'}.get(code,'tag_size_m')
            size=self.get_parameter(size_key).value * 21./29.
            depth=size*fx/max(width,1.)
            optical_y=(float(np.mean(metric_pts[:,1]))-principal_y)*depth/fy
            tilt=self.get_parameter('camera_pitch_up').value
            forward=math.cos(tilt)*depth+math.sin(tilt)*optical_y
            left=-(cx-principal_x)*depth/fx
            self.observation_pub.publish(String(data=json.dumps({'code': code, 'bearing': bearing, 'stamp': self.image_stamp,'forward':forward,'left':left})))

    def _report(self, code, frame):
        """Publish a new stable code once, and save the evidence files."""
        self.qr_pub.publish(String(data=code))
        if code in self.logged:
            return
        self.logged.add(code)
        self.get_logger().info(f"QR code decoded: {code}")

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        image_path = os.path.join(self.save_dir, f"{timestamp}_{code}.png")
        cv2.imwrite(image_path, frame)

        log_path = os.path.expanduser(self.get_parameter("log_file").value)
        os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
        with open(log_path, "a", encoding="utf-8") as f:
            f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')}  {code}\n")

        self.get_logger().info(f"Saved capture: {image_path}")


def main(args=None):
    rclpy.init(args=args)
    node = QrScannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok(): raise
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
