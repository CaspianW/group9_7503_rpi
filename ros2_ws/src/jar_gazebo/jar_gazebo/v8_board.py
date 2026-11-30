"""v8 ESP32 board model on a Linux pty, wired into the Gazebo plant.

Replaces the ideal base of ``sim_field.launch.py``:

    Gazebo MecanumDrive /odom  ->  this node (board)  ->  pty  ->
    jar_bringup.v8_serial_bridge  ->  /odom  ->  motion_supervisor TF

The plant still runs in Gazebo, so /scan, the camera and collisions stay
physical; only the base boundary becomes the production one.  The board
reports *measured* wheel speeds with scale/slip/quantisation/latency, so the
resulting /odom drifts away from the Gazebo ground truth instead of being it.
"""

from __future__ import annotations

import math
import os
import struct
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .v8_board_model import BoardModel, Metrology, Nvs, spread_scale


class V8Board(Node):
    def __init__(self):
        super().__init__('v8_board')
        self.declare_parameter('device', '/tmp/jar_sil/v8_uart')
        self.declare_parameter('lidar_device', '')
        self.declare_parameter('nvs_file', '/tmp/jar_sil/nvs.json')
        self.declare_parameter('plant_odom_topic', '/sil/plant_odom')
        self.declare_parameter('actuated_topic', '/sil/actuated')
        self.declare_parameter('raw_scan_topic', '/sil/raw_scan')
        self.declare_parameter('boot_mask', -1)
        self.declare_parameter('wipe_nvs', False)
        self.declare_parameter('wheel_scale_spread', 0.0)
        self.declare_parameter('wheel_scale', 1.0)
        self.declare_parameter('slip', 0.0)
        self.declare_parameter('quantum', 0.0)
        self.declare_parameter('noise_sigma', 0.0)
        self.declare_parameter('latency', 0.0)
        self.declare_parameter('hold', 0)
        self.declare_parameter('lag_tau', 0.0)
        self.declare_parameter('deadband', 0.0)
        self.declare_parameter('status_jitter', 0.0)
        self.declare_parameter('seed', 0)
        self.declare_parameter('rtf_compensation', True)

        metrology = Metrology(
            wheel_scale=spread_scale(float(self.get_parameter('wheel_scale').value),
                                     float(self.get_parameter('wheel_scale_spread').value)),
            slip=float(self.get_parameter('slip').value),
            quantum=float(self.get_parameter('quantum').value),
            noise_sigma=float(self.get_parameter('noise_sigma').value),
            latency=float(self.get_parameter('latency').value),
            hold=int(self.get_parameter('hold').value),
            lag_tau=float(self.get_parameter('lag_tau').value),
            deadband=float(self.get_parameter('deadband').value),
            status_jitter=float(self.get_parameter('status_jitter').value),
            seed=int(self.get_parameter('seed').value),
        ).validated()

        nvs = Nvs(self.get_parameter('nvs_file').value)
        if bool(self.get_parameter('wipe_nvs').value):
            nvs.wipe()
        mask = int(self.get_parameter('boot_mask').value)
        self.board = BoardModel(metrology, nvs, None if mask < 0 else mask)
        if mask >= 0:
            self.board.nvs.save()

        self.device = self.get_parameter('device').value
        self.master, self.slave = os.openpty()
        os.set_blocking(self.master, False)
        os.makedirs(os.path.dirname(self.device) or '.', exist_ok=True)
        if os.path.islink(self.device) or os.path.exists(self.device):
            os.unlink(self.device)
        os.symlink(os.ttyname(self.slave), self.device)

        self.lidar_master = self.lidar_slave = None
        lidar_device = self.get_parameter('lidar_device').value
        if lidar_device:
            self.lidar_master, self.lidar_slave = os.openpty()
            tty.setraw(self.lidar_slave)
            os.set_blocking(self.lidar_master, False)
            if os.path.islink(lidar_device) or os.path.exists(lidar_device):
                os.unlink(lidar_device)
            os.symlink(os.ttyname(self.lidar_slave), lidar_device)
            self.create_subscription(LaserScan, self.get_parameter('raw_scan_topic').value,
                                     self.on_scan, qos_profile_sensor_data)

        self.plant = Twist()
        self.drop = False
        self.input_buffer = bytearray()
        self.output_buffer = bytearray()
        self.last_step = time.monotonic()
        self.wrote = 0
        self.rtf = 1.0
        self.clock_sim = None
        self.clock_wall = None

        self.actuated_pub = self.create_publisher(
            Twist, self.get_parameter('actuated_topic').value, 10)
        self.device_pub = self.create_publisher(
            String, '/sil/v8_device', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.device_pub.publish(String(data=self.device))
        self.create_subscription(Odometry, self.get_parameter('plant_odom_topic').value,
                                 self.on_plant, 10)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_service(Trigger, '/sil/wipe_nvs', self.on_wipe)
        self.create_service(Trigger, '/sil/calibrate', self.on_calibrate)
        self.create_subscription(String, '/sil/fault', self.on_fault, 10)

        for line in self.board.boot():
            self.queue(line)
        self.create_timer(0.005, self.on_serial)
        self.create_timer(0.01, self.on_step)
        self.create_timer(0.05, self.on_poll)
        self.get_logger().info(f'v8 board on pty {self.device} '
                               f'(mask={self.board.nvs.mask}, slip={metrology.slip}, '
                               f'scale={metrology.wheel_scale})')

    # ------------------------------------------------------------------ IO
    def on_plant(self, msg):
        self.plant = msg.twist.twist

    def on_clock(self, msg):
        """Track real-time factor.

        The production bridge integrates wheel speeds with a *wall* clock
        (time.monotonic) because on hardware that is the right time base.
        Inside Gazebo the plant advances in sim time, so a slow VM would make
        odometry over-report by 1/RTF.  Reporting wheel speeds per wall second
        (true speed x RTF) keeps the odometry distance honest while leaving
        every injected metrology error untouched.
        """
        sim = msg.clock.sec + msg.clock.nanosec * 1e-9
        wall = time.monotonic()
        if self.clock_sim is not None:
            elapsed = wall - self.clock_wall
            advanced = sim - self.clock_sim
            if elapsed > 0.05 and advanced >= 0.0:
                instant = min(3.0, max(0.02, advanced / elapsed))
                self.rtf += (instant - self.rtf) * 0.05
        self.clock_sim, self.clock_wall = sim, wall

    def on_serial(self):
        try:
            chunk = os.read(self.master, 4096)
        except BlockingIOError:
            chunk = b''
        except OSError:
            return
        if chunk:
            self.input_buffer.extend(chunk)
            while b'\n' in self.input_buffer:
                raw, _, rest = self.input_buffer.partition(b'\n')
                self.input_buffer = bytearray(rest)
                for line in self.board.feed(raw.decode('ascii', 'replace').strip(), time.monotonic()):
                    self.queue(line)
        self.flush()

    def queue(self, line):
        self.output_buffer.extend((line + '\n').encode('ascii'))
        if len(self.output_buffer) > 8192:
            # Nothing is draining the pty: keep the newest tail only.
            del self.output_buffer[:-2048]

    def flush(self):
        if self.drop or not self.output_buffer:
            return
        try:
            self.wrote = os.write(self.master, bytes(self.output_buffer))
        except BlockingIOError:
            return
        except OSError:
            self.output_buffer.clear()
            return
        del self.output_buffer[:self.wrote]

    def on_step(self):
        now = time.monotonic()
        dt = max(1e-4, min(0.1, now - self.last_step))
        self.last_step = now
        plant = (self.plant.linear.x, self.plant.linear.y, self.plant.angular.z)
        if bool(self.get_parameter('rtf_compensation').value) and self.clock_sim is not None:
            plant = tuple(value * self.rtf for value in plant)
        vx, vy, wz = self.board.step(plant, dt, now)
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = vx, vy, wz
        self.actuated_pub.publish(command)

    def on_poll(self):
        for line in self.board.poll(time.monotonic()):
            self.queue(line)
        self.flush()
        if self.clock_sim is not None and time.monotonic() - getattr(self, 'logged_at', 0.0) > 10.0:
            self.logged_at = time.monotonic()
            self.get_logger().info(f'plant rtf~{self.rtf:.2f} mask={self.board.nvs.mask}')

    # --------------------------------------------------------------- faults
    def on_wipe(self, request, response):
        """Full reflash: the calibration table in NVS is gone."""
        self.board.enabled = False
        self.board.nvs.wipe()
        self.board.nvs.save()
        response.success = True
        response.message = 'calibrated_mask=0'
        return response

    def on_calibrate(self, request, response):
        now = time.monotonic()
        if not self.board.request_calibration(now):
            response.success = False
            response.message = 'base is moving; stop it first'
            return response
        response.success = True
        response.message = 'calibrating four wheels, then saving to NVS'
        return response

    def on_fault(self, msg):
        words = msg.data.strip().split()
        for word in words:
            if word == 'drop':
                self.drop = True
            elif word == 'undrop':
                self.drop = False
            elif word == 'motor_fault':
                self.board.motor_fault, self.board.enabled = 1, False
            elif word == 'motor_ok':
                self.board.motor_fault = 0
            elif word == 'reset':
                self.board.enabled = False
                self.queue('READY,YAHBOOM_ESP32_CONTROL,8')
        self.get_logger().warning(f'fault injected: {msg.data}')

    # ---------------------------------------------------------------- lidar
    def on_scan(self, msg):
        """MS200 packed frames so the production driver can decode them."""
        if self.lidar_master is None:
            return
        points = sorted(((-math.degrees(msg.angle_min + i * msg.angle_increment) % 360, r)
                         for i, r in enumerate(msg.ranges)), key=lambda p: p[0])
        for start in range(0, len(points) - 11, 12):
            batch = points[start:start + 12]
            frame = bytearray(struct.pack('<BBHH', 0x54, 0x2c, 3600,
                                          round(batch[0][0] * 100) % 36000))
            for _, distance in batch:
                millimetres = round(distance * 1000) if math.isfinite(distance) and distance > 0 else 0
                frame.extend(struct.pack('<HB', min(65535, millimetres), 200))
            frame.extend(struct.pack('<HH', round(batch[-1][0] * 100) % 36000,
                                     int(time.monotonic() * 1000) % 30000))
            crc = 0
            for value in frame:
                crc ^= value
                for _ in range(8):
                    crc = ((crc << 1) ^ (0x4d if crc & 0x80 else 0)) & 255
            frame.append(crc)
            try:
                os.write(self.lidar_master, frame)
            except BlockingIOError:
                break


def main(args=None):
    rclpy.init(args=args)
    node = V8Board()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
