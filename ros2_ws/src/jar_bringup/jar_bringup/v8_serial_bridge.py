"""Connect the ROS base interfaces to Yahboom v8's line-based serial port."""

import math
import time
import uuid
from dataclasses import dataclass
import json

import rclpy
import serial
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Int32, String


DEFAULT_PORT = (
    '/dev/serial/by-id/'
    'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
)
STATUS_PERIOD = 0.05
STATUS_TIMEOUT = 0.30
SYNC_TIMEOUT = 2.0
STOP_RETRY_PERIOD = 0.25
COMMAND_TIMEOUT = 0.15
MAX_ANGLE = 250  # STATUS 回报角度的合理性检查范围
# 固件 v8_s3 config.h：LIFTER_RAISED_ANGLE_DEG=20（抬升）、LIFTER_LOWERED_ANGLE_DEG=160（下降）。
# 固件对 20..160 以外的 A 指令回 ERR,A_RANGE，而本桥把任何 ERR 当串口故障断开重连，
# 所以范围外的升降指令在桥里直接拒绝，不发给固件。
LIFT_MIN_ANGLE = 20
LIFT_MAX_ANGLE = 160
LIFT_TIMEOUT = 7.5
ODOM_SCALES = ('odom_scale_x', 'odom_scale_y', 'odom_scale_yaw')
FIRMWARE_READY = b'READY,YAHBOOM_ESP32_CONTROL,8'
MOTOR_FAULT_REASONS = {
    1: 'pwm_driver_error', 2: 'calibration_feedback_invalid',
    3: 'no_encoder_feedback', 4: 'reverse_encoder_feedback',
    5: 'control_loop_overrun', 6: 'unexpected_calibration_wheel_motion',
}


@dataclass(frozen=True)
class Status:
    enabled: int
    inhibited: int
    lift_state: int
    lift_fault: int
    angle: float
    motor_fault: int
    motor_fault_wheel: int
    calibrated_mask: int
    calibrating: int
    wheel_speeds: tuple

    @classmethod
    def parse(cls, status, motor):
        if len(status) != 5 or len(motor) != 12:
            raise ValueError('Incorrect STATUS/MOTOR field count')
        sample = cls(
            *map(int, status[:4]), float(status[4]),
            int(motor[0]), int(motor[1]), int(motor[2]), int(motor[3]),
            tuple(map(float, motor[8:])),
        )
        if (sample.enabled not in (0, 1) or sample.inhibited not in (0, 1)
                or sample.calibrating not in (0, 1) or not 0 <= sample.angle <= MAX_ANGLE
                or not all(math.isfinite(speed) for speed in sample.wheel_speeds)):
            raise ValueError('Invalid STATUS/MOTOR values')
        return sample

    @property
    def encoders_ready(self):
        return self.calibrated_mask == 15 and not self.motor_fault and not self.calibrating

    @property
    def drive_ready(self):
        return (self.encoders_ready and not self.inhibited and not self.lift_fault
                and self.lift_state in (0, 1, 3, 5))


def valid_odom_scale(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value) and 0.2 <= value <= 5.0)


def body_velocity(wheels):
    # Firmware MOTOR fields are signed m/s in logical wheel order.
    fl, rl, fr, rr = wheels
    return (
        (fl + rl + fr + rr) / 4,
        (-fl + rl + fr - rr) / 4,
        (-fl - rl + fr + rr) / (4 * (0.0870 + 0.0755)),
    )


class V8SerialBridge(Node):
    def __init__(self):
        super().__init__('v8_serial_bridge')
        self.declare_parameter('serial_dev', DEFAULT_PORT)
        self.declare_parameter('serial_baud', 921600)
        self.port = self.get_parameter('serial_dev').value
        self.baud = self.get_parameter('serial_baud').value
        for name in ODOM_SCALES:
            self.declare_parameter(name, 1.0)
            value = self.get_parameter(name).value
            if not valid_odom_scale(value):
                raise ValueError(f'{name} must be finite and between 0.2 and 5.0')

        self.link = None
        self.receive_buffer = bytearray()
        self.reconnect_at = 0.0
        self.started_at = 0.0
        self.last_stop = 0.0
        self.last_poll = 0.0
        self.estop = False
        self.stop_pending = False
        self.motor_fault_detail = None
        self.motor_fault_at = None
        self.motor_fault_reported = False
        self.clear_pending = False
        self.last_clear_at = 0.0
        self.motor_diagnostics = {}
        self.x = self.y = self.yaw = 0.0
        # 升降回执：固件协议没有序号，由本桥生成。序号跨重连单调递增；
        # 会话标识在每次串口(重)连接或固件重启时更换，旧指令因此不会被误认完成。
        self.lift_command_seq = 0
        self.lift_completed_seq = 0
        self.lift_session_id = None
        self.reset_session()
        self.add_on_set_parameters_callback(self.validate_scales)

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.lift_pub = self.create_publisher(Int32, '/lifter_state', 10)
        self.verified_pub = self.create_publisher(Bool, '/lifter_feedback_verified', 10)
        self.status_pub = self.create_publisher(String, '/v8_status', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_velocity, 1)
        self.create_subscription(Int32, '/lifter_command', self.on_lift, 1)
        self.create_subscription(Bool, '/emergency_stop', self.on_estop, 1)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.025, self.tick, clock=steady)

    def validate_scales(self, parameters):
        for parameter in parameters:
            if parameter.name not in ODOM_SCALES:
                continue
            if not valid_odom_scale(parameter.value):
                return SetParametersResult(successful=False, reason='Odometry scale must be between 0.2 and 5.0')
            if (self.velocity is not None or (self.status is not None
                    and any(abs(v) > 0.005 for v in self.status.wheel_speeds))):
                return SetParametersResult(successful=False, reason='Stop the base before changing odometry scales')
        return SetParametersResult(successful=True)

    def reset_session(self):
        self.stop_acknowledged = False
        self.status_fields = None
        self.status = None
        self.status_at = None
        self.odom_at = None
        self.velocity = None
        self.enable_requested = False
        self.enable_ack = False
        self.armed = False
        self.motor_fault_detail = None
        self.motor_fault_at = None
        self.motor_fault_reported = False
        self.clear_pending = False
        self.lift_request = None
        self.lift_goal = None
        self.lift_acknowledged = False
        self.settled_angle = None
        self.lift_request_seq = None
        self.lift_goal_seq = None
        self.lift_session_id = uuid.uuid4().hex[:12]

    def send(self, command):
        data = (command + '\n').encode('ascii')
        if self.link.write(data) != len(data):
            raise serial.SerialTimeoutException('Incomplete v8 serial write')

    def synchronize(self, now):
        self.reset_session()
        self.started_at = now
        self.last_stop = now
        self.send('STOP')

    def connect(self, now):
        link = serial.Serial(
            baudrate=self.baud, timeout=0, write_timeout=0.05, exclusive=True,
        )
        link.port = self.port
        link.open()
        self.link = link
        self.receive_buffer.clear()
        self.synchronize(now)

    def disconnect(self, now):
        if self.link is not None:
            try:
                self.send('STOP')
            except (OSError, serial.SerialException):
                pass
            try:
                self.link.close()
            except OSError:
                pass
            self.link = None
        self.reset_session()
        self.reconnect_at = now + 1.0

    def on_estop(self, message):
        if message.data:
            self.stop_pending = True
            self.velocity = self.lift_request = self.lift_request_seq = None
        else:
            self.motor_fault_detail = None
            self.motor_fault_reported = False
            self.clear_pending = True
        self.estop = message.data

    def status_is_fresh(self, now):
        return self.status_at is not None and now - self.status_at < STATUS_TIMEOUT

    def on_velocity(self, message):
        now = time.monotonic()
        values = (message.linear.x, message.linear.y, message.angular.z)
        if (self.estop or self.stop_pending
                or not self.status_is_fresh(now)
                or not self.status.drive_ready or self.lift_request is not None
                or self.lift_goal is not None or not all(map(math.isfinite, values))):
            self.velocity = None
            return
        command = values
        self.velocity = (now, command) if any(round(value, 4) for value in command) else None

    def on_lift(self, message):
        if not LIFT_MIN_ANGLE <= message.data <= LIFT_MAX_ANGLE:
            self.get_logger().warning(
                f'Lift angle must be an integer from {LIFT_MIN_ANGLE} (raised) to {LIFT_MAX_ANGLE} (lowered)')
            return
        if (self.estop or self.stop_pending
                or not self.status_is_fresh(time.monotonic())
                or self.status.calibrating or self.status.lift_fault
                or self.status.lift_state in (2, 4, 7, 8)
                or self.lift_goal is not None or self.lift_request is not None):
            self.get_logger().warning('Lift command rejected while the bridge or lift is busy')
            return
        self.lift_request = message.data
        self.lift_command_seq += 1
        self.lift_request_seq = self.lift_command_seq
        self.velocity = None

    def receive(self, now):
        self.receive_buffer.extend(self.link.read(4096))
        while (end := self.receive_buffer.find(b'\n')) >= 0:
            raw = bytes(self.receive_buffer[:end]).strip()
            del self.receive_buffer[:end + 1]
            if raw.endswith(FIRMWARE_READY):
                self.receive_buffer.clear()
                self.synchronize(now)
                return
            self.on_line(raw.decode('ascii', errors='replace'), now)
        if len(self.receive_buffer) > 4096:
            raise serial.SerialException('Unterminated v8 response')

    def on_line(self, line, now):
        if line == 'EVENT,MOTOR_FAULT':
            self.latch_motor_fault(now)
            return
        if line == 'OK,STOP':
            self.stop_acknowledged = True
        if not self.stop_acknowledged and self.motor_fault_detail is None:
            return
        if line == 'OK,E':
            self.enable_ack = True
        elif line in ('ERR,NOT_ENABLED', 'ERR,NOT_READY_OR_INHIBITED'):
            self.armed = False
            self.enable_requested = False
            self.enable_ack = False
            if line == 'ERR,NOT_READY_OR_INHIBITED':
                self.get_logger().warning('v8 firmware reported NOT_READY_OR_INHIBITED', throttle_duration_sec=2.0)
        elif line.startswith('ERR,A_') or line.startswith('ERR,L_'):
            self.lift_goal = None
            self.lift_acknowledged = False
            self.get_logger().warning(f'v8 lift error (ignored, link kept): {line}', throttle_duration_sec=2.0)
        elif line.startswith('ERR,'):
            self.get_logger().warning(f'v8 firmware error (ignored, link kept): {line}', throttle_duration_sec=2.0)
        if line == 'OK,A' and self.lift_goal is not None:
            self.lift_acknowledged = True

        name, *fields = line.split(',')
        if name in ('PWM_APPLIED', 'MOTOR_TARGET', 'MOTOR_AVG', 'MOTOR_SAMPLE',
                    'MOTOR_START', 'MOTOR_RESTARTS'):
            self.motor_diagnostics[name] = dict(line=line, received_at=now)
        previous_status = self.status_fields
        self.status_fields = fields if name == 'STATUS' else None
        if name != 'MOTOR' or previous_status is None:
            return
        try:
            sample = Status.parse(previous_status, fields)
        except ValueError:
            return
        if self.armed and not sample.enabled:
            # A watchdog stop or reset invalidates the cached Twist.
            self.velocity = None
            self.armed = False
            self.enable_requested = False
        self.status, self.status_at = sample, now
        if sample.motor_fault:
            self.latch_motor_fault(now, sample)
        else:
            self.motor_fault_detail = None
            self.motor_fault_at = None
            self.motor_fault_reported = False
        self.publish_feedback(sample, now)

    def latch_motor_fault(self, now, sample=None):
        first = self.motor_fault_detail is None
        if first:
            self.motor_fault_detail = dict(code=None, wheel=None, reason='details_unavailable')
            self.motor_fault_at = now
        if sample is not None and self.motor_fault_detail['code'] is None:
            self.motor_fault_detail = dict(code=sample.motor_fault,
                wheel=sample.motor_fault_wheel,
                reason=MOTOR_FAULT_REASONS.get(sample.motor_fault, 'unknown'))
            self.get_logger().warning('Motor fault (auto-clearing): '+json.dumps(self.motor_fault_detail))
        self.velocity = None
        self.enable_requested = self.enable_ack = self.armed = False
        self.clear_pending = True
        if first:
            self.send('STOP')

    def publish_feedback(self, sample, now):
        self.status_pub.publish(String(data=json.dumps({
            'enabled': sample.enabled, 'inhibited': sample.inhibited,
            'lift_state': sample.lift_state, 'lift_fault': sample.lift_fault,
            'angle': sample.angle, 'motor_fault': sample.motor_fault,
            'motor_fault_wheel': sample.motor_fault_wheel,
            'motor_fault_latched': self.motor_fault_detail is not None,
            'motor_fault_detail': self.motor_fault_detail,
            'wheel_speeds': sample.wheel_speeds,
            'motor_diagnostics': self.motor_diagnostics,
            'calibrated_mask': sample.calibrated_mask, 'calibrating': sample.calibrating,
            'drive_ready': sample.drive_ready and self.motor_fault_detail is None, 'armed': self.armed,
            'enable_ack': self.enable_ack,
            'lift_session_id': self.lift_session_id,
            'lift_command_seq': self.lift_command_seq,
            'lift_completed_seq': self.lift_completed_seq,
            'lift_pending': self.lift_request is not None or self.lift_goal is not None})))
        if self.motor_fault_detail is not None:
            self.motor_fault_reported = True
        if sample.encoders_ready:
            self.publish_odom(sample.wheel_speeds, now)
        else:
            self.odom_at = None

        self.verified_pub.publish(Bool(data=False))
        if sample.lift_fault or sample.lift_state not in (1, 3, 5):
            self.settled_angle = None
            return
        if self.lift_goal is not None:
            angle, _ = self.lift_goal
            if not self.lift_acknowledged or sample.angle != angle:
                return
            self.lift_goal = None
            self.settled_angle = angle
            if self.lift_goal_seq is not None:
                self.lift_completed_seq = self.lift_goal_seq
                self.lift_goal_seq = None
        elif sample.lift_state in (1, 3):
            self.settled_angle = int(sample.angle)
        if self.settled_angle == sample.angle:
            self.lift_pub.publish(Int32(data=self.settled_angle))

    def publish_odom(self, wheels, now):
        vx, vy, wz = body_velocity(wheels)
        vx *= self.get_parameter('odom_scale_x').value
        vy *= self.get_parameter('odom_scale_y').value
        wz *= self.get_parameter('odom_scale_yaw').value
        if self.odom_at is not None:
            dt = now - self.odom_at
            if 0 < dt < STATUS_TIMEOUT:
                mid = self.yaw + wz * dt / 2
                self.x += (vx * math.cos(mid) - vy * math.sin(mid)) * dt
                self.y += (vx * math.sin(mid) + vy * math.cos(mid)) * dt
                self.yaw = math.remainder(self.yaw + wz * dt, 2 * math.pi)
        self.odom_at = now

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        odom.pose.covariance[0], odom.pose.covariance[7], odom.pose.covariance[35] = .0025, .0025, .01
        odom.twist.covariance[0], odom.twist.covariance[7], odom.twist.covariance[35] = .01, .01, .02
        self.odom_pub.publish(odom)

    def disarm(self):
        if self.enable_requested or self.armed:
            self.send('E,0')
        self.enable_requested = self.armed = self.enable_ack = False
        self.velocity = None

    def tick(self):
        now = time.monotonic()
        try:
            if (self.motor_fault_detail is not None and not self.motor_fault_reported
                    and now - self.motor_fault_at >= .15):
                self.status_pub.publish(String(data=json.dumps(dict(
                    motor_fault_latched=True, motor_fault_detail=self.motor_fault_detail,
                    drive_ready=False, armed=False))))
                self.motor_fault_reported = True
            if self.link is None:
                if now >= self.reconnect_at:
                    self.connect(now)
                return
            self.receive(now)
            if self.stop_pending:
                self.synchronize(now)
                self.stop_pending = False
            if self.status_at is None:
                if now - self.started_at >= SYNC_TIMEOUT:
                    raise serial.SerialException('No v8 response to STOP/STATUS handshake')
            elif not self.status_is_fresh(now):
                raise serial.SerialException('No fresh v8 STATUS/MOTOR response')
            if not self.stop_acknowledged:
                if now - self.last_stop >= STOP_RETRY_PERIOD:
                    self.last_stop = now
                    self.send('STOP')
                return

            if self.lift_goal is not None and now >= self.lift_goal[1]:
                self.get_logger().warning('Lift settle timeout (cleared without disconnecting)')
                self.lift_goal = None
                self.lift_acknowledged = False
            if (self.status_is_fresh(now) and not self.status.calibrating
                    and (self.clear_pending or self.status.motor_fault)
                    and now - self.last_clear_at >= 0.4):
                self.last_clear_at = now
                self.clear_pending = False
                self.disarm()
                self.send('STOP')
                self.send('CLEAR')
            if (self.status_is_fresh(now) and not self.status.calibrating
                    and self.status.lift_fault and now - self.last_clear_at >= 0.4):
                self.last_clear_at = now
                self.send('L,3')
            if (not self.estop and self.status_is_fresh(now) and self.lift_request is not None):
                if (self.status.calibrating or self.status.lift_fault
                        or self.status.lift_state in (2, 4, 7, 8)):
                    self.get_logger().warning('Lift busy/fault; dropping pending lift request without disconnecting')
                    self.lift_request = self.lift_request_seq = None
                else:
                    self.disarm()
                    angle, self.lift_request = self.lift_request, None
                    self.lift_goal_seq, self.lift_request_seq = self.lift_request_seq, None
                    self.settled_angle = None
                    self.lift_acknowledged = False
                    self.lift_goal = (angle, now + LIFT_TIMEOUT)
                    self.send(f'A,{angle}')

            if now - self.last_poll >= STATUS_PERIOD:
                self.last_poll = now
                self.drive(now)
                self.send('STATUS')
        except (OSError, serial.SerialException) as error:
            self.get_logger().warning(f'v8 serial {self.port}: {error}', throttle_duration_sec=5.0)
            self.disconnect(now)

    def drive(self, now):
        if (self.estop
                or not self.status_is_fresh(now) or not self.status.drive_ready
                or self.lift_goal is not None or self.velocity is None
                or now - self.velocity[0] >= COMMAND_TIMEOUT):
            self.disarm()
            return
        if not self.enable_requested:
            self.send('E,1')
            self.enable_requested = True
            self.enable_ack = False
            return
        if not self.enable_ack:
            # The firmware answers V with ERR,NOT_ENABLED until it has accepted
            # E,1, so wait for OK,E instead of racing the enable.
            return
        if self.status.enabled:
            self.armed = True
            vx, vy, wz = self.velocity[1]
            self.send(f'V,{vx:.4f},{vy:.4f},{wz:.4f}')


def main(args=None):
    rclpy.init(args=args)
    node = V8SerialBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.disconnect(time.monotonic())
        node.destroy_node()
        rclpy.try_shutdown()
