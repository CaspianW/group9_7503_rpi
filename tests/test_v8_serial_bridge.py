"""Offline regression tests for the v8 protocol and its ROS-facing bridge."""

import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch


def vector(x=0.0, y=0.0, z=0.0):
    return SimpleNamespace(x=x, y=y, z=z)


class Twist:
    def __init__(self, vx=0.0, vy=0.0, wz=0.0):
        self.linear = vector(vx, vy)
        self.angular = vector(z=wz)


class Odometry:
    def __init__(self):
        self.header = SimpleNamespace()
        self.pose = SimpleNamespace(
            pose=SimpleNamespace(position=vector(), orientation=SimpleNamespace()),
            covariance=[0.0] * 36,
        )
        self.twist = SimpleNamespace(twist=Twist(), covariance=[0.0] * 36)


class FakeNode:
    def __init__(self, name):
        self.parameters = {}
        self.messages = {}
        self.subscriptions = {}
        self.warnings = []

    def declare_parameter(self, name, default):
        self.parameters[name] = default

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def add_on_set_parameters_callback(self, callback):
        self.parameter_callback = callback

    def create_publisher(self, message_type, topic, depth):
        self.messages[topic] = []
        return SimpleNamespace(publish=self.messages[topic].append)

    def create_subscription(self, message_type, topic, callback, depth):
        self.subscriptions[topic] = callback

    def create_timer(self, *args, **kwargs):
        return None

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: 'test stamp'))

    def get_logger(self):
        return SimpleNamespace(warning=lambda message, **kwargs: self.warnings.append(message))


class SerialException(OSError):
    pass


class FakeSerial:
    def __init__(self, **options):
        self.options = options
        self.commands = []
        self.responses = bytearray()
        self.closed = False

    def open(self):
        self.closed = False

    def close(self):
        self.closed = True

    def write(self, payload):
        if self.closed:
            raise SerialException('serial port is closed')
        assert payload.endswith(b'\n')
        self.commands.append(payload[:-1].decode('ascii'))
        return len(payload)

    def read(self, count):
        result = bytes(self.responses[:count])
        del self.responses[:count]
        return result

    def reply(self, *lines):
        self.responses.extend(('\r\n'.join(lines) + '\r\n').encode('ascii'))


def load_bridge():
    def module(name, **attributes):
        result = ModuleType(name)
        vars(result).update(attributes)
        return result

    ros_and_serial = {
        'rclpy': module('rclpy'),
        'rclpy.node': module('rclpy.node', Node=FakeNode),
        'rclpy.clock': module(
            'rclpy.clock',
            Clock=lambda **kwargs: None,
            ClockType=SimpleNamespace(STEADY_TIME=0),
        ),
        'rclpy.executors': module('rclpy.executors', ExternalShutdownException=RuntimeError),
        'serial': module(
            'serial',
            Serial=FakeSerial,
            SerialException=SerialException,
            SerialTimeoutException=SerialException,
        ),
        'geometry_msgs.msg': module('geometry_msgs.msg', Twist=Twist),
        'nav_msgs.msg': module('nav_msgs.msg', Odometry=Odometry),
        'rcl_interfaces.msg': module('rcl_interfaces.msg', SetParametersResult=SimpleNamespace),
        'std_msgs.msg': module('std_msgs.msg', Bool=SimpleNamespace, Int32=SimpleNamespace,
                                 String=lambda **kwargs: SimpleNamespace(**kwargs)),
    }
    path = (Path(__file__).resolve().parents[1] / 'ros2_ws' / 'src' / 'jar_bringup' /
            'jar_bringup' / 'v8_serial_bridge.py')
    spec = importlib.util.spec_from_file_location('v8_bridge_under_test', path)
    bridge = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {**ros_and_serial, spec.name: bridge}):
        spec.loader.exec_module(bridge)
    return bridge


bridge = load_bridge()


class V8SerialBridgeTest(unittest.TestCase):
    motor = 'MOTOR,0,0,15,0,1,1,-1,-1,0.0,0.0,0.0,0.0'
    disabled = 'STATUS,0,0,1,0,25.0'

    def setUp(self):
        self.now = 100.0
        timer = patch.object(bridge.time, 'monotonic', side_effect=lambda: self.now)
        timer.start()
        self.addCleanup(timer.stop)
        self.node = bridge.V8SerialBridge()
        self.tick()
        self.link = self.node.link
        self.assertEqual(self.link.port, bridge.DEFAULT_PORT)
        self.assertEqual(self.link.options['baudrate'], 921600)
        self.assertTrue(self.link.options['exclusive'])

    def tick(self, elapsed=0.055):
        self.now += elapsed
        self.node.tick()

    def wait_stop(self):
        for _ in range(30):
            if 'STOP' in self.link.commands:
                return
            self.tick()
        self.fail('bridge did not send its initial STOP')

    def status(self, line=None, motor=None, elapsed=0.055):
        self.link.reply(line or self.disabled, motor or self.motor)
        self.tick(elapsed)

    def start_session(self):
        self.wait_stop()
        self.link.reply('OK,STOP')
        self.status()
        self.assertTrue(self.node.status.drive_ready)

    def velocity(self, vx=0.1, vy=0.0, wz=0.0):
        self.node.subscriptions['/cmd_vel'](Twist(vx, vy, wz))

    def lift(self, angle):
        self.node.subscriptions['/lifter_command'](SimpleNamespace(data=angle))

    def arm(self):
        self.velocity()
        self.tick()
        self.assertIn('E,1', self.link.commands)
        self.link.reply('OK,E')
        self.status('STATUS,1,0,1,0,25.0')
        self.assertIn('V,0.1000,0.0000,0.0000', self.link.commands)

    def test_requested_speed_reaches_serial_without_extra_clamp(self):
        self.start_session(); self.arm()
        for command in [(1.2,0.,0.),(-1.2,0.,0.),(0.,1.2,0.),(0.,-1.2,0.),
                        (0.,0.,1.6),(0.,0.,-1.6),(2.,-2.,3.)]:
            self.velocity(*command)
            self.status('STATUS,1,0,1,0,25.0')
            self.assertIn('V,'+','.join(f'{v:.4f}' for v in command),self.link.commands)

    def test_settled_angle_requires_firmware_drive_permission(self):
        motor = self.motor.split(',')[1:]
        for inhibited, state, fault, allowed in (
            ('0', '5', '0', True), ('1', '5', '0', False),
            ('0', '8', '0', False), ('0', '5', '3', False),
        ):
            sample = bridge.Status.parse(['0', inhibited, state, fault, '200'], motor)
            self.assertEqual(sample.drive_ready, allowed)

    def test_status_fields_and_wheel_order(self):
        sample = bridge.Status.parse(
            ['1', '0', '3', '0', '250.0'],
            '0,0,15,0,1,1,-1,-1,-0.205,-0.205,0.205,0.205'.split(','),
        )
        self.assertTrue(sample.drive_ready)
        self.assertEqual(sample.angle, 250.0)
        vx, vy, wz = bridge.body_velocity(sample.wheel_speeds)
        self.assertAlmostEqual(vx, 0.0)
        self.assertAlmostEqual(vy, 0.0)
        self.assertAlmostEqual(wz, 1.0)
        self.assertEqual(bridge.body_velocity((-.2, .2, .2, -.2)), (0.0, .2, 0.0))
        self.assertEqual(bridge.body_velocity((.1,) * 4), (.1, 0.0, 0.0))
        with self.assertRaises(ValueError):
            bridge.Status.parse(['0'] * 5, self.motor.split(',')[1:-1])
        with self.assertRaises(ValueError):
            bridge.Status.parse(['0'] * 5, (self.motor[:-3] + 'nan').split(',')[1:])

    def test_scales_change_pose_and_twist_independently(self):
        self.node.parameters.update(odom_scale_x=1.2, odom_scale_y=.8, odom_scale_yaw=1.5)
        for wheels, expected in [((.1,)*4, (.12, 0., 0.)),
                                 ((-.2, .2, .2, -.2), (0., .16, 0.)),
                                 ((-.205, -.205, .205, .205), (0., 0., 1.5))]:
            with self.subTest(wheels=wheels):
                self.node.x = self.node.y = self.node.yaw = 0.
                self.node.odom_at = self.now
                self.node.publish_odom(wheels, self.now+.1)
                msg = self.node.messages['/odom'][-1]
                self.assertAlmostEqual(msg.twist.twist.linear.x, expected[0])
                self.assertAlmostEqual(msg.twist.twist.linear.y, expected[1])
                self.assertAlmostEqual(msg.twist.twist.angular.z, expected[2])
                self.assertAlmostEqual(self.node.x, expected[0]*.1)
                self.assertAlmostEqual(self.node.y, expected[1]*.1)
                self.assertAlmostEqual(self.node.yaw, expected[2]*.1)

    def test_scale_validation_and_moving_rejection(self):
        self.start_session()
        for value in (.2, 1., 5.):
            self.assertTrue(self.node.validate_scales([
                SimpleNamespace(name='odom_scale_x', value=value)]).successful)
        for value in (0., -.1, 5.1, float('nan'), float('inf'), True, '1'):
            self.assertFalse(self.node.validate_scales([
                SimpleNamespace(name='odom_scale_x', value=value)]).successful)
        self.velocity()
        self.assertFalse(self.node.validate_scales([
            SimpleNamespace(name='odom_scale_yaw', value=1.1)]).successful)
        self.velocity(0.)
        self.status(motor='MOTOR,0,0,15,0,1,1,-1,-1,.01,.01,.01,.01')
        self.assertFalse(self.node.validate_scales([
            SimpleNamespace(name='odom_scale_y', value=1.1)]).successful)

    def test_handshake_discards_commands_from_before_first_status(self):
        self.velocity()
        self.lift(60)
        self.wait_stop()
        self.link.reply(self.disabled, self.motor)
        self.tick()
        self.assertIsNone(self.node.status)
        self.start_session()
        self.assertFalse(any(cmd.startswith(('E,', 'V,', 'A,')) for cmd in self.link.commands))
        self.arm()
        self.assertEqual(self.node.messages['/odom'][-1].child_frame_id, 'base_link')

    def test_command_expiry_disables_base_without_holding_lift(self):
        self.start_session()
        self.arm()
        start = len(self.link.commands)
        self.status('STATUS,1,0,1,0,25.0', elapsed=bridge.COMMAND_TIMEOUT)
        sent = self.link.commands[start:]
        self.assertIn('E,0', sent)
        self.assertNotIn('STOP', sent)
        self.assertFalse(any(cmd.startswith('V,') for cmd in sent))

    def test_unexpected_disable_discards_cached_twist(self):
        self.start_session()
        self.arm()
        start = len(self.link.commands)
        self.status()
        self.assertIsNone(self.node.velocity)
        self.assertFalse(any(cmd.startswith(('E,1', 'V,')) for cmd in self.link.commands[start:]))

    def test_lift_waits_for_ack_and_settled_angle_and_ignores_zero_twist(self):
        self.start_session()
        self.arm()
        start = len(self.link.commands)
        feedback = self.node.messages['/lifter_state']
        initial_count = len(feedback)
        self.lift(20)
        self.tick()
        self.assertEqual(self.link.commands[start:start + 2], ['E,0', 'A,20'])
        self.velocity(0.0)
        self.status('STATUS,0,1,8,0,115.0')
        self.status('STATUS,0,1,5,0,20.0')
        self.assertEqual(len(feedback), initial_count)
        self.link.reply('OK,A')
        self.status('STATUS,0,1,5,0,20.0')
        self.assertEqual(feedback[-1].data, 20)
        self.assertTrue(all(not msg.data for msg in self.node.messages['/lifter_feedback_verified']))
        self.assertNotIn('STOP', self.link.commands[start:])
        self.velocity()
        self.tick()
        intervening = self.link.commands[start + 2:]
        self.assertFalse(any(cmd.startswith(('E,1', 'V,')) for cmd in intervening))

    def test_lift_accepts_firmware_endpoints(self):
        self.start_session()
        self.lift(20)
        self.tick()
        self.assertIn('A,20', self.link.commands)
        self.link.reply('OK,A')
        self.status('STATUS,0,1,5,0,20.0')
        self.assertFalse(self.node.status.drive_ready)
        self.lift(160)
        self.tick()
        self.assertIn('A,160', self.link.commands)
        self.link.reply('OK,A')
        self.status('STATUS,0,0,1,0,160.0')
        self.assertEqual(self.node.messages['/lifter_state'][-1].data, 160)
        self.assertTrue(self.node.status.drive_ready)

    def test_out_of_range_lift_is_rejected(self):
        self.start_session()
        for angle in (-1, 0, 19, 161, 180, 250, 251):
            self.lift(angle)
        self.tick()
        self.assertFalse(any(cmd.startswith('A,') for cmd in self.link.commands))
        self.assertEqual(self.node.lift_command_seq, 0)

    def test_reboot_discards_pending_velocity_and_lift(self):
        self.start_session()
        self.lift(90)
        self.tick()
        self.assertIn('A,90', self.link.commands)
        start = len(self.link.commands)
        self.link.responses.extend(b'\xff\xff' + bridge.FIRMWARE_READY + b'\r\n')
        self.tick()
        self.assertIn('STOP', self.link.commands[start:])
        self.assertIsNone(self.node.lift_goal)
        self.assertIsNone(self.node.velocity)
        self.start_session()
        self.assertFalse(any(cmd.startswith(('E,1', 'V,', 'A,')) for cmd in self.link.commands[start:]))

    def last_status(self):
        return json.loads(self.node.messages['/v8_status'][-1].data)

    def test_lift_receipt_sequence_completes_only_after_settled_angle(self):
        self.start_session()
        before = self.last_status()
        self.assertEqual((before['lift_command_seq'], before['lift_completed_seq']), (0, 0))
        self.assertFalse(before['lift_pending'])
        self.lift(20)
        self.tick()
        self.assertIn('A,20', self.link.commands)
        self.status('STATUS,0,1,8,0,90.0')
        moving = self.last_status()
        self.assertEqual((moving['lift_command_seq'], moving['lift_completed_seq']), (1, 0))
        self.assertTrue(moving['lift_pending'])
        self.link.reply('OK,A')
        self.status('STATUS,0,0,3,0,20.0')
        self.status('STATUS,0,0,3,0,20.0')
        done = self.last_status()
        self.assertEqual((done['lift_command_seq'], done['lift_completed_seq']), (1, 1))
        self.assertFalse(done['lift_pending'])
        self.assertEqual(done['lift_session_id'], before['lift_session_id'])

    def test_rejected_lift_does_not_advance_sequence(self):
        self.start_session()
        self.lift(20)
        self.lift(160)  # busy: first request still pending
        self.tick()
        self.assertEqual(self.node.lift_command_seq, 1)
        self.assertEqual([c for c in self.link.commands if c.startswith('A,')], ['A,20'])

    def test_reboot_changes_session_and_never_completes_old_sequence(self):
        self.start_session()
        session = self.last_status()['lift_session_id']
        self.lift(90)
        self.tick()
        self.link.responses.extend(bridge.FIRMWARE_READY + b'\r\n')
        self.tick()
        self.start_session()
        after = self.last_status()
        self.assertNotEqual(after['lift_session_id'], session)
        self.assertEqual((after['lift_command_seq'], after['lift_completed_seq']), (1, 0))
        self.assertFalse(after['lift_pending'])

    def test_motor_fault_keeps_serial_and_records_following_details(self):
        self.start_session()
        self.arm()
        start = len(self.link.commands)
        self.link.reply('EVENT,MOTOR_FAULT', self.disabled,
                        'MOTOR,3,4,0,0,1,1,-1,-1,.01,.02,.03,0')
        self.tick()
        self.assertIn('STOP', self.link.commands[start:])
        self.assertFalse(self.link.closed)
        self.assertIsNone(self.node.velocity)
        state = json.loads(self.node.messages['/v8_status'][-1].data)
        self.assertEqual(state['motor_fault_detail'],
                         dict(code=3, wheel=4, reason='no_encoder_feedback'))
        self.assertEqual(state['motor_fault_wheel'], 4)
        self.assertEqual(state['wheel_speeds'], [.01, .02, .03, 0])
        start = len(self.link.commands)
        self.velocity(); self.lift(5)
        self.status()
        self.velocity(); self.lift(5); self.tick()
        self.assertFalse(any(c.startswith(('E,1', 'V,', 'A,'))
                             for c in self.link.commands[start:]))

    def test_motor_fault_split_response_and_reboot_keep_fault_latched(self):
        self.start_session(); self.arm()
        self.link.reply('EVENT,MOTOR_FAULT')
        self.tick()
        self.assertFalse(self.link.closed)
        self.status(motor='MOTOR,4,2,0,0,1,1,-1,-1,0,0,0,0')
        self.assertEqual(self.node.motor_fault_detail['code'], 4)
        self.link.reply(bridge.FIRMWARE_READY.decode())
        self.tick(); self.start_session()
        start = len(self.link.commands)
        self.velocity(); self.lift(5); self.tick()
        self.assertFalse(any(c.startswith(('E,1', 'V,', 'A,'))
                             for c in self.link.commands[start:]))
        self.assertEqual(self.node.motor_fault_detail['wheel'], 2)

    def test_fault_status_without_event_also_stops(self):
        self.start_session(); self.arm()
        self.status(motor='MOTOR,5,1,0,0,1,1,-1,-1,0,0,0,0')
        self.assertIn('STOP', self.link.commands)
        self.assertEqual(self.node.motor_fault_detail['reason'], 'control_loop_overrun')
        self.assertFalse(self.link.closed)

    def test_fault_without_details_is_reported_before_odom_timeout(self):
        self.start_session(); self.arm()
        self.link.reply('EVENT,MOTOR_FAULT')
        self.tick(); self.tick(.16)
        state = json.loads(self.node.messages['/v8_status'][-1].data)
        self.assertTrue(state['motor_fault_latched'])
        self.assertIsNone(state['motor_fault_detail']['code'])
        self.assertIsNone(state['motor_fault_detail']['wheel'])
        self.tick(bridge.STATUS_TIMEOUT)
        self.tick(1.1)
        self.link = self.node.link
        self.start_session()
        self.velocity(); self.tick()
        self.assertFalse(any(c.startswith(('E,1', 'V,')) for c in self.link.commands))

    def test_stale_status_stops_and_closes_serial_port(self):
        self.start_session()
        self.arm()
        self.tick(bridge.STATUS_TIMEOUT + 0.01)
        self.assertEqual(self.link.commands[-1], 'STOP')
        self.assertTrue(self.link.closed)
        self.assertIsNone(self.node.link)


if __name__ == '__main__':
    unittest.main()
