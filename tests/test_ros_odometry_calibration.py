"""ROS service/feedback integration with an isolated fake base; never hardware."""
import importlib.util
import math
from pathlib import Path
import threading
import unittest

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:
    rclpy = None

spec = importlib.util.spec_from_file_location(
    'ros_calibration_script', Path(__file__).resolve().parents[1]/'scripts/calibrate_odometry.py')
calibration = importlib.util.module_from_spec(spec)
spec.loader.exec_module(calibration)


@unittest.skipIf(rclpy is None, 'ROS 2 required')
class RosCalibrationTest(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.base = Node('v8_serial_bridge')
        for name in calibration.SCALES:
            self.base.declare_parameter(name, 1.)
        self.odom_pub = self.base.create_publisher(Odometry, '/odom', 10)
        self.status_pub = self.base.create_publisher(String, '/motion_status', 10)
        self.output_pub = self.base.create_publisher(Twist, '/cmd_vel', 10)
        self.command = Twist()
        self.base.create_subscription(Twist, '/cmd_vel_teleop', self.on_command, 10)
        self.pose = [2., 3., math.radians(170)]
        self.feedback = True
        self.blocked = False
        self.stalled = False
        self.base.create_timer(.02, self.tick)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.base)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()
        self.node = calibration.make_node()
        self.node.pump(.5)

    def tearDown(self):
        self.node.stop()
        self.node.destroy_node()
        self.executor.shutdown()
        self.thread.join(timeout=3)
        self.base.destroy_node()
        rclpy.shutdown()

    def on_command(self, command):
        self.command = command

    def tick(self):
        self.status_pub.publish(String(data='obstacle' if self.blocked else 'ready'))
        command = Twist() if self.blocked or self.stalled else self.command
        self.output_pub.publish(command)
        vx, vy, wz = command.linear.x, command.linear.y, command.angular.z
        # Four times real-time motion keeps this closed-loop test short.
        dt = .08
        yaw = self.pose[2] + wz*dt/2
        self.pose[0] += (vx*math.cos(yaw)-vy*math.sin(yaw))*dt
        self.pose[1] += (vx*math.sin(yaw)+vy*math.cos(yaw))*dt
        self.pose[2] += wz*dt
        if self.feedback:
            msg = Odometry()
            msg.header.stamp = self.base.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = self.pose[:2]
            msg.pose.pose.orientation.z = math.sin(self.pose[2]/2)
            msg.pose.pose.orientation.w = math.cos(self.pose[2]/2)
            msg.twist.twist = command
            self.odom_pub.publish(msg)

    def assert_stopped(self):
        self.assertEqual((self.command.linear.x, self.command.linear.y, self.command.angular.z), (0., 0., 0.))

    def test_three_axes_and_parameter_services(self):
        self.assertEqual(self.node.scales(), [1., 1., 1.])
        self.assertEqual(self.node.set_scales([1.1, .9, 1.2]), [1.1, .9, 1.2])
        for axis, direction in (('yaw', 1), ('x', 1), ('y', -1)):
            trial = {'status': 'aborted'}
            self.node.run_trial(axis, direction, trial)
            self.assertEqual(trial['status'], 'completed')
            target = math.pi if axis == 'yaw' else 1.
            self.assertAlmostEqual(direction*trial['odom_delta'][calibration.AXES.index(axis)], target, delta=.025)
            self.assert_stopped()

    def test_no_progress_aborts_and_stops(self):
        self.stalled = True
        trial = {'status': 'aborted'}
        with self.assertRaisesRegex(RuntimeError, '无进展'):
            self.node.run_trial('x', 1, trial)
        self.assertEqual(trial['status'], 'aborted')
        self.assert_stopped()

    def test_lost_feedback_and_obstacle_abort(self):
        self.feedback = False
        with self.assertRaisesRegex(RuntimeError, '里程计失联'):
            self.node.run_trial('x', 1, {'status': 'aborted'})
        self.assert_stopped()
        self.feedback = True
        self.blocked = True
        with self.assertRaisesRegex(RuntimeError, 'obstacle'):
            self.node.run_trial('yaw', 1, {'status': 'aborted'})
        self.assert_stopped()


if __name__ == '__main__':
    unittest.main()
