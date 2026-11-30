#!/usr/bin/env python3
"""Interactive physical v8 odometry calibration through motion_supervisor."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time
import uuid


SCALES = ('odom_scale_x', 'odom_scale_y', 'odom_scale_yaw')
AXES = ('x', 'y', 'yaw')


def checked_scale(value):
    value = float(value)
    if not math.isfinite(value) or not 0.2 <= value <= 5.0:
        raise ValueError('系数必须在 0.2–5.0 之间，且为有限数值')
    return value


def displacement(start, end):
    """Endpoint translation in the initial body frame; yaw is already unwrapped."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return (c * dx + s * dy, -s * dx + c * dy, end[2] - start[2])


def suggested_scale(scale, measured, odom):
    if not all(math.isfinite(v) for v in (scale, measured, odom)) or measured * odom <= 0:
        raise ValueError('实测值应为沿本轮动作方向的正数，里程计方向必须正确')
    return checked_scale(scale * measured / odom)


def write_json(path, data):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def write_yaml(path, scales):
    text = 'v8_serial_bridge:\n  ros__parameters:\n'
    text += ''.join(f'    {name}: {checked_scale(value)}\n' for name, value in zip(SCALES, scales))
    temporary = path.with_suffix('.yaml.tmp')
    temporary.write_text(text, encoding='utf-8')
    temporary.replace(path)


def final_evidence(trials, scales):
    result = {}
    for axis in AXES:
        matching = [t for t in trials if t['axis'] == axis and t['status'] == 'completed'
                    and t['scales'] == list(scales) and t.get('accepted')]
        if not matching:
            raise ValueError(f'{axis} 尚无当前三项系数下经你确认的实测记录，请运行并确认')
        result[axis] = matching[-1]
    return result


def make_node():
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rcl_interfaces.srv import GetParameters, SetParametersAtomically
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Bool, String

    class CalibrationNode(Node):
        def __init__(self):
            super().__init__('odom_calibration')
            self.command = Twist()
            self.pose = None
            self.last_yaw = None
            self.odom_at = self.status_at = self.stamp = None
            self.motion_status = ''
            self.fault = None
            self.moving = False
            self.stationary = False
            self.velocity_pub = self.create_publisher(Twist, '/cmd_vel_teleop', 1)
            self.owner_pub = self.create_publisher(Bool, '/teleop_active', 1)
            self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
            self.create_subscription(String, '/motion_status', self.on_status, 10)
            self.create_subscription(Bool, '/emergency_stop', self.on_estop, 10)
            self.create_timer(0.05, self.publish)
            self.get_client = self.create_client(GetParameters, '/v8_serial_bridge/get_parameters')
            self.set_client = self.create_client(SetParametersAtomically, '/v8_serial_bridge/set_parameters_atomically')

        def publish(self):
            self.owner_pub.publish(Bool(data=True))
            self.velocity_pub.publish(self.command)

        def on_estop(self, message):
            if message.data:
                self.fault = 'emergency_stop'
                self.command = Twist()

        def on_status(self, message):
            self.motion_status = message.data
            self.status_at = time.monotonic()

        def on_odom(self, message):
            p, q = message.pose.pose.position, message.pose.pose.orientation
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            values = (p.x, p.y, q.x, q.y, q.z, q.w)
            if not all(math.isfinite(v) for v in values) or sum(v*v for v in values[2:]) < 0.5:
                self.fault = 'invalid_odometry'
                return
            if self.stamp is not None and stamp <= self.stamp:
                if self.moving:
                    self.fault = 'odometry_timestamp_not_increasing'
                return
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            unwrapped = yaw if self.pose is None else self.pose[2] + math.remainder(yaw-self.last_yaw, 2*math.pi)
            if self.moving and self.pose is not None:
                if (math.hypot(p.x-self.pose[0], p.y-self.pose[1]) > 0.15
                        or abs(unwrapped-self.pose[2]) > 0.3):
                    self.fault = 'odometry_jump_or_reset'
            self.pose = (p.x, p.y, unwrapped)
            self.last_yaw, self.stamp, self.odom_at = yaw, stamp, time.monotonic()
            v = message.twist.twist
            self.stationary = all(math.isfinite(x) and abs(x) < limit for x, limit in
                                  ((v.linear.x, .005), (v.linear.y, .005), (v.angular.z, .02)))

        def pump(self, seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=.02)

        def check_feedback(self):
            now = time.monotonic()
            if self.fault:
                raise RuntimeError(self.fault)
            if self.odom_at is None or now-self.odom_at > .4:
                raise RuntimeError('里程计失联或时间戳停止')
            if self.status_at is None or now-self.status_at > .5:
                raise RuntimeError('motion_supervisor 失联')

        def stop(self):
            self.command = Twist()
            self.publish()
            self.pump(.5)

        def service(self, client, request):
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError('未找到 v8 参数服务，请先启动更新后的 bringup')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=3)
            if not future.done():
                raise RuntimeError('参数服务超时；请重新读取系数核对状态')
            return future.result()

        def scales(self):
            response = self.service(self.get_client, GetParameters.Request(names=list(SCALES)))
            if len(response.values) != 3 or any(v.type != 3 for v in response.values):
                raise RuntimeError('桥接未提供三个 double 标定参数，请先更新并重启桥接')
            return [checked_scale(v.double_value) for v in response.values]

        def set_scales(self, values):
            self.stop()
            self.check_feedback()
            if not self.stationary:
                raise RuntimeError('轮速未停止，不能修改系数')
            parameters = [Parameter(name, value=checked_scale(v)).to_parameter_msg()
                          for name, v in zip(SCALES, values)]
            response = self.service(self.set_client, SetParametersAtomically.Request(parameters=parameters))
            if not response.result.successful:
                raise RuntimeError(response.result.reason)
            return self.scales()

        def run_trial(self, axis, direction, trial):
            index = AXES.index(axis)
            target = math.pi if axis == 'yaw' else 1.0
            tolerance = math.radians(.5) if axis == 'yaw' else .003
            maximum = .25 if axis == 'yaw' else .06
            minimum = .05 if axis == 'yaw' else .015
            self.fault = None
            self.stop()
            self.check_feedback()
            if (self.count_publishers('/cmd_vel_teleop') != 1
                    or self.count_publishers('/odom') != 1
                    or self.count_publishers('/cmd_vel') != 1):
                raise RuntimeError('请关闭其他遥控程序，并确保 /odom、/cmd_vel 各只有一个发布者')
            if not self.stationary or self.motion_status != 'ready':
                raise RuntimeError('底盘未就绪或未停止：' + self.motion_status)
            start = self.pose
            trial['start_pose'] = list(start)
            trial['target'] = direction * target
            self.moving = True
            started = last_progress_at = time.monotonic()
            last_progress = 0.0
            try:
                while rclpy.ok():
                    self.pump(.025)
                    self.check_feedback()
                    if self.motion_status != 'ready':
                        raise RuntimeError('运动保护停车：' + self.motion_status)
                    delta = displacement(start, self.pose)
                    progress = direction * delta[index]
                    if progress >= target-tolerance:
                        break
                    if progress < -.03:
                        raise RuntimeError('里程计运动方向与命令相反')
                    if axis != 'yaw' and (abs(delta[2]) > .3 or abs(delta[1-index]) > .2):
                        raise RuntimeError('平移偏航或交叉方向偏移过大，不能仅靠比例系数修正')
                    if axis == 'yaw' and math.hypot(*delta[:2]) > .2:
                        raise RuntimeError('旋转时中心平移超过 0.2 m')
                    now = time.monotonic()
                    if progress > last_progress + .003:
                        last_progress, last_progress_at = progress, now
                    if now-last_progress_at > 3 or now-started > 120:
                        raise RuntimeError('里程计无进展或本轮超时')
                    speed = direction * min(maximum, max(minimum, (target-progress)*.7))
                    self.command = Twist()
                    if axis == 'yaw':
                        self.command.angular.z = speed
                    else:
                        setattr(self.command.linear, axis, speed)
                else:
                    raise RuntimeError('ROS 已关闭')
                self.stop()
                self.check_feedback()
                if not self.stationary:
                    raise RuntimeError('停止命令后轮速仍未归零')
                trial['status'] = 'completed'
            finally:
                self.stop()
                self.moving = False
                trial['elapsed_s'] = time.monotonic()-started
                trial['odom_delta'] = list(displacement(start, self.pose))
                trial['motion_status'] = self.motion_status

    return CalibrationNode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path.home()/'.config/jackandros/odom_calibration')
    args = parser.parse_args()
    import rclpy
    rclpy.init(args=[])
    node = make_node()
    session = args.output.expanduser()/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    session.mkdir(parents=True, exist_ok=False)
    trials = []
    print('记录目录：', session)
    print('系数增大 → 同样的里程计目标对应更短的实车行程。Ctrl+C 停车并退出。')
    print('命令：x/y/yaw [正负方向 + 或 -]；set x|y|yaw 系数；show；final；quit')
    try:
        node.stop()
        scales = node.scales()
        print('当前系数 x/y/yaw：', scales)
        while True:
            try:
                words = input('标定> ').strip().split()
                if not words:
                    continue
                if words == ['quit']:
                    break
                if words == ['show']:
                    print(dict(zip(AXES, node.scales())))
                elif len(words) == 3 and words[0] == 'set' and words[1] in AXES:
                    scales = node.scales()
                    scales[AXES.index(words[1])] = checked_scale(words[2])
                    scales = node.set_scales(scales)
                    write_yaml(session/'candidate.yaml', scales)
                    print('已应用并保存候选系数：', scales)
                elif words == ['final']:
                    scales = node.scales()
                    evidence = final_evidence(trials, scales)
                    write_json(session/'final.json', dict(scales=dict(zip(SCALES, scales)), evidence=evidence))
                    write_yaml(session/'final.yaml', scales)
                    print('最终结果：', session/'final.json', '\n启动参数文件：', session/'final.yaml')
                elif words[0] in AXES and len(words) <= 2 and (len(words) == 1 or words[1] in ('+', '-')):
                    axis = words[0]
                    direction = -1 if len(words) == 2 and words[1] == '-' else 1
                    scales = node.scales()
                    print(f'本轮 {axis} 方向 {direction:+d}，目标 {"180°" if axis == "yaw" else "1 m"}，系数 {scales}')
                    if input('现场已准备好，输入 go 开始：').strip() != 'go':
                        continue
                    trial = dict(id=uuid.uuid4().hex, time=datetime.now(timezone.utc).isoformat(),
                                 axis=axis, direction=direction, scales=list(scales), status='aborted')
                    path = session/(trial['id']+'.json')
                    write_json(path, trial)
                    try:
                        node.run_trial(axis, direction, trial)
                        if node.scales() != scales:
                            trial['status'] = 'aborted'
                            raise RuntimeError('本轮系数被外部修改，结果作废')
                    except (RuntimeError, KeyboardInterrupt) as error:
                        trial['status'] = 'aborted'
                        trial['error'] = str(error) or 'keyboard_interrupt'
                        raise
                    finally:
                        write_json(path, trial)
                        trials.append(trial)
                    delta = trial['odom_delta']
                    print(f'停车后里程计：前进 {delta[0]:.4f} m，横移 {delta[1]:.4f} m，转角 {math.degrees(delta[2]):.3f}°')
                    raw = input('输入沿动作方向实测距离(m)或角度(°)，留空跳过：').strip()
                    if raw:
                        measured = float(raw)
                        if not math.isfinite(measured) or measured <= 0:
                            raise ValueError('实测量必须是有限正数')
                        measured_si = math.radians(measured) if axis == 'yaw' else measured
                        trial['measured'] = measured
                        trial['unit'] = 'deg' if axis == 'yaw' else 'm'
                        write_json(path, trial)
                        index = AXES.index(axis)
                        suggestion = suggested_scale(scales[index], measured_si, direction*delta[index])
                        trial['suggested_scale'] = suggestion
                        print(f'建议系数 {suggestion:.6f}；用 set {axis} 数值 手动采用并复测。')
                        trial['accepted'] = input('本轮实测已达到你的要求？输入 yes 确认：').strip() == 'yes'
                        write_json(path, trial)
                else:
                    print('命令格式错误；例如 yaw、x、y -、set y 0.95、final')
            except (ValueError, RuntimeError) as error:
                print('未完成：', error)
    except (KeyboardInterrupt, EOFError):
        print('\n已请求停车；未确认的记录不会写入最终结果。')
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
