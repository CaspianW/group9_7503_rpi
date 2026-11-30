#!/usr/bin/env python3
"""Start an already prepared session, with a bounded wait and real response code."""
import rclpy
from std_srvs.srv import Trigger


def request_start(node, timeout=10.):
    client = node.create_client(Trigger, '/mission/start')
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError('没有预热会话；先运行 prepare_online.sh，或直接运行 start_mission.sh')
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        future.cancel()
        raise RuntimeError('开始指令超时；请检查预热终端')
    response = future.result()
    if not response.success:
        raise RuntimeError(response.message)
    return response.message


def main():
    rclpy.init()
    node = rclpy.create_node('begin_mission')
    try:
        print('[已开始] '+request_start(node))
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        print('[未开始] '+(str(exc) or '已取消'))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
