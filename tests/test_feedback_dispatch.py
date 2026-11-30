"""Fresh sensor traffic must be dispatched before control freshness checks."""
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import sys
import pytest
pytest.importorskip('rclpy')
ROOT=Path(__file__).resolve().parents[1]
for p in ('jar_mission_control','jar_navigation'):sys.path.insert(0,str(ROOT/'ros2_ws/src'/p))
from jar_mission_control.mission_node import MissionNode,MissionError,odom_stale
import jar_mission_control.mission_node as module


def test_queued_live_odometry_is_serviced_in_one_control_cycle(monkeypatch):
    fake=NS(p={'game_duration_s':0.},game_start=None,odom=object(),odom_at=9.)
    pending=deque([lambda:None]*9+[lambda:setattr(fake,'odom_at',10.)]);calls=[]
    def dispatch(node,timeout_sec):
        calls.append(timeout_sec)
        if pending:pending.popleft()()
    monkeypatch.setattr(module.rclpy,'ok',lambda:True)
    monkeypatch.setattr(module.rclpy,'spin_once',dispatch)
    monkeypatch.setattr(module.time,'monotonic',lambda:10.)
    MissionNode.spin(fake)
    assert not odom_stale(fake)
    assert calls[0]==.025 and all(t==0. for t in calls[1:])
    assert len(calls)<=32


@pytest.mark.parametrize('fault',['motor_fault_reason','manual_requested'])
def test_queued_fault_interrupts_dispatch_before_more_work(monkeypatch,fault):
    fake=NS(p={'game_duration_s':0.},game_start=None)
    pending=deque([lambda:None,lambda:setattr(fake,fault,'injected fault'),lambda:pytest.fail('dispatch continued after fault')])
    monkeypatch.setattr(module.rclpy,'ok',lambda:True)
    monkeypatch.setattr(module.rclpy,'spin_once',lambda *a,**k:pending.popleft()())
    with pytest.raises(MissionError):MissionNode.spin(fake)


def test_missing_odometry_remains_stale_after_queue_drain(monkeypatch):
    fake=NS(p={'game_duration_s':0.},game_start=None,odom=object(),odom_at=9.)
    monkeypatch.setattr(module.rclpy,'ok',lambda:True)
    monkeypatch.setattr(module.rclpy,'spin_once',lambda *a,**k:None)
    monkeypatch.setattr(module.time,'monotonic',lambda:10.)
    MissionNode.spin(fake)
    assert odom_stale(fake)
