"""Exercise GUI commands and manual arbitration in a sourced ROS environment."""
import os
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
pytest.importorskip('rclpy')
import rclpy
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

src=Path(__file__).resolve().parents[1]/'ros2_ws/src'
for name in ('jar_bringup','jar_navigation'):
    sys.path.insert(0,str(src/name))
from jar_navigation.supervisor import Supervisor


def test_manual_obstacle_override_preserves_emergency_stop():
    cmd=Twist(); cmd.linear.x=.08
    scan=LaserScan(); scan.angle_min=0.; scan.angle_increment=.01
    scan.range_min=.01; scan.range_max=10.; scan.ranges=[.05]*30
    enabled=[False]
    fake=SimpleNamespace(clock_value=9.,now=lambda:10.,commands={'teleop':(cmd,10.)},source='teleop',
        estop=False,manual=True,manual_at=10.,scan_at=10.,odom_at=10.,scan=scan,
        mode='full',loaded=False,lx=.105,ly=0.,la=0.,pub=Mock(),status=Mock(),
        get_parameter=lambda name:SimpleNamespace(value=enabled[0]),rotation_map_status=Mock())
    Supervisor.tick(fake)
    assert fake.status.publish.call_args.args[0].data=='obstacle'
    enabled[0]=True
    Supervisor.tick(fake)
    assert fake.pub.publish.call_args.args[0].linear.x==pytest.approx(.08)
    fake.estop=True
    Supervisor.tick(fake)
    assert fake.status.publish.call_args.args[0].data=='emergency_stop'
    assert fake.pub.publish.call_args.args[0].linear.x==0.


def test_manual_takeover_holds_ownership_until_explicit_release():
    fake=SimpleNamespace(manual=False,now=lambda:10.,commands={'nav':object()},pub=Mock())
    Supervisor.on_manual(fake,Bool(data=True))
    assert fake.source=='teleop' and fake.manual and not fake.commands
    Supervisor.on_source(fake,String(data='nav'))
    assert fake.source=='teleop'
    Supervisor.on_manual(fake,Bool(data=False))
    assert fake.source=='stop' and not fake.manual
    assert fake.pub.publish.call_count==2


def test_manual_heartbeat_loss_stops_a_fresh_motion_command():
    command=Twist()
    command.linear.x=.08
    fake=SimpleNamespace(clock_value=9.,now=lambda:10.,commands={'teleop':(command,10.)},source='teleop',
        manual=True,manual_at=9.,estop=False,mode='full',pub=Mock(),status=Mock())
    Supervisor.tick(fake)
    assert fake.status.publish.call_args.args[0].data=='teleop_timeout'
    assert fake.pub.publish.call_args.args[0].linear.x==0.


def test_stalled_ros_clock_stops_even_fresh_commands():
    import time
    command = Twist(); command.linear.x = .08
    fake = SimpleNamespace(now=lambda:10., clock_value=10.,
        clock_changed_at=time.monotonic()-3., commands={'teleop':(command,10.)},
        source='teleop', estop=False, mode='full', pub=Mock(), status=Mock())
    Supervisor.tick(fake)
    assert fake.status.publish.call_args.args[0].data == 'sensor_timeout'
    assert fake.pub.publish.call_args.args[0].linear.x == 0.


@pytest.mark.skipif(not os.environ.get('DISPLAY'),reason='requires an X display')
def test_window_controls_motion_lift_and_focus_loss():
    from jar_bringup.remote_control import RemoteControl
    rclpy.init()
    node=RemoteControl()
    try:
        node.velocity=Mock()
        node.owner=Mock()
        node.lift=Mock()
        for key,field,expected in (('w','linear.x',.5),('s','linear.x',-.5),
                ('a','linear.y',.5),('d','linear.y',-.5),
                ('q','angular.z',.8),('e','angular.z',-.8)):
            node.keys.clear()
            node.press(key)
            node.tick()
            command=node.velocity.publish.call_args.args[0]
            part,axis=field.split('.')
            assert getattr(getattr(command,part),axis)==expected
        node.press('space')
        assert not node.keys
        node.move_lift(node.up)
        assert node.lift.publish.call_args.args[0].data==90
        node.move_lift(node.down)
        assert node.lift.publish.call_args.args[0].data==0
        node.release()
        assert not node.active and not node.owner.publish.call_args.args[0].data
        node.press('space')
        assert node.active and node.owner.publish.call_args.args[0].data
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.skipif(not os.environ.get('DISPLAY'),reason='requires an X display')
def test_o_launches_once_and_space_cancels(tmp_path, monkeypatch):
    import signal
    from jar_bringup.remote_control import RemoteControl
    entry=tmp_path/'start_mission.sh'; entry.write_text('#!/bin/bash\nexit 0\n')
    process=Mock(); process.poll.return_value=None
    popen=Mock(return_value=process)
    monkeypatch.setattr('jar_bringup.remote_control.subprocess.Popen',popen)
    rclpy.init()
    node=RemoteControl()
    try:
        node.mission_entry=str(entry)
        node.owner=Mock(); node.velocity=Mock()
        node.press('o'); node.press('o'); node.start_mission()
        assert popen.call_count==1
        assert popen.call_args.args[0]==['bash',str(entry)]
        assert not node.active
        node.press('space')
        assert node.active
        process.send_signal.assert_called_once_with(signal.SIGINT)
        process.poll.return_value=1; process.returncode=1
        node.tick()
        assert node.mission_process is None
        assert '未完成' in node.mission_status.get()
    finally:
        node.close(); node.destroy_node(); rclpy.try_shutdown()


@pytest.mark.skipif(not os.environ.get('DISPLAY') or sys.platform!='linux',reason='requires Linux/X display')
def test_o_runs_real_script_and_space_stops_it(tmp_path):
    import shlex
    import time
    from jar_bringup.remote_control import RemoteControl
    marker=tmp_path/'started'
    program=tmp_path/'task.py'
    program.write_text('from pathlib import Path\nimport time\nPath('+repr(str(marker))+').write_text("started")\ntime.sleep(60)\n')
    entry=tmp_path/'start_mission.sh'
    entry.write_text('#!/bin/bash\nexec '+shlex.quote(sys.executable)+' '+shlex.quote(str(program))+'\n')
    rclpy.init();node=RemoteControl()
    child=None
    try:
        node.mission_entry=str(entry)
        node.press('o');child=node.mission_process
        node.press('o')
        assert node.mission_process is child
        deadline=time.monotonic()+5
        while not marker.exists() and time.monotonic()<deadline:
            time.sleep(.02)
        assert marker.read_text()=='started'
        node.press('space')
        assert child.wait(timeout=5)!=0
        node.tick()
        assert node.mission_process is None and node.active
    finally:
        if child is not None and child.poll() is None:
            child.kill();child.wait()
        node.close();node.destroy_node();rclpy.try_shutdown()


def test_terminal_interrupt_of_remote_cancels_owned_mission(monkeypatch):
    import jar_bringup.remote_control as remote
    node=Mock();node.window.mainloop.side_effect=KeyboardInterrupt
    monkeypatch.setattr(remote,'RemoteControl',lambda:node)
    with pytest.raises(KeyboardInterrupt):
        remote.main()
    node.cancel_mission.assert_called_once()
    assert node.owner.publish.call_args.args[0].data is True
    node.destroy_node.assert_called_once()


@pytest.mark.skipif(not os.environ.get('DISPLAY'),reason='requires an X display')
@pytest.mark.parametrize('accepted',[True,False])
def test_o_reuses_prepared_session_without_spawning_process(monkeypatch,accepted):
    from concurrent.futures import Future
    from jar_bringup.remote_control import RemoteControl
    popen=Mock()
    monkeypatch.setattr('jar_bringup.remote_control.subprocess.Popen',popen)
    rclpy.init();node=RemoteControl()
    try:
        future=Future()
        node.start_client=Mock()
        node.start_client.service_is_ready.return_value=True
        node.start_client.call_async.return_value=future
        node.press('o');node.press('o');node.start_mission()
        node.start_client.call_async.assert_called_once()
        popen.assert_not_called()
        future.set_result(SimpleNamespace(success=accepted,message='test response'))
        node.tick()
        assert node.start_future is None
        assert node.mission_status.get().startswith('已开始：' if accepted else '未开始：')
        assert node.mission_button['state']=='normal'
    finally:
        node.close();node.destroy_node();rclpy.try_shutdown()


@pytest.mark.skipif(not os.environ.get('DISPLAY'),reason='requires an X display')
def test_prepared_start_timeout_reenables_button():
    from concurrent.futures import Future
    from jar_bringup.remote_control import RemoteControl
    rclpy.init();node=RemoteControl()
    try:
        future=Future()
        node.start_client=Mock()
        node.start_client.service_is_ready.return_value=True
        node.start_client.call_async.return_value=future
        node.press('o')
        node.start_deadline=0.
        node.tick()
        assert future.cancelled() and node.start_future is None
        assert '超时' in node.mission_status.get()
        assert node.mission_button['state']=='normal'
    finally:
        node.close();node.destroy_node();rclpy.try_shutdown()
