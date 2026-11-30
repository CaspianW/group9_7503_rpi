from pathlib import Path
import sys
from unittest.mock import Mock
from types import SimpleNamespace
import pytest
pytest.importorskip('rclpy')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from terminal_remote import Controls, MOVES


@pytest.mark.parametrize('failure',[None,'unavailable','rejected','timeout','readback'])
def test_teleop_disables_obstacles_and_checks_confirmation(monkeypatch,failure):
    import terminal_remote as module
    client=Mock()
    client.wait_for_services.return_value=failure!='unavailable'
    setting=Mock()
    setting.done.return_value=failure!='timeout'
    setting.result.return_value=SimpleNamespace(results=[SimpleNamespace(successful=failure!='rejected')])
    reading=Mock()
    reading.done.return_value=True
    reading.result.return_value=SimpleNamespace(values=[SimpleNamespace(bool_value=failure!='readback')])
    client.set_parameters.return_value=setting
    client.get_parameters.return_value=reading
    monkeypatch.setattr(module,'AsyncParameterClient',lambda *args:client)
    monkeypatch.setattr(module.rclpy,'spin_until_future_complete',Mock())
    if failure:
        with pytest.raises(RuntimeError):module.configure_teleop(Mock())
    else:
        module.configure_teleop(Mock())
        parameter=client.set_parameters.call_args.args[0][0]
        assert parameter.name=='teleop_no_obstacle_check' and parameter.value is True
        client.get_parameters.assert_called_once_with(['teleop_no_obstacle_check'])


def test_busy_and_fault_feedback_is_visible_without_spamming(capsys):
    c=controls()
    busy=SimpleNamespace(data='{"lift_state":8}')
    c.base_status(busy);c.base_status(busy)
    assert capsys.readouterr().out.count('升降忙')==1
    c.base_status(SimpleNamespace(data='{"drive_ready":true}'))
    assert '底盘就绪' in capsys.readouterr().out
    c.base_status(SimpleNamespace(data='{"motor_fault":3}'))
    assert '电机故障' in capsys.readouterr().out
    c.base_status(SimpleNamespace(data='bad json'))
    c.base_status(SimpleNamespace(data='[]'))


def controls():
    node=Mock()
    node.create_publisher.side_effect=[Mock(),Mock(),Mock()]
    return Controls(node)


def test_opening_console_does_not_take_over():
    c=controls();c.tick(10.);c.stop()
    c.owner.publish.assert_not_called();c.velocity.publish.assert_not_called()


@pytest.mark.parametrize('key,expected',[
    ('w',(.5,0.,0.)),('s',(-.5,0.,0.)),('a',(0.,.5,0.)),
    ('d',(0.,-.5,0.)),('q',(0.,0.,.8)),('e',(0.,0.,-.8))])
def test_requested_teleop_speed(key,expected):
    c=controls();c.key(key,10.)
    cmd=c.velocity.publish.call_args.args[0]
    assert (cmd.linear.x,cmd.linear.y,cmd.angular.z)==expected


@pytest.mark.parametrize('key',list(MOVES))
def test_repeat_motion_expires_and_stop_is_immediate(key):
    c=controls();c.key(key,10.)
    m=c.velocity.publish.call_args.args[0]
    assert (m.linear.x,m.linear.y,m.angular.z)==MOVES[key]
    c.tick(10.26)
    m=c.velocity.publish.call_args.args[0]
    assert (m.linear.x,m.linear.y,m.angular.z)==(0.,0.,0.)
    c.key(key,11.);c.key('x',11.01)
    assert c.until==0.
    c.stop()


def test_lift_direction_and_repeat_debounce():
    c=controls();c.key('r',10.);c.key('r',10.1);c.key('r',10.2)
    assert c.lift.publish.call_count==1
    assert c.lift.publish.call_args.args[0].data==5
    c.key('f',10.3)
    assert c.lift.publish.call_args.args[0].data==180
    assert c.until==0.


def test_qr_prints_actual_content_without_repeating_each_frame(capsys):
    c=controls();m=Mock(data='RACKA_TEST')
    c.qr(m);c.qr(m)
    assert capsys.readouterr().out.count('RACKA_TEST')==1


@pytest.mark.parametrize('gated',[True,False])
def test_manual_scanner_does_not_change_mission_scanning_policy(gated,tmp_path):
    import rclpy
    src=Path(__file__).resolve().parents[1]/'ros2_ws/src/jar_qr_scanner'
    sys.path.insert(0,str(src))
    from jar_qr_scanner.qr_scanner_node import QrScannerNode
    rclpy.init(args=['--ros-args','-p','mission_gated:='+str(gated).lower(),
                    '-p','save_dir:='+str(tmp_path)])
    node=QrScannerNode()
    try:
        assert node.expected_code==('START' if gated else '')
        assert node.allow_end is (not gated)
    finally:
        node.destroy_node();rclpy.try_shutdown()
