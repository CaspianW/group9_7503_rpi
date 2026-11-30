"""Exercise the actual recovery method without a ROS installation."""
import ast
from pathlib import Path
from types import SimpleNamespace
import math
import pytest


def recovery():
    path = Path(__file__).resolve().parents[1]/'ros2_ws/src/jar_navigation/jar_navigation/auto_mapper.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef))
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'recover_obstacle')
    scope = {'Twist': lambda: SimpleNamespace(), 'RuntimeError': RuntimeError}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), scope)
    return scope['recover_obstacle']


def test_non_obstacle_does_not_trigger_motion():
    for status in ('ready', 'emergency_stop', 'sensor_timeout', 'profile_invalid'):
        robot = SimpleNamespace(status=status)
        assert recovery()(robot) is False


def test_exhausted_recovery_stops_command():
    robot = SimpleNamespace(status='obstacle', recovery_count=3, command='moving')
    with pytest.raises(RuntimeError, match='exhausted'):
        recovery()(robot)
    assert robot.command != 'moving'



def test_recovery_requires_observed_forward_sector_too():
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/jar_navigation'))
    from jar_navigation.safety import translation_observed
    ranges = [float('nan')]*360
    assert not translation_observed(ranges, -math.pi, math.pi/180, .03, 0., check_forward=True)
    assert translation_observed([1.]*360, -math.pi, math.pi/180, .03, 0., check_forward=True)
