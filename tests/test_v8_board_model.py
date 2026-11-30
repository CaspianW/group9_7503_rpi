"""Unit tests for the v8 board model.  No ROS, no pty, no Gazebo."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ros2_ws', 'src', 'jar_gazebo'))

from jar_gazebo.v8_board_model import (  # noqa: E402
    BoardModel, Metrology, Nvs, body_to_wheels, spread_scale, wheels_to_body)


def integrate(model_speeds, dt):
    """What v8_serial_bridge.publish_odom() does with four wheel speeds."""
    vx, vy, wz = wheels_to_body(model_speeds)
    return vx * dt, vy * dt, wz * dt


def ready_board(**metrology):
    board = BoardModel(Metrology(**metrology), Nvs(''), enabled_mask=0b1111)
    board.boot()
    board.feed('STOP', 0.0)
    return board


def status_of(board, now=0.2):
    status, motor = board.feed('STATUS', now)
    assert status.startswith('STATUS,') and motor.startswith('MOTOR,')
    return status.split(','), motor.split(',')


def test_geometry_matches_production_bridge():
    for velocity in [(0.1, 0, 0), (0, 0.05, 0), (0, 0, 0.4), (0.2, -0.1, 0.3)]:
        wheels = body_to_wheels(*velocity)
        assert max(abs(a - b) for a, b in zip(velocity, wheels_to_body(wheels))) < 1e-12


def test_boot_and_stop_handshake_gate_everything():
    board = BoardModel()
    assert board.boot() == ('READY,YAHBOOM_ESP32_CONTROL,8',)
    assert board.feed('STATUS', 0.1) == ()       # bridge ignores pre-STOP traffic
    assert board.feed('STOP', 0.1) == ('OK,STOP',)
    assert board.feed('STATUS', 0.2)[0].startswith('STATUS,')


def test_field_counts_match_bridge_parser():
    board = ready_board()
    status, motor = status_of(board)
    assert len(status) == 6                    # name + 5 fields
    assert len(motor) == 13                    # name + 12 fields, 4 speeds
    assert int(status[4]) == 0                 # lift_fault
    assert int(motor[3]) == 15                 # calibrated_mask
    assert [float(v) for v in motor[9:]] == [0.0] * 4


def test_uncalibrated_board_never_enables_the_base():
    board = BoardModel()                       # fresh board, empty NVS
    board.boot()
    board.feed('STOP', 0.0)
    status, motor = status_of(board)
    assert int(status[1]) == 0                 # enabled
    assert int(motor[3]) == 0                  # calibrated_mask
    assert board.feed('E,1', 0.3) == ('OK,E',)
    assert board.enabled is False
    assert board.feed('V,0.1,0,0', 0.4) == ('ERR,NOT_ENABLED',)


def test_calibration_is_persisted_and_a_reflash_wipes_it(tmp_path):
    path = str(tmp_path / 'nvs.json')
    board = BoardModel(Metrology(), Nvs(path))
    board.boot()
    board.feed('STOP', 0.0)
    now = 0.1
    for wheel in range(1, 5):
        assert board.feed(f'CAL,{wheel},50', now) == ('OK,CAL_STARTED',)
        now += 0.5
        lines = board.poll(now)
        assert lines and lines[0].startswith('CAL_RESULT,')
        now += 0.1
    assert board.feed('SAVE_CAL', now) == ('OK,SAVE_CAL',)
    assert board.nvs.mask == 0b1111
    # power cycle: calibration survives
    again = BoardModel(Metrology(), Nvs(path))
    assert again.nvs.calibrated
    # full reflash: it does not
    again.nvs.wipe()
    assert BoardModel(Metrology(), Nvs(path)).nvs.mask == 0


def test_slip_makes_odometry_over_report_distance():
    board = ready_board(slip=0.05)
    board.feed('E,1', 0.3)
    dt = 0.05
    travelled = 0.0
    reported = 0.0
    for step in range(200):
        now = 0.4 + step * dt
        board.feed('V,0.1,0,0', now)
        board.step((0.1, 0.0, 0.0), dt, now)
        board.feed('STATUS', now + 0.001)
        wheels = [float(v) for v in board.feed('STATUS', now + 0.002)[1].split(',')[9:]]
        travelled += 0.1 * dt
        reported += integrate(wheels, dt)[0]
    assert reported > travelled * 1.04        # ~5% over, as a slipping base does
    assert reported < travelled * 1.07


def test_per_wheel_scale_spread_turns_straight_motion_into_yaw_drift():
    board = ready_board(wheel_scale=spread_scale(1.0, 0.06))
    board.feed('E,1', 0.3)
    board.step((0.1, 0.0, 0.0), 0.05, 0.4)
    _, motor = status_of(board)
    wheels = [float(v) for v in motor[9:]]
    _, _, wz = wheels_to_body(wheels)
    assert abs(wz) > 1e-4                     # no straight-line illusion left


def test_quantisation_and_noise_are_applied_to_reported_speeds():
    board = ready_board(quantum=0.002, noise_sigma=0.0, seed=3)
    board.feed('E,1', 0.3)
    board.step((0.103, 0.0, 0.0), 0.05, 0.4)
    _, motor = status_of(board)
    for value in (float(v) for v in motor[9:]):
        assert abs(value / 0.002 - round(value / 0.002)) < 1e-6


def test_latency_reports_an_older_sample():
    board = ready_board(latency=0.1)
    board.feed('E,1', 0.3)
    board.step((0.0, 0.0, 0.0), 0.05, 0.40)
    board.step((0.30, 0.0, 0.0), 0.05, 0.45)
    _, motor = status_of(board, now=0.46)
    assert abs(float(motor[9])) < 1e-6        # still the stopped sample
    _, motor = status_of(board, now=0.60)
    assert abs(float(motor[9])) > 0.2         # the moving sample arrives late


def test_sample_and_hold_repeats_the_previous_frame():
    board = ready_board(hold=2)
    board.feed('E,1', 0.3)
    board.step((0.0, 0.0, 0.0), 0.05, 0.4)
    first = [float(v) for v in status_of(board, 0.41)[1][9:]]
    board.step((0.20, 0.0, 0.0), 0.05, 0.45)
    held = [float(v) for v in status_of(board, 0.46)[1][9:]]
    assert held == first


def test_actuator_lag_and_command_watchdog():
    board = ready_board(lag_tau=0.1)
    board.feed('E,1', 0.3)
    board.feed('V,0.2,0,0', 0.31)
    board.step((0.0, 0.0, 0.0), 0.01, 0.32)
    assert 0.0 < board.actuated[0] < 0.2
    for step in range(100):
        now = 0.33 + step * 0.01
        if step % 10 == 0:                    # the bridge re-sends V at 20 Hz
            board.feed('V,0.2,0,0', now)
        board.step((0.0, 0.0, 0.0), 0.01, now)
    assert abs(board.actuated[0] - 0.2) < 1e-3
    # 0.15 s without a V command: the firmware drops the setpoint and the
    # base coasts to a stop
    for step in range(60):
        board.step((0.0, 0.0, 0.0), 0.01, 1.60 + step * 0.01)
    assert board.actuated[0] < 0.01


def test_lift_interlock_and_settled_state():
    board = ready_board()
    board.step((0.0, 0.0, 0.0), 0.05, 0.3)
    board.feed('E,1', 0.3)
    assert board.enabled
    assert board.feed('A,25', 0.31) == ('OK,A',)
    assert board.enabled is False
    now = 0.32
    while now < 4.6:
        now += 0.05
        board.poll(now)
    assert board.lift_state == 3              # raised to 25
    assert board.angle == 25
    assert board.feed('E,1', 5.0) == ('OK,E',)
    assert board.enabled


def test_angle_is_clamped_by_the_protocol():
    board = ready_board()
    board.feed('E,1', 0.3)
    assert board.feed('A,300', 0.31) == ('ERR,BAD_ARGUMENT',)


def test_one_shot_calibration_runs_the_four_wheels_in_sequence(tmp_path):
    path = str(tmp_path / 'nvs.json')
    board = BoardModel(Metrology(cal_seconds=0.2), Nvs(path))
    board.boot()
    board.feed('STOP', 0.0)
    assert board.request_calibration(0.1) is True
    now, results = 0.1, []
    while now < 2.0:
        now += 0.05
        results.extend(board.poll(now))
    wheels = [line.split(',')[1] for line in results if line.startswith('CAL_RESULT,')]
    assert wheels == ['1', '2', '3', '4']
    assert board.nvs.mask == 0b1111
    assert BoardModel(Metrology(), Nvs(path)).nvs.mask == 0b1111   # saved


def test_calibration_is_refused_while_the_base_moves():
    board = ready_board()
    board.step((0.1, 0.0, 0.0), 0.05, 0.3)
    assert board.request_calibration(0.4) is False


def test_metrology_validation_rejects_nonsense():
    for bad in [dict(slip=1.5), dict(quantum=-1), dict(latency=-0.1),
                dict(wheel_scale=(1.0, 1.0, 1.0)), dict(hold=-1)]:
        try:
            Metrology(**bad).validated()
        except ValueError:
            continue
        raise AssertionError(f'{bad} should not validate')


if __name__ == '__main__':
    import tempfile
    from pathlib import Path

    failures = 0
    for name, function in sorted(globals().items()):
        if not name.startswith('test_') or not callable(function):
            continue
        try:
            if function.__code__.co_argcount:
                with tempfile.TemporaryDirectory() as folder:
                    function(Path(folder))
            else:
                function()
            print(f'PASS {name}')
        except Exception as error:            # noqa: BLE001 - test harness
            failures += 1
            print(f'FAIL {name}: {error!r}')
    raise SystemExit(1 if failures else 0)
