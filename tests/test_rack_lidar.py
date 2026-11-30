"""Check the docking estimate against sampled scans of rack legs."""

import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/jar_mission_control'))
from jar_mission_control.rack_lidar import fit_rack


def test_prior_uses_translation_and_turn_without_changing_rack():
    from jar_mission_control.rack_lidar import advance_rack_prior
    assert advance_rack_prior((.4,.02,.1),(0.,0.,0.),(.1,0.,0.)) == pytest.approx((.3,.02,.1))
    assert advance_rack_prior((.4,0.,0.),(1.,2.,0.),(1.,2.,math.pi/2)) == pytest.approx((0.,-.4,-math.pi/2))


@pytest.mark.parametrize('offset,accepted',[(.022,True),(.028,False)])
def test_coarse_dimensions_still_reject_inconsistent_legs(monkeypatch,offset,accepted):
    points=[(.44+x,y) for x in (-.075,.075) for y in (-.18-offset,.18+offset)]
    monkeypatch.setattr('jar_mission_control.rack_lidar.leg_candidates',lambda *args:points)
    args=(None,(.10819,-.0049,0.),(.44,0.,0.),.075,.18,.016)
    if accepted:
        assert fit_rack(*args,tracking=True,tolerance=.025) == pytest.approx((.44,0.,0.))
    else:
        with pytest.raises(ValueError):fit_rack(*args,tracking=True,tolerance=.025)


@pytest.mark.parametrize('offset,accepted',[(.014,True),(.018,False)])
def test_pair_gate_agrees_with_individual_leg_residual(monkeypatch,offset,accepted):
    points=[(.44+x,y) for x in (-.075,.075) for y in (-.18-offset,.18+offset)]
    monkeypatch.setattr('jar_mission_control.rack_lidar.leg_candidates',lambda *args:points)
    args=(None,(.10819,-.0049,0.),(.44,0.,0.),.075,.18,.016)
    if accepted:
        assert fit_rack(*args,tracking=True) == pytest.approx((.44,0.,0.))
    else:
        with pytest.raises(ValueError):
            fit_rack(*args,tracking=True)


def rack_centers(pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * i - s * j, y + s * i + c * j)
            for i in (-.057, .057) for j in (-.153, .153)]


def simulate_scan(centers, laser_pose, samples):
    lx, ly, heading = laser_pose
    increment = 2 * math.pi / samples
    ranges = []
    for i in range(samples):
        a = -math.pi + heading + i * increment
        c, s = math.cos(a), math.sin(a)
        hits = []
        for x, y in centers:
            projection = c * (x - lx) + s * (y - ly)
            offset = -s * (x - lx) + c * (y - ly)
            if abs(offset) < .008 and projection > 0:
                hits.append(projection - math.sqrt(.008 ** 2 - offset ** 2))
        ranges.append(min(hits, default=math.inf))
    return SimpleNamespace(ranges=ranges, angle_min=-math.pi, angle_increment=increment,
                           range_min=.03, range_max=8.)


@pytest.mark.parametrize('laser_pose,samples', [((.10819,-.0049,0.), 360),
                                                ((.10819,-.0049,math.pi/2), 450)])
@pytest.mark.parametrize('expected', [(.46,.036,-.11),(.43,-.025,.10),(.46,0.,0.)])
def test_docking_measured_even_when_survey_estimate_is_offset(expected, laser_pose, samples):
    points = rack_centers(expected) + [(.37, -.23), (.50, .21)]
    prior = (expected[0]+.05, expected[1]-.04, expected[2]+.06)
    scan = simulate_scan(points, laser_pose, samples)
    x, y, yaw = fit_rack(scan, laser_pose, prior)
    assert (x, y) == pytest.approx(expected[:2], abs=.005)
    assert yaw == pytest.approx(expected[2], abs=.025)


def test_missing_front_pair_cannot_be_confused_with_near_side():
    expected = (.46, 0., 0.)
    laser_pose = (.10819, -.0049, 0.)
    scan = simulate_scan(rack_centers(expected)[2:], laser_pose, 360)
    with pytest.raises(ValueError, match='three laser-visible'):
        fit_rack(scan, laser_pose, expected)


@pytest.mark.parametrize('visible', [slice(2), slice(2, 4)])
def test_near_rack_tracking_uses_either_fresh_transverse_pair(visible):
    pose = (.052, -.003, .032)
    laser = (.10819, -.0049, 0.)
    scan = simulate_scan(rack_centers(pose)[visible], laser, 360)
    result = fit_rack(scan, laser, (.063, -.004, .034), tracking=True)
    assert result[:2] == pytest.approx(pose[:2], abs=.004)
    assert result[2] == pytest.approx(pose[2], abs=.02)


def test_tracking_rejects_transverse_pair_inconsistent_with_last_measurement():
    laser = (.10819, -.0049, 0.)
    scan = simulate_scan(rack_centers((.24, 0., 0.))[:2], laser, 360)
    with pytest.raises(ValueError):
        fit_rack(scan, laser, (.12, .075, 0.), tracking=True)
