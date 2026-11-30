"""Measured self-mask geometry and deterministic odometry error in simulation."""
import math
from pathlib import Path
import sys

import pytest

SRC=Path(__file__).resolve().parents[1]/'ros2_ws/src'
for package in ('jar_gazebo','jar_navigation'):
    sys.path.insert(0,str(SRC/package))
from jar_gazebo.odom_drift import DriftProfile, drift_step
from jar_navigation.safety import SUPPORT_X, SUPPORT_Y, filter_ranges, swept_collision


@pytest.mark.parametrize('point,loaded,masked',[
    ((.14,.02),False,True),
    ((-.14,.10),False,True),
    ((.144,.045),False,False),
    ((.04,.130),False,False),
    ((SUPPORT_X+.057,SUPPORT_Y+.153),True,True),
    ((.042,.16),True,False),
    ((.042,.185),True,False),
])
def test_geometry_mask_ignores_wires_but_preserves_outside_obstacles(point,loaded,masked):
    lx,ly,yaw=.10819,-.0049,math.pi/2
    dx,dy=point[0]-lx,point[1]-ly
    distance=math.hypot(dx,dy)
    angle=math.atan2(dy,dx)-yaw
    result=filter_ranges([distance],angle,.01,'full',loaded,lx,ly,yaw,geometry_only=True)
    assert math.isnan(result[0])==masked
    if point==(.144,.045):
        assert swept_collision([point],.04,0.,0.)


def test_zero_drift_matches_input_across_rotations_and_reverse():
    poses=[(0.,0.,3.13),(.1,-.2,-3.1),(-.1,-.2,.2),(-.1,-.3,0.)]
    biased=poses[0]
    for before,after in zip(poses,poses[1:]):
        biased=drift_step(before,after,biased,1.,0.)
        assert biased==pytest.approx(after)


def test_drift_accumulates_with_distance_and_stays_fixed_when_parked():
    previous=(0.,0.,0.)
    biased=previous
    for step in range(1,101):
        current=(step/10,0.,0.)
        biased=drift_step(previous,current,biased,1.012,.018)
        previous=current
    assert biased[1]>.8
    assert biased[2]==pytest.approx(.18)
    assert drift_step(previous,previous,biased,1.012,.018)==pytest.approx(biased)


def test_seeded_profiles_are_repeatable_bounded_and_continuous():
    def sample(seed):
        profile = DriftProfile(1.08, -.09, seed, .015, .012)
        return [profile.at(distance) for distance in (0., .1, .499999, .5, 1.62, 2.25)]

    first = sample(11)
    assert first == sample(11)
    assert first != sample(37)
    assert first[2] == pytest.approx(first[3], abs=1e-6)
    assert all(1.065 <= scale <= 1.095 and -.102 <= yaw <= -.078 for scale, yaw in first)


def test_zero_jitter_preserves_constant_bias():
    profile = DriftProfile(1.012, .018, 73, 0., 0.)
    assert [profile.at(distance) for distance in (0., .3, 1.0, 20.0)] == [(1.012, .018)] * 4


@pytest.mark.parametrize('direction',[-1,1])
@pytest.mark.parametrize('scale',[.75,1.25])
def test_stationary_turn_bias_accumulates_in_both_directions(direction,scale):
    previous=(1.,2.,3.1)
    biased=previous
    for _ in range(36):
        current=(1.,2.,math.remainder(previous[2]+direction*math.pi/18,math.tau))
        biased=drift_step(previous,current,biased,1.,.05,scale)
        previous=current
    assert biased[:2]==pytest.approx((1.,2.))
    error=math.remainder(biased[2]-previous[2],math.tau)
    assert error==pytest.approx(direction*(scale-1)*math.tau)
    assert abs(math.degrees(error))==pytest.approx(90.,abs=.01)
    assert drift_step(previous,previous,biased,1.,.05,scale)==pytest.approx(biased)
