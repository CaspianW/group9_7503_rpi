import math
from pathlib import Path
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/jar_navigation'))
from jar_navigation.pickup_order import pickup_order, overlaps, travel_cost


def test_schedule_removes_blocking_rack_before_attempting_b_approach():
    racks=dict(A=(1.08,1.62,0.),B=(1.68,.31,0.),C=(1.88,1.47,0.),D=(1.18,.61,0.))
    drops=[(2.72,.55,math.pi),(2.72,1.45,math.pi),(2.37,1.45,math.pi),(2.37,.55,math.pi)]
    order=pickup_order((.26,1.06,math.pi/4),racks,drops)
    assert order==['A','D','C','B']
    assert overlaps((1.22,.31,0.),(.1425,.128),racks['D'],(.0735,.183))
    # Renaming racks must not alter the physical scheduling dependency.
    renamed={str(i):racks[k] for i,k in enumerate(racks)}
    assert pickup_order((.26,1.06,math.pi/4),renamed,drops)==['0','3','2','1']


def test_last_two_pickups_keep_the_nearby_drop_assignment():
    racks=dict(B=(1.68,.31,0.),C=(1.88,1.47,0.))
    drops=[(2.37,1.45,math.pi),(2.37,.55,math.pi)]
    # Empty-only scoring chose B,C here and undid the near-side slot swap.
    assert pickup_order((2.38,1.45,math.pi),racks,drops,
        placed=[(2.72,.55,math.pi),(2.72,1.45,math.pi)])==['C','B']
    near=sum(math.dist(racks[k][:2],drop[:2]) for k,drop in zip(('C','B'),drops))
    crossed=sum(math.dist(racks[k][:2],drop[:2]) for k,drop in zip(('B','C'),drops))
    assert crossed-near>1.


def test_turn_cost_accounts_for_current_heading_and_in_place_turns():
    assert travel_cost((0.,0.,0.),(1.,0.,0.))==pytest.approx(1.)
    assert travel_cost((0.,0.,math.pi),(1.,0.,0.))==pytest.approx(1.+.35*math.pi)
    assert travel_cost((0.,0.,0.),(0.,0.,math.pi))==pytest.approx(.35*math.pi)


@pytest.mark.parametrize('turn_cost',[-1.,float('nan'),float('inf')])
def test_invalid_turn_cost_cannot_silently_choose_a_schedule(turn_cost):
    with pytest.raises(ValueError,match='turn cost'):
        pickup_order((0.,0.,0.),{'A':(1.,0.,0.)},[(2.,0.,math.pi)],turn_cost=turn_cost)


def test_impossible_docking_corridor_fails_explicitly():
    with pytest.raises(ValueError,match='No pickup order'):
        pickup_order((0.,0.),{'A':(1.,1.,0.)},[(2.,2.,0.)],placed=[(.7,1.,math.pi/4)])
