"""Surveyed wall release estimates retain both position axes."""
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/jar_mission_control'))
from jar_mission_control.drop_wall_pose import two_wall_pose


def rectangle_scan(x,y,yaw,removed_wall=None):
    points=[]
    for i in range(450):
        beam=i*2*math.pi/450
        # Omit rear sectors to model a masked chassis return.
        if abs(math.remainder(beam-math.pi,2*math.pi))<.30:
            continue
        dx,dy=math.cos(beam+yaw),math.sin(beam+yaw)
        tx=((3.02 if dx>0 else 0.)-x)/dx if abs(dx)>1e-9 else math.inf
        ty=((2. if dy>0 else 0.)-y)/dy if abs(dy)>1e-9 else math.inf
        wall=('east' if dx>0 else 'west') if tx<ty else ('north' if dy>0 else 'south')
        if wall==removed_wall:
            continue
        r=min(tx,ty)+.002*math.sin(2*i)
        points.append((r*math.cos(beam),r*math.sin(beam)))
    return points


@pytest.mark.parametrize('x,y,upper',[(2.76,.55,False),(2.41,1.45,True)])
def test_wall_pose_recovers_error_in_both_axes_and_heading(x,y,upper):
    yaw=math.pi-.026
    measured,rms=two_wall_pose(rectangle_scan(x,y,yaw),
                               (x-.04,y+.03,yaw-.06),3.02,2.,upper)
    assert measured==pytest.approx((x,y,yaw),abs=.004)
    assert rms<.004


@pytest.mark.parametrize('wall',['east','south'])
def test_missing_one_wall_cannot_authorize_release(wall):
    prior=(2.76,.55,math.pi)
    with pytest.raises(ValueError,match=wall.capitalize()+' wall'):
        two_wall_pose(rectangle_scan(*prior,removed_wall=wall),prior,3.02,2.,False)


def test_wrong_prior_does_not_map_obstacle_to_wall():
    prior=(2.76,.55,math.pi)
    scan=rectangle_scan(2.46,.55,math.pi)
    with pytest.raises(ValueError):
        two_wall_pose(scan,prior,3.02,2.,False)
