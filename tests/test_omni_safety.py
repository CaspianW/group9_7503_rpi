import math
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/jar_navigation'))
from jar_navigation.safety import translation_observed, swept_collision, grid_collision


def test_measured_rear_attachment_mask_preserves_adjacent_obstacles():
    from jar_navigation.safety import filter_ranges
    for geometry_only in (False, True):
        for loaded in (False, True):
            for x,y,masked in ((-.150,.08,True),(-.159,-.10,True),
                               (-.165,.08,True),(-.150,.125,False),
                               (-.25,0.,True),(-.279,.099,True),(-.279,-.099,True),
                               (-.281,0.,False),(-.25,.101,False),(-.25,-.101,False),(.30,0.,False)):
                dx,dy=x-.10819,y+.0049
                result=filter_ranges([math.hypot(dx,dy)],math.atan2(dy,dx),0.,
                    'full',loaded,.10819,-.0049,0.,geometry_only=geometry_only)
                assert math.isnan(result[0]) == masked


def test_measured_carried_legs_only_mask_when_loaded():
    from jar_navigation.safety import filter_ranges, SUPPORT_X
    for loaded in (False,True):
        for x,y,leg in ((SUPPORT_X+.075,.18,True),(SUPPORT_X-.075,-.18,True),
                        (SUPPORT_X+.075,.25,False),(.35,.18,False)):
            dx,dy=x-.10819,y+.0049
            result=filter_ranges([math.hypot(dx,dy)],math.atan2(dy,dx),0.,'full',
                loaded,.10819,-.0049,0.,geometry_only=True,rack_leg_geometry=(.075,.18,.016))
            assert math.isnan(result[0]) == (loaded and leg)


def test_right_front_attachment_mask_is_bounded():
    from jar_navigation.safety import filter_ranges
    for geometry_only in (False,True):
        for x,y,masked in ((.116,-.132,True),(.120,-.134,True),
                           (.095,-.135,False),(.140,-.135,False),
                           (.116,-.145,False),(.116,.145,False),(.25,-.135,False)):
            dx,dy=x-.10819,y+.0049
            result=filter_ranges([math.hypot(dx,dy)],math.atan2(dy,dx),0.,'full',
                False,.10819,-.0049,0.,geometry_only=geometry_only)
            assert math.isnan(result[0]) == masked


def test_rear_shadows_do_not_disable_the_entire_rear_but_blind_reverse_stops():
    scan=[1.]*360
    # Scan starts at -pi. Rear support shadows are narrow, not a rear crop.
    for i in [18,20,21,339,340]:scan[i]=float('nan')
    assert translation_observed(scan,-math.pi,math.pi/180,-.18,0.)
    for i in list(range(40))+list(range(320,360)):scan[i]=float('nan')
    assert not translation_observed(scan,-math.pi,math.pi/180,-.18,0.)
    assert translation_observed(scan,-math.pi,math.pi/180,.18,0.)


def test_sideways_requires_observed_side_even_with_good_front_scan():
    scan=[float('nan')]*360
    for i in range(140,221):scan[i]=1.
    assert not translation_observed(scan,-math.pi,math.pi/180,0.,.18)
    for i in range(235,306):scan[i]=1.
    assert translation_observed(scan,-math.pi,math.pi/180,0.,.18)


def test_reverse_and_lateral_keep_scan_and_unknown_map_stopping():
    assert swept_collision([(-.18,0.)],-.18,0.,0.)
    assert swept_collision([(0.,.23)],0.,.18,0.,loaded=True)
    assert grid_collision([-1]*400,20,20,.05,(-.5,-.5),(0.,0.,0.),-.18,0.,0.)


def test_rotated_grid_origin_preserves_collision_and_unknown_checks():
    from jar_navigation.mapping_plan import transform
    data=[0]*2500
    data[25*50+30]=100
    origin=(1.7,-.3,.71)
    for pose in ((.5,.5,0.),(.45,.5,1.2),(.02,.5,0.)):
        expected=grid_collision(data,50,50,.02,(0.,0.),pose,.03,0.,.1)
        assert grid_collision(data,50,50,.02,origin,transform(pose,origin),.03,0.,.1)==expected


def test_confirmed_left_front_cable_mask_preserves_neighboring_returns():
    from jar_navigation.safety import filter_ranges
    for loaded in (False,):
        for x,y,masked in ((.120,.134,True),(.121,.132,True),(.109,.134,False),(.131,.134,False),(.12,.141,False)):
            dx,dy=x-.10819,y+.0049
            result=filter_ranges([math.hypot(dx,dy)],math.atan2(dy,dx),0.,'full',
                loaded,.10819,-.0049,0.,geometry_only=True,rack_leg_geometry=(.075,.18,.016))
            assert math.isnan(result[0]) == masked


def test_loaded_lower_rails_are_self_returns_only_with_payload():
    from jar_navigation.safety import filter_ranges
    for loaded in (False,True):
        for x,y,inside in ((.060,.185,True),(.063,.208,True),(.13,-.143,True),(.060,.22,False),(.18,.185,False)):
            dx,dy=x-.10819,y+.0049
            result=filter_ranges([math.hypot(dx,dy)],math.atan2(dy,dx),0.,'full',loaded,
                .10819,-.0049,0.,geometry_only=True,rack_leg_geometry=(.075,.18,.016))
            assert math.isnan(result[0]) == (loaded and inside)
