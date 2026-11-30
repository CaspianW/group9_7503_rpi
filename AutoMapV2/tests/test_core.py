import math
from pathlib import Path
import unittest

from auto_v2.geometry import Pose,Velocity,Box,boxes_touch,integrate
from auto_v2.world import World
from auto_v2.planner import Planner,NoRoute
from auto_v2.controller import Controller,Limits,MotionFault,require_sweep
from auto_v2.feedback import lift_complete,lift_settled,qr_matches,LIFT_UP,LIFT_DOWN
from auto_v2.mission import Mission
from auto_v2.simulation import SimAdapter

CONFIG=Path(__file__).resolve().parents[1]/'config'


class GeometryTests(unittest.TestCase):
    def test_rigid_inverse(self):
        pose=Pose(.7,.4,1.2);other=Pose(1.1,.2,-.8)
        rebuilt=pose.compose(pose.relative(other))
        self.assertLess(rebuilt.distance(other),1e-10)
        self.assertAlmostEqual(rebuilt.yaw,other.yaw)

    def test_half_turn_body_twist_is_arc_not_straight(self):
        end=integrate(Pose(0,0,0),Velocity(1,0,1),math.pi)
        self.assertAlmostEqual(end.x,0,places=8);self.assertAlmostEqual(end.y,2,places=8)

    def test_rotated_box_overlap_and_separation(self):
        a=Box(Pose(0,0,.8),.2,.1)
        self.assertTrue(boxes_touch(a,Box(Pose(.05,0,-.3),.1,.1)))
        self.assertFalse(boxes_touch(a,Box(Pose(2,0,0),.1,.1)))


class PlanningTests(unittest.TestCase):
    def setUp(self):self.world=World(CONFIG);self.planner=Planner(self.world)

    def test_all_29_routes_have_continuous_swept_clearance(self):
        legs=self.planner.compile()
        self.assertEqual(len(legs),29)
        for spec,leg in zip(self.world.model['phases'],legs):
            obstacles={k:Pose.of(v) for k,v in leg['obstacles'].items()}
            name,kind=spec['id'].split('.')
            for a,b in zip(leg['poses'],leg['poses'][1:]):
                self.assertTrue(self.world.edge_clear(Pose.of(a),Pose.of(b),obstacles,
                    loaded=spec['loaded'],leg_only=name if kind in ('insert','withdraw') else None),spec['id'])

    def test_old_route_polylines_are_not_used(self):
        original=self.planner.compile()
        for phase in self.world.model['phases']:phase['candidate_polyline_xy']=[['not a coordinate']]
        rebuilt=self.planner.compile()
        self.assertEqual([p['poses'] for p in original],[p['poses'] for p in rebuilt])

    def test_map_boundary_and_unknown_are_not_free(self):
        self.assertFalse(self.world.clear(Pose(.03,.5,0),{}))
        self.world.grid[:]=-1;self.world.blocked[:]=True
        self.assertFalse(self.world.clear(Pose(1.,1.,0),{}))

    def test_astar_routes_around_an_added_obstacle(self):
        # Straight line and both trivial elbows are obstructed; A* must expand states.
        obstacles={'temporary':Pose(1.5,1.,0)}
        path=self.planner.plan(Pose(.9,1.,0),Pose(2.1,1.,0),obstacles)
        self.assertGreater(path.expanded,0)
        for a,b in zip(path.poses,path.poses[1:]):self.assertTrue(self.world.edge_clear(a,b,obstacles))

    def test_occupied_goal_is_rejected(self):
        with self.assertRaises(NoRoute):
            self.planner.plan(Pose(2.7,1.,0),self.world.initial['A'],self.world.initial)

    def test_landed_rack_is_an_obstacle_and_not_deleted(self):
        dropped=self.world.stations['A']['landed_rack']
        self.assertFalse(self.world.clear(dropped,{'A':dropped}))

    def test_loaded_turn_is_swept_checked(self):
        start=Pose(.20,.20,0)
        self.assertFalse(self.world.edge_clear(start,Pose(.20,.20,math.pi),{},loaded=True))


class FeedbackTests(unittest.TestCase):
    def test_lift_angles_follow_pi_convention(self):
        # Re-checked on the car 2026-11-30: 20 raises, 160 lowers (matches firmware config).
        self.assertEqual((LIFT_UP,LIFT_DOWN),(20,160))

    def test_lift_fallback_requires_fresh_settled_state_after_command(self):
        good=dict(lift_state=1,drive_ready=True,angle=20)
        self.assertTrue(lift_settled(good,(20,10.5),20,10.,10.6))
        self.assertFalse(lift_settled(good,(20,10.1),20,10.,10.2),'state from before the command settled')
        self.assertFalse(lift_settled(good,(160,10.5),20,10.,10.6),'wrong settled angle')
        self.assertFalse(lift_settled(good,(20,10.5),20,10.,11.2),'stale /lifter_state')
        for update in ({'lift_state':2},{'drive_ready':False},{'inhibited':1},{'lift_fault':1},
                       {'motor_fault':1},{'motor_fault_latched':True},{'angle':160}):
            self.assertFalse(lift_settled({**good,**update},(20,10.5),20,10.,10.6),str(update))

    def test_lift_requires_new_sequence_same_session_and_settled(self):
        good=dict(lift_session_id='one',lift_command_seq=2,lift_completed_seq=2,lift_pending=False,drive_ready=True,angle=160)
        self.assertTrue(lift_complete(good,'one',2,160))
        for update in ({'lift_command_seq':1},{'lift_completed_seq':1},{'lift_session_id':'two'},
                       {'lift_pending':True},{'drive_ready':False},{'motor_fault':1},{'angle':20}):
            self.assertFalse(lift_complete({**good,**update},'one',2,160),str(update))

    def test_exact_and_prefix_codes_are_not_interchangeable(self):
        self.assertTrue(qr_matches('RACKB_X9c2','RACKB_'))
        self.assertFalse(qr_matches('RACKB_X9c2junk','RACKB_'))
        self.assertFalse(qr_matches('RACKC_X9c2','RACKB_'))
        self.assertFalse(qr_matches('RACKA_TEST','RACKA_75CS'))


class ControlTests(unittest.TestCase):
    def test_overspeed_message_contains_actual_measurement(self):
        with self.assertRaisesRegex(MotionFault,r'speed=0.26000.*wz=0.01000'):
            Controller().step(Pose(1,1,0),Pose(2,1,0),Velocity(.26,0,.01),.05)

    def test_nonfinite_or_angular_overspeed_is_rejected(self):
        for sample in (Velocity(math.nan,0,0),Velocity(0,0,.451),Velocity(0,0,-.451)):
            with self.assertRaises(MotionFault):Controller().check_measured(sample)

    def test_recorded_turn_and_new_angular_boundary_are_accepted(self):
        for value in (.39262,.45,-.45):
            Controller().check_measured(Velocity(0,0,value))

    def test_initial_commands_are_acceleration_limited(self):
        control=Controller();previous=Velocity()
        for _ in range(20):
            command,_=control.step(Pose(1,1,0),Pose(2,1,0),Velocity(),.05)
            self.assertLessEqual(math.hypot(command.x-previous.x,command.y-previous.y),.15*.05+1e-9)
            self.assertLessEqual(command.linear,.08+1e-9);previous=command

    def test_command_clock_gap_is_fatal(self):
        with self.assertRaisesRegex(MotionFault,'CLOCK_GAP'):
            Controller().step(Pose(1,1,0),Pose(2,1,0),Velocity(),.5)

    def test_braking_sweep_rejects_wall(self):
        world=World(CONFIG)
        with self.assertRaises(MotionFault):
            require_sweep(world,Pose(.20,1,0),Velocity(-.08,0,0),Velocity(-.08,0,0),{})


class SimulationTests(unittest.TestCase):
    def run_case(self,adapter_type=SimAdapter,**kwargs):
        world=World(CONFIG);adapter=adapter_type(world,**kwargs)
        result=Mission(world,adapter).run()
        self.assertEqual(adapter.target,Velocity())
        return result

    def test_whole_mission_nominal(self):
        result=self.run_case()
        self.assertTrue(result['success'],result['reason'])
        self.assertEqual(result['delivered'],list('ABCD'))
        self.assertFalse(result['carrying']);self.assertEqual(result['codes']['END'],'END')
        self.assertEqual(result['evidence'],'synthetic')

    def test_whole_mission_with_lower_translation_gain(self):
        result=self.run_case(linear_gain=.85,latency=.16)
        self.assertTrue(result['success'],result['reason'])

    def test_whole_mission_with_higher_translation_gain(self):
        result=self.run_case(linear_gain=1.12,latency=.12)
        self.assertTrue(result['success'],result['reason'])

    def test_start_offset_is_measured_then_corrected(self):
        class Offset(SimAdapter):
            def __init__(self,world):
                super().__init__(world);p=self.current;self.current=Pose(p.x-.03,p.y-.02,p.yaw+.08)
        result=self.run_case(Offset)
        self.assertTrue(result['success'],result['reason'])

    def test_missing_qr_never_authorizes_a_lift(self):
        class NoQR(SimAdapter):
            def confirm_qr(self,expected,timeout):
                if expected.startswith('RACK'):raise RuntimeError('Camera QR missing')
                return super().confirm_qr(expected,timeout)
        result=self.run_case(NoQR)
        self.assertFalse(result['success']);self.assertFalse(result['carrying'])
        self.assertFalse(any(e['state']=='LIFT' for e in result['events']))

    def test_wrong_qr_never_authorizes_a_lift(self):
        class WrongQR(SimAdapter):
            def confirm_qr(self,expected,timeout):
                return 'RACKD_WRNG' if expected.startswith('RACK') else super().confirm_qr(expected,timeout)
        result=self.run_case(WrongQR)
        self.assertFalse(result['success']);self.assertIn('WRONG_RACK_QR',result['reason'])

    def test_failed_lift_retains_conservative_loaded_state(self):
        class FailedLift(SimAdapter):
            def lift(self,angle):
                if angle==LIFT_UP:raise RuntimeError('Lost current command ACK')
                return super().lift(angle)
        result=self.run_case(FailedLift)
        self.assertFalse(result['success']);self.assertTrue(result['carrying'])
        self.assertEqual(result['delivered'],[])

    def test_without_end_qr_task_cannot_succeed(self):
        class NoEnd(SimAdapter):
            def confirm_qr(self,expected,timeout):
                if expected=='END':raise RuntimeError('END not seen')
                return super().confirm_qr(expected,timeout)
        result=self.run_case(NoEnd)
        self.assertFalse(result['success']);self.assertEqual(result['delivered'],list('ABCD'))
        self.assertNotIn('DONE',[e['state'] for e in result['events']])

    def test_lost_rack_laser_fit_cannot_authorize_lifting(self):
        class NoRackFit(SimAdapter):
            def rack_observation(self,world,prior):raise RuntimeError('Rack laser fit missing')
        result=self.run_case(NoRackFit)
        self.assertFalse(result['success']);self.assertFalse(result['carrying'])
        self.assertFalse(any(e['state']=='LIFT' for e in result['events']))

    def test_manual_takeover_while_carrying_retains_load(self):
        class Manual(SimAdapter):
            def event(self,event):
                super().event(event)
                if event.get('leg')=='A.carry':self.inject_fault='Manual takeover'
        result=self.run_case(Manual)
        self.assertFalse(result['success']);self.assertTrue(result['carrying'])
        self.assertIn('Manual takeover',result['reason'])

    def test_failed_lowering_does_not_mark_delivery_or_clear_load(self):
        class FailedLower(SimAdapter):
            def __init__(self,world):super().__init__(world);self.downs=0
            def lift(self,angle):
                if angle==LIFT_DOWN:
                    self.downs+=1
                    if self.downs>1:raise RuntimeError('Lower receipt missing')
                super().lift(angle)
        result=self.run_case(FailedLower)
        self.assertFalse(result['success']);self.assertTrue(result['carrying'])
        self.assertEqual(result['delivered'],[])


if __name__=='__main__':unittest.main()
