from pathlib import Path
import unittest
from auto_v2.near_field import NearBodyEchoGate
from auto_v2.world import World
from auto_v2.mission import Mission
from auto_v2.simulation import SimAdapter
from auto_v2.geometry import Pose,scan_point_in_map

ROOT=Path(__file__).resolve().parents[1]


class SingleATests(unittest.TestCase):
    def test_map_alignment_change_does_not_move_a_scan_point_relative_to_stopped_base(self):
        odom=Pose(.2,.3,.4);current_map=Pose(2.7,1.,3.1);point=Pose(.04,.17,0)
        mapped=scan_point_in_map(point,odom,odom,current_map)
        relative=current_map.relative(mapped)
        self.assertAlmostEqual(relative.x,point.x);self.assertAlmostEqual(relative.y,point.y)

    def test_scan_compensation_accounts_for_real_odometry_translation(self):
        mapped=scan_point_in_map(Pose(.3,0,0),Pose(0,0,0),Pose(.1,0,0),Pose(2.,1.,0))
        self.assertAlmostEqual(mapped.x,2.2);self.assertAlmostEqual(mapped.y,1.)

    def test_gate_is_limited_to_recorded_body_region(self):
        gate=NearBodyEchoGate.from_file(ROOT/'config/near_body_echo_gate.json')
        self.assertTrue(gate.contains(.045,.14,.075))
        self.assertTrue(gate.contains(.0859,.1651,.069))
        for point in ((.3,.18,.075),(.15,.3,.075),(.045,-.14,.075),(.045,.14,.2)):
            self.assertFalse(gate.contains(*point))
        self.assertFalse(NearBodyEchoGate().contains(.045,.14,.075))

    def test_single_a_stops_only_after_lowering_and_exiting(self):
        world=World(ROOT/'config');adapter=SimAdapter(world)
        result=Mission(world,adapter).run(stop_after='A')
        self.assertTrue(result['success'],result['reason'])
        self.assertEqual(result['delivered'],['A']);self.assertFalse(result['carrying'])
        self.assertFalse(result['mission_completed']);self.assertNotIn('END',result['codes'])
        self.assertEqual(result['paths'][-1]['id'],'A.clear')
        self.assertFalse(any(p['id'].startswith('B.') for p in result['paths']))


if __name__=='__main__':unittest.main()
