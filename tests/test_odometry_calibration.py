"""Scale direction, body-frame endpoints, and final-result eligibility."""
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest


path = Path(__file__).resolve().parents[1]/'scripts/calibrate_odometry.py'
spec = importlib.util.spec_from_file_location('calibration', path)
calibration = importlib.util.module_from_spec(spec)
spec.loader.exec_module(calibration)


class CalibrationTest(unittest.TestCase):
    def test_projection_at_arbitrary_start_heading(self):
        self.assertAlmostEqual(calibration.displacement((2., 3., math.pi/2), (2., 4., math.pi/2))[0], 1.)
        self.assertAlmostEqual(calibration.displacement((2., 3., math.pi/2), (1., 3., math.pi/2))[1], 1.)

    def test_turn_uses_unwrapped_angle(self):
        start = math.radians(170)
        angle = start
        previous = start
        for degrees in (179, -170, -90, -10):
            current = math.radians(degrees)
            angle += math.remainder(current-previous, 2*math.pi)
            previous = current
        self.assertAlmostEqual(calibration.displacement((0, 0, start), (0, 0, angle))[2], math.pi)

    def test_scale_formula_uses_actual_odom_including_coast(self):
        self.assertAlmostEqual(calibration.suggested_scale(1., .9, 1.), .9)
        self.assertAlmostEqual(calibration.suggested_scale(1.2, 1.05, 1.01), 1.2*1.05/1.01)
        for measured, odom in ((0, 1), (-1, 1), (1, 0), (float('nan'), 1)):
            with self.assertRaises(ValueError):
                calibration.suggested_scale(1., measured, odom)

    def test_scale_limits(self):
        for value in (.2, 1., 5.):
            self.assertEqual(calibration.checked_scale(value), value)
        for value in (0., -.2, 5.01, float('inf'), float('nan')):
            with self.assertRaises(ValueError):
                calibration.checked_scale(value)

    def test_final_requires_all_axes_confirmed_at_current_scales(self):
        scales = [1., .9, 1.1]
        trials = [dict(axis=a, status='completed', scales=scales.copy(), accepted=True)
                  for a in calibration.AXES]
        self.assertEqual(set(calibration.final_evidence(trials, scales)), set(calibration.AXES))
        for field, value in (('status', 'aborted'), ('accepted', False), ('scales', [1., 1., 1.])):
            altered = [dict(t) for t in trials]
            altered[1][field] = value
            with self.assertRaises(ValueError):
                calibration.final_evidence(altered, scales)

    def test_files_roundtrip_and_ros_node_name(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            calibration.write_json(root/'trial.json', {'status': 'aborted', 'error': '停车'})
            self.assertEqual(json.loads((root/'trial.json').read_text(encoding='utf-8'))['status'], 'aborted')
            calibration.write_yaml(root/'final.yaml', [1., .9, 1.1])
            text = (root/'final.yaml').read_text()
            self.assertTrue(text.startswith('v8_serial_bridge:\n  ros__parameters:\n'))
            self.assertIn('odom_scale_y: 0.9', text)


if __name__ == '__main__':
    unittest.main()
