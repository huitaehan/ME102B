"""Synthetic measurements below are test fixtures, not rover calibration."""
from dataclasses import replace
import math
from pathlib import Path
import tempfile
import unittest

from turret_angle_calculator import (
    CalibrationRequired, TargetUnreachable, TurretCalibration, calculate_aim, load_calibration)


class TurretAngleCalculatorTests(unittest.TestCase):
    def setUp(self):
        self.c = TurretCalibration(
            target_height_m=.2, camera_height_m=.2,
            camera_to_pivot_forward_m=0, camera_to_pivot_left_m=0, camera_to_pivot_up_m=0,
            pivot_to_nozzle_exit_m=0, jet_speed_m_s=5, min_elevation_deg=0, max_elevation_deg=89)

    def test_equal_height_matches_independent_range_formula(self):
        expected = math.degrees(math.asin(9.81*.8/25))/2
        result = calculate_aim(.8, 0, self.c)
        self.assertAlmostEqual(result.elevation_deg, expected, delta=1e-6)
        self.assertEqual(result.base_yaw_error_deg, 0)
        self.assertGreater(calculate_aim(.8, 0, self.c, arc='high').elevation_deg, 45)

    def test_three_axis_offset_and_nozzle_match_independent_forward_motion(self):
        c = replace(self.c, camera_to_pivot_forward_m=.1, camera_to_pivot_left_m=.05,
                    camera_to_pivot_up_m=.1, pivot_to_nozzle_exit_m=.1)
        result = calculate_aim(1.2, 10, c)
        target_x, target_y = 1.2*math.cos(math.radians(10)), 1.2*math.sin(math.radians(10))
        self.assertAlmostEqual(result.base_yaw_error_deg,
                               math.degrees(math.atan2(target_y-.05, target_x-.1)))
        theta, yaw, t = math.radians(result.elevation_deg), math.radians(result.base_yaw_error_deg), result.flight_time_s
        travelled = (.1+5*t)*math.cos(theta)
        self.assertAlmostEqual(.1+travelled*math.cos(yaw), target_x, delta=1e-7)
        self.assertAlmostEqual(.05+travelled*math.sin(yaw), target_y, delta=1e-7)
        self.assertAlmostEqual(.3+(.1+5*t)*math.sin(theta)-.5*9.81*t*t, .2, delta=1e-7)

    def test_lateral_offset_requires_base_turn_even_when_camera_centred(self):
        result = calculate_aim(1.2, 0, replace(self.c, camera_to_pivot_left_m=.1))
        self.assertLess(result.base_yaw_error_deg, 0)

    def test_close_lower_target_does_not_silently_substitute_high_lob(self):
        # Reproduce the physical run: camera range 38.13cm, nozzle 10cm behind
        # and 20cm above the 20cm-high camera, target height 30cm, assumed 5m/s.
        c = replace(self.c, target_height_m=.3, camera_height_m=.2,
                    camera_to_pivot_forward_m=-.1, camera_to_pivot_up_m=.2,
                    min_elevation_deg=5, max_elevation_deg=85)
        with self.assertRaisesRegex(TargetUnreachable, 'low trajectory requires -6.40'):
            calculate_aim(.3813, -3.524, c)
        high = calculate_aim(.3813, -3.524, c, arc='high')
        self.assertAlmostEqual(high.elevation_deg, 84.66338, places=4)
        low = calculate_aim(.3813, -3.524, replace(c, min_elevation_deg=-10))
        self.assertAlmostEqual(low.elevation_deg, -6.404319, places=4)

    def test_high_branch_outside_limits_does_not_fall_back_to_low(self):
        with self.assertRaisesRegex(TargetUnreachable, 'high trajectory requires'):
            calculate_aim(.8, 0, replace(self.c, max_elevation_deg=45), arc='high')

    def test_horizontal_first_only_when_it_crosses_target_height_band(self):
        horizontal_height=.2-.5*9.81*(.8/5)**2
        c=replace(self.c, target_height_m=horizontal_height+.005)
        self.assertEqual(calculate_aim(.8, 0, c).elevation_deg, 0)
        c=replace(c, target_height_m=horizontal_height+.03)
        raised=calculate_aim(.8, 0, c)
        self.assertGreater(raised.elevation_deg, 0)
        self.assertLess(raised.elevation_deg, 10)
        theta=math.radians(raised.elevation_deg)
        t=.8/(5*math.cos(theta))
        self.assertAlmostEqual(.2+5*math.sin(theta)*t-.5*9.81*t*t,
                               c.target_height_m, delta=1e-7)
        # Shooting horizontally above the target is not a hit; don't substitute
        # zero degrees or a high lob when a downward trajectory is necessary.
        with self.assertRaises(TargetUnreachable):
            calculate_aim(.8, 0, replace(self.c, target_height_m=horizontal_height-.03))

    def test_negative_thirty_boundary_and_below_are_distinct(self):
        c=replace(self.c, min_elevation_deg=-30, max_elevation_deg=85)
        for angle in (-30, -31):
            theta=math.radians(angle)
            height=.2+.2*math.tan(theta)-9.81*.2**2/(50*math.cos(theta)**2)
            target=replace(c, target_height_m=height)
            if angle==-30:
                self.assertAlmostEqual(calculate_aim(.2,0,target).elevation_deg,-30,delta=1e-6)
            else:
                with self.assertRaises(TargetUnreachable):
                    calculate_aim(.2,0,target)

    def test_missing_measurements_are_not_silently_zero(self):
        for field in ('target_height_m', 'camera_to_pivot_forward_m', 'camera_to_pivot_left_m',
                      'camera_to_pivot_up_m', 'jet_speed_m_s'):
            with self.subTest(field=field), self.assertRaisesRegex(CalibrationRequired, field):
                calculate_aim(1, 0, replace(self.c, **{field: None}))

    def test_loading_unmeasured_configuration_keeps_values_unknown(self):
        # Do not assert the user's editable calibration remains unconfigured.
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'calibration.json'
            path.write_text('{"target_height_m": null}', encoding='utf-8')
            c = load_calibration(path)
            with self.assertRaises(CalibrationRequired):
                calculate_aim(1, 0, c)
            path.write_text('{"typo_height": 0.2}', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'Unknown calibration fields'):
                load_calibration(path)

    def test_unreachable_and_inside_nozzle_envelope(self):
        for distance, c in ((100, self.c), (.05, replace(self.c, pivot_to_nozzle_exit_m=.1))):
            with self.subTest(distance=distance), self.assertRaises(TargetUnreachable):
                calculate_aim(distance, 0, c)

    def test_bad_measurements_rejected(self):
        for field, value in (('camera_height_m', -.1), ('target_height_m', math.nan),
                             ('jet_speed_m_s', 0), ('jet_speed_m_s', True),
                             ('min_elevation_deg', 90), ('pivot_to_nozzle_exit_m', -.1),
                             ('target_height_tolerance_m', -.01)):
            with self.subTest(field=field), self.assertRaises(ValueError):
                calculate_aim(1, 0, replace(self.c, **{field: value}))
        for distance, bearing in ((0, 0), (math.inf, 0), (1, math.nan)):
            with self.subTest(distance=distance, bearing=bearing), self.assertRaises(ValueError):
                calculate_aim(distance, bearing, self.c)


if __name__ == '__main__':
    unittest.main()
