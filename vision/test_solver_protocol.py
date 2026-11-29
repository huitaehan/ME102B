"""Run with: python -m unittest discover -s vision -p 'test_*.py'."""
import math
from types import SimpleNamespace
import unittest

from fire_serial_bridge import solve_request, solver
from turret_angle_calculator import TurretCalibration


class SolverProtocolTests(unittest.TestCase):
    def setUp(self):
        self.args = SimpleNamespace(
            jet_speed_m_s=5.0, target_height_m=0.2, nozzle_length_m=0.1,
            turret_x_m=0.05, turret_y_m=0.0, base_height_m=0.2)

    def test_angle_reaches_target_with_nozzle_offset(self):
        reply = solve_request('AIM_REQUEST,17,0.8,5,85', self.args)
        prefix, request_id, angle = reply.strip().split(',')
        self.assertEqual((prefix, request_id), ('AIM_RESULT', '17'))
        angle = float(angle)
        self.assertTrue(5 <= angle <= 85)
        self.assertAlmostEqual(
            solver.miss(angle, 0.8, 0.2, 5.0, 0.1, 0.05, 0.0, 0.2),
            0.0, delta=1e-4)

    def test_unreachable_target_returns_matching_error(self):
        self.assertEqual(solve_request('AIM_REQUEST,18,100,5,85', self.args),
                         'AIM_ERROR,18\n')

    def test_missing_calibration_returns_error(self):
        self.args.jet_speed_m_s = None
        self.assertEqual(solve_request('AIM_REQUEST,19,0.8,5,85', self.args),
                         'AIM_ERROR,19\n')

    def test_bad_requests_do_not_produce_angles(self):
        for distance in ('nan', 'inf', '-1', '0'):
            with self.subTest(distance=distance):
                self.assertEqual(
                    solve_request(f'AIM_REQUEST,20,{distance},5,85', self.args),
                    'AIM_ERROR,20\n')
        self.assertIsNone(solve_request('FLAME,600,1,0', self.args))

    def test_invalid_calibration_returns_error_instead_of_angle(self):
        for key, value in (('jet_speed_m_s', math.inf), ('nozzle_length_m', -.1),
                           ('target_height_m', math.nan), ('turret_y_m', math.inf)):
            with self.subTest(key=key):
                args = SimpleNamespace(**dict(vars(self.args), **{key: value}))
                self.assertEqual(solve_request('AIM_REQUEST,21,0.8,5,85', args),
                                 'AIM_ERROR,21\n')


class ConfiguredAngleProtocolTests(unittest.TestCase):
    def setUp(self):
        self.args = SimpleNamespace(turret_calibration=TurretCalibration(
            target_height_m=.3, camera_height_m=.2, camera_to_pivot_forward_m=-.1,
            camera_to_pivot_left_m=0, camera_to_pivot_up_m=.2, pivot_to_nozzle_exit_m=0,
            jet_speed_m_s=5, min_elevation_deg=5, max_elevation_deg=85), alignment_deadband_deg=3)
        self.guidance = SimpleNamespace(distance_m=1.0, yaw_error_deg=0)

    def test_configured_calculator_reply_matches_independent_trajectory(self):
        reply = solve_request('AIM_REQUEST,42,1,5,85', self.args, self.guidance)
        self.assertEqual(reply, 'AIM_RESULT,42,7.3209\n')
        b = math.radians(float(reply.strip().split(',')[2]))
        height = .4+1.1*math.tan(b)-9.81*1.1**2/(50*math.cos(b)**2)
        self.assertAlmostEqual(height, .3, delta=1e-6)

    def test_missing_mismatched_or_unaligned_target_cannot_authorize_aim(self):
        for guidance in (None, SimpleNamespace(distance_m=1.2, yaw_error_deg=0),
                         SimpleNamespace(distance_m=1, yaw_error_deg=20)):
            with self.subTest(guidance=guidance):
                self.assertEqual(solve_request('AIM_REQUEST,43,1,5,85', self.args, guidance),
                                 'AIM_ERROR,43\n')

    def test_both_firmware_and_configuration_angle_limits_are_enforced(self):
        self.assertEqual(solve_request('AIM_REQUEST,44,1,86,89', self.args, self.guidance),
                         'AIM_ERROR,44\n')
        reply = solve_request('AIM_REQUEST,45,1,10,85', self.args, self.guidance)
        if reply.startswith('AIM_RESULT,'):
            self.assertGreaterEqual(float(reply.strip().split(',')[2]), 10)
        else:
            self.assertEqual(reply, 'AIM_ERROR,45\n')

    def test_downward_angles_are_accepted_in_real_and_practice_modes(self):
        from dataclasses import replace
        self.args.turret_calibration=replace(self.args.turret_calibration, min_elevation_deg=-30)
        for practice, bearing in ((False, 0), (True, 9.86)):
            with self.subTest(practice=practice):
                self.args.practice_aim=practice
                g=SimpleNamespace(distance_m=.4646, yaw_error_deg=bearing)
                reply=solve_request('AIM_REQUEST,46,0.4646,-30,85', self.args, g)
                self.assertTrue(reply.startswith('AIM_RESULT,46,'))
                angle=float(reply.strip().split(',')[2])
                self.assertTrue(-30<=angle<0)
                r=math.hypot(.4646*math.cos(math.radians(bearing))+.1,
                             .4646*math.sin(math.radians(bearing)))
                theta=math.radians(angle)
                height=.4+r*math.tan(theta)-9.81*r*r/(50*math.cos(theta)**2)
                self.assertAlmostEqual(height,.3,delta=1e-6)

    def test_downward_solution_must_fit_both_limits(self):
        from dataclasses import replace
        self.args.turret_calibration=replace(self.args.turret_calibration, min_elevation_deg=-30)
        g=SimpleNamespace(distance_m=.4646, yaw_error_deg=0)
        self.assertEqual(solve_request('AIM_REQUEST,47,.4646,0,85',self.args,g),'AIM_ERROR,47\n')
        self.args.turret_calibration=replace(self.args.turret_calibration, min_elevation_deg=0)
        self.assertEqual(solve_request('AIM_REQUEST,47,.4646,-30,85',self.args,g),'AIM_ERROR,47\n')


class ProjectilePhysicsTests(unittest.TestCase):
    """Independent closed-form and forward-kinematic checks, not solver.miss."""

    def solve(self, distance=1.0, height=0.0, speed=5.0, **kwargs):
        return solver.launch_angle(distance, height, speed, 0, 0, 0, 0,
                                   beta_min=kwargs.pop('beta_min', 0),
                                   beta_max=kwargs.pop('beta_max', 89), **kwargs)

    def test_matches_closed_form_low_and_high_with_unequal_heights(self):
        for distance, height, speed in ((.8, 0, 5), (1, .3, 5), (1.5, -.2, 6)):
            disc = speed**4-solver.G*(solver.G*distance**2+2*height*speed**2)
            for prefer, sign in (('low', -1), ('high', 1)):
                expected = math.degrees(math.atan(
                    (speed**2+sign*math.sqrt(disc))/(solver.G*distance)))
                with self.subTest(distance=distance, height=height, prefer=prefer):
                    self.assertAlmostEqual(self.solve(distance, height, speed, prefer=prefer),
                                           expected, delta=1e-6)

    def test_rotating_nozzle_and_pivot_offsets_match_forward_motion(self):
        # Construct an actual hit using a known angle, nozzle and flight time.
        angle, speed, length, flight = 20, 5, .15, .2
        pivot_x, pivot_height = .07, .35
        rad = math.radians(angle)
        x = pivot_x+(length+speed*flight)*math.cos(rad)
        y = pivot_height+(length+speed*flight)*math.sin(rad)-.5*solver.G*flight**2
        result = solver.launch_angle(x, y, speed, length, pivot_x, .1, .25,
                                     beta_min=0, beta_max=85)
        self.assertAlmostEqual(result, angle, delta=1e-6)

    def test_tangent_at_maximum_reachable_height(self):
        distance, speed = 1, 5
        height = speed**2/(2*solver.G)-solver.G*distance**2/(2*speed**2)
        expected = math.degrees(math.atan(speed**2/(solver.G*distance)))
        self.assertAlmostEqual(self.solve(distance, height, speed), expected, delta=1e-6)
        with self.assertRaises(solver.OutOfRange):
            self.solve(distance, height+1e-6, speed)

    def test_close_roots_below_maximum_are_both_found(self):
        height = 25/(2*solver.G)-solver.G/50-1e-7
        low = self.solve(height=height, prefer='low')
        high = self.solve(height=height, prefer='high')
        self.assertGreater(high, low)
        self.assertLess(high-low, .1)  # old 0.1-degree scan could miss both
        for angle in (low, high):
            b = math.radians(angle)
            actual_height = math.tan(b)-solver.G/(50*math.cos(b)**2)
            self.assertAlmostEqual(actual_height, height, delta=1e-9)

    def test_narrow_limits_and_endpoint_roots(self):
        for angle, minimum, maximum in ((10, 9.99, 10.01), (10.03, 10, 10.03),
                                        (10, 10, 10.03)):
            b = math.radians(angle)
            height = math.tan(b)-solver.G/(50*math.cos(b)**2)
            self.assertAlmostEqual(self.solve(height=height, beta_min=minimum,
                                             beta_max=maximum), angle, delta=1e-6)

    def test_never_scans_past_upper_angle_limit(self):
        b = math.radians(10.18)
        height = math.tan(b)-solver.G/(50*math.cos(b)**2)
        with self.assertRaises(solver.OutOfRange):
            self.solve(height=height, beta_min=10, beta_max=10.16)

    def test_invalid_geometry_is_rejected(self):
        valid = dict(x_f=1, y_f=0, u=5, L=.1, x_t=0, y_t=0, y_0=0)
        for key, value in (('u', math.inf), ('u', 0), ('L', -.1), ('L', math.nan),
                           ('y_t', math.inf), ('beta_max', 90), ('step', 0),
                           ('prefer', 'anything')):
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                solver.launch_angle(**dict(valid, **{key: value}))
        with self.assertRaises(solver.OutOfRange):
            solver.launch_angle(**dict(valid, x_f=.05))


if __name__ == '__main__':
    unittest.main()
