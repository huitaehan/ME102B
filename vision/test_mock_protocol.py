from types import SimpleNamespace
import unittest
from unittest.mock import patch
import fire_serial_bridge

from fire_serial_bridge import (mock_target_message, start_mock_session, depth_message,
                                start_base_tracking, start_physical_session, start_practice_session,
                                solve_request, tracking_message)
from turret_angle_calculator import TurretCalibration
import math
from realsense_backend import DepthScene, DepthDetection


class FakeSerial:
    def __init__(self, lines):
        self.lines = iter(lines)
        self.sent = []

    def write(self, data):
        self.sent.append(data)

    def readline(self):
        return next(self.lines, b'')


class MockProtocolTests(unittest.TestCase):
    def test_startup_reset_pulses_en_without_entering_bootloader(self):
        events = []

        class Lines:
            def __setattr__(self, name, value):
                events.append((name, value))

        with patch.object(fire_serial_bridge.time, 'sleep', lambda s: events.append(('sleep', s))):
            fire_serial_bridge.reset_esp32(Lines())
        # DTR (GPIO0) deasserted first and kept so; RTS (EN) pulses low then releases.
        self.assertEqual(events, [('dtr', False), ('rts', True), ('sleep', 0.1), ('rts', False)])

    def test_vision_line_shows_the_elevation_the_pi_would_reply(self):
        from turret_angle_calculator import calculate_aim
        c = TurretCalibration(
            target_height_m=.3, camera_height_m=.275, camera_to_pivot_forward_m=-.105,
            camera_to_pivot_left_m=0, camera_to_pivot_up_m=.14, pivot_to_nozzle_exit_m=.084,
            jet_speed_m_s=5, min_elevation_deg=-30, max_elevation_deg=85)
        g = SimpleNamespace(distance_m=.962, confidence=.88, yaw_error_deg=-2.549)
        expected = calculate_aim(.962, -2.549, c).elevation_deg
        self.assertEqual(fire_serial_bridge.vision_summary(g, c),
                         'VISION: range=0.962 m conf=0.88 bearing=-2.55 deg '
                         f'elevation={expected:+.2f} deg')
        self.assertNotIn('elevation', fire_serial_bridge.vision_summary(g))
        weak = fire_serial_bridge.replace(c, jet_speed_m_s=.5)  # cannot reach 0.96 m
        self.assertIn('elevation=none (', fire_serial_bridge.vision_summary(g, weak))

    def test_practice_handshake_requires_firmware_interlock(self):
        link = FakeSerial([b'CAPS,PRACTICE_AIM_V1,RANGE_WAIT_V1,SAFE_AIM_V1\n',
                           b'PRACTICE_READY,WHEELS_OFF,PUMP_OFF\n'])
        start_practice_session(link, timeout=.1)
        self.assertEqual(link.sent, [b'CAPS\n', b'PRACTICE_AIM_START\n'])
        link = FakeSerial([b'CAPS,SAFE_AIM_V1,RANGE_WAIT_V1\n'])
        with self.assertRaisesRegex(RuntimeError, 'PRACTICE_AIM_V1'):
            start_practice_session(link, timeout=.001)
        self.assertNotIn(b'PRACTICE_AIM_START\n', link.sent)

    def test_practice_rejection_does_not_retry_stateful_command(self):
        link = FakeSerial([b'CAPS,PRACTICE_AIM_V1,RANGE_WAIT_V1,SAFE_AIM_V1\n',
                           b'ERR,PRACTICE_AIM_START,NOT_ALLOWED\n'])
        with self.assertRaisesRegex(RuntimeError, 'reset ESP32'):
            start_practice_session(link, timeout=.1)
        self.assertEqual(link.sent.count(b'PRACTICE_AIM_START\n'), 1)

    def test_only_practice_can_solve_off_centre_target(self):
        c = TurretCalibration(.3, .2, -.1, 0, .2, 0, 5, 0, 85)
        args = SimpleNamespace(turret_calibration=c, alignment_deadband_deg=3,
                               practice_aim=False)
        g = SimpleNamespace(distance_m=1, yaw_error_deg=20)
        self.assertEqual(solve_request('AIM_REQUEST,7,1,0,85', args, g), 'AIM_ERROR,7\n')
        args.practice_aim=True
        self.assertTrue(solve_request('AIM_REQUEST,7,1,0,85', args, g).startswith('AIM_RESULT,7,'))
        self.assertEqual(solve_request('AIM_REQUEST,7,1,0,85', args, None), 'AIM_ERROR,7\n')

    def test_physical_start_requires_capability_and_acknowledgement(self):
        link = FakeSerial([b'CAPS,PHYSICAL_START_V1\n', b'STATE,1\n', b'STARTED,HOMING\n'])
        start_physical_session(link, timeout=.1)
        self.assertEqual(link.sent, [b'CAPS\n', b'START\n'])

    def test_physical_start_refuses_older_or_mock_only_firmware(self):
        link = FakeSerial([b'CAPS,MOCK_BASE_V1,BASE_ALIGN_V1\n'])
        with self.assertRaisesRegex(RuntimeError, 'PHYSICAL_START_V1'):
            start_physical_session(link, timeout=.001)
        self.assertNotIn(b'START\n', link.sent)

    def test_physical_start_rejection_or_lost_ack_is_not_retried(self):
        for response in (b'ERR,START,NOT_ALLOWED\n', b''):
            link = FakeSerial([b'CAPS,PHYSICAL_START_V1\n', response])
            with self.assertRaisesRegex(RuntimeError, 'reset ESP32'):
                start_physical_session(link, timeout=.001)
            self.assertEqual(link.sent.count(b'START\n'), 1)

    def test_real_tracking_handshake_does_not_start_or_home(self):
        link = FakeSerial([b'CAPS,BASE_ALIGN_V1,RANGE_WAIT_V1\n', b'TRACK_READY,BASE_ALIGN_V1\n'])
        start_base_tracking(link, timeout=.1)
        self.assertEqual(link.sent, [b'CAPS\n', b'TRACK_START\n'])

    def test_real_tracking_requires_matching_firmware_and_no_stateful_retries(self):
        link = FakeSerial([b'CAPS,RANGE_WAIT_V1\n'])
        with self.assertRaises(RuntimeError):
            start_base_tracking(link, timeout=.001)
        self.assertNotIn(b'TRACK_START\n', link.sent)
        link = FakeSerial([b'CAPS,BASE_ALIGN_V1,RANGE_WAIT_V1\n', b'ERR,TRACK_START,NOT_ALLOWED\n'])
        with self.assertRaisesRegex(RuntimeError, 'reset ESP32'):
            start_base_tracking(link, timeout=.1)
        self.assertEqual(link.sent.count(b'TRACK_START\n'), 1)

    def test_real_tracking_range_and_mount_corrected_bearing_are_atomic(self):
        c = TurretCalibration(.3, .2, -.1, .05, .2, 0, 5, 5, 85)
        g = SimpleNamespace(distance_m=1, confidence=.95, yaw_error_deg=0)
        expected = math.degrees(math.atan2(-.05,1.1))
        self.assertEqual(tracking_message(5,g,c), f'TRACK,5,1,1.0000,0.9500,{expected:.3f}\n')
        self.assertEqual(tracking_message(6,None,c), 'TRACK,6,0,0,0,0\n')

    def test_depth_mock_requires_wait_capability_before_start(self):
        link = FakeSerial([b'CAPS,MOCK_BASE_V1\n'])
        with self.assertRaisesRegex(RuntimeError, 'RANGE_WAIT_V1'):
            start_mock_session(link, timeout=0.001, require_range_wait=True)
        self.assertNotIn(b'MOCK_START\n', link.sent)

    def test_wait_capability_can_be_on_another_caps_line(self):
        link = FakeSerial([b'CAPS,FIRE,RANGE_WAIT_V1\n', b'CAPS,MOCK_BASE_V1\n',
                           b'MOCK_READY,80MM_WHEELS\n'])
        start_mock_session(link, timeout=0.1, require_range_wait=True)
        self.assertEqual(link.sent, [b'CAPS\n', b'MOCK_START\n'])

    def test_unknown_distance_is_distinct_from_clear_fire_in_both_protocols(self):
        unknown = DepthScene((DepthDetection((0, 0, 100, 100), 0.9, (10, 10, 20, 20),
                                             None, None, 'Insufficient valid depth'),))
        self.assertEqual(depth_message(unknown), 'RANGE_UNKNOWN\n')
        self.assertEqual(depth_message(unknown, 17), 'RANGE_UNKNOWN\n')
        self.assertEqual(depth_message(DepthScene(())), 'FIRE,0,0,0\n')
        self.assertEqual(depth_message(DepthScene(()), 18), 'TARGET,18,0,0,0,0\n')

    def test_caps_is_retried_if_initial_query_is_lost_during_boot(self):
        class BootingSerial:
            now = 0.0
            def __init__(self):
                self.sent = []
                self.pending = []
                self.queries = 0
            def write(self, data):
                self.sent.append(data)
                if data == b'CAPS\n':
                    self.queries += 1
                    if self.now >= 5.0:
                        self.pending.append(b'CAPS,MOCK_BASE_V1,TARGET,MOCK_START\n')
                elif data == b'MOCK_START\n':
                    self.pending.append(b'MOCK_READY,80MM_WHEELS\n')
            def readline(self):
                self.now += 0.1
                return self.pending.pop(0) if self.pending else b'BOOT\n'
        link = BootingSerial()
        with patch.object(fire_serial_bridge.time, 'monotonic', side_effect=lambda: link.now):
            start_mock_session(link)
        self.assertGreater(link.queries, 1)
        self.assertEqual(link.sent.count(b'MOCK_START\n'), 1)

    def test_timeout_reports_actual_serial_response(self):
        link = FakeSerial([b'OTHER_FIRMWARE\n'])
        with self.assertRaisesRegex(RuntimeError, 'Received: OTHER_FIRMWARE'):
            start_mock_session(link, timeout=0.001)
        self.assertNotIn(b'MOCK_START\n', link.sent)

    def test_capability_check_then_explicit_mock_start(self):
        link = FakeSerial([b'BOOT\n', b'CAPS,FIRE,STOP\n',
                           b'CAPS,MOCK_BASE_V1,TARGET,MOCK_START\n',
                           b'MOCK_READY,80MM_WHEELS\n'])
        start_mock_session(link, timeout=0.1)
        self.assertEqual(link.sent, [b'CAPS\n', b'MOCK_START\n'])

    def test_physical_firmware_is_not_started(self):
        link = FakeSerial([b'CAPS,FIRE,STOP,ELEVATION_ONLY\n'])
        with self.assertRaisesRegex(RuntimeError, 'does not advertise'):
            start_mock_session(link, timeout=0.001)
        self.assertEqual(link.sent, [b'CAPS\n'])

    def test_faulted_firmware_cannot_be_restarted(self):
        link = FakeSerial([b'CAPS,MOCK_BASE_V1\n', b'ERR,MOCK_START,NOT_ALLOWED\n'])
        with self.assertRaisesRegex(RuntimeError, 'reset ESP32'):
            start_mock_session(link, timeout=0.1)

    def test_atomic_target_has_matching_distance_and_raw_bearing(self):
        target = SimpleNamespace(distance_m=0.8, confidence=0.95, yaw_error_deg=-20)
        self.assertEqual(mock_target_message(17, target),
                         'TARGET,17,1,0.8000,0.9500,-20.000\n')
        self.assertEqual(mock_target_message(18, None), 'TARGET,18,0,0,0,0\n')


if __name__ == '__main__':
    unittest.main()
