from dataclasses import replace
import unittest
import sys
from unittest.mock import patch

from fire_serial_bridge import sweep_reply, shooting_planner, main
from turret_angle_calculator import TurretCalibration


class VerticalSweepTests(unittest.TestCase):
    def setUp(self):
        self.c=TurretCalibration(.3,.2,-.1,0,.2,0,5,-30,85)

    def plan(self, angle, c=None, minimum=-30, maximum=85):
        return sweep_reply(f'AIM_REQUEST,8,1,{minimum},{maximum}',
                           f'AIM_RESULT,8,{angle}\n',c or self.c)

    def test_reuses_elevation_planner_with_no_yaw_commands(self):
        plan=shooting_planner.vertical_sweep_plan(-5,5,5)
        self.assertEqual(plan,dict(start_deg=-5,end_deg=5,pitch_rate_deg_s=5,duration_ms=2000))
        self.assertEqual(self.plan(0),'AIM_SWEEP_RESULT,8,0.0000,-5.0000,5.0000,5.0000\n')

    def test_negative_angle_and_both_limit_intersections(self):
        self.assertEqual(self.plan(-28),'AIM_SWEEP_RESULT,8,-28.0000,-30.0000,-23.0000,5.0000\n')
        self.assertEqual(self.plan(83),'AIM_SWEEP_RESULT,8,83.0000,78.0000,85.0000,5.0000\n')
        self.assertEqual(self.plan(7.32,minimum=5),
                         'AIM_SWEEP_RESULT,8,7.3200,5.0000,12.3200,5.0000\n')

    def test_errors_and_request_identity_are_preserved(self):
        self.assertEqual(sweep_reply('AIM_REQUEST,8,1,-30,85','AIM_ERROR,8\n',self.c),'AIM_ERROR,8\n')
        self.assertEqual(sweep_reply('AIM_REQUEST,8,1,-30,85','AIM_RESULT,9,0\n',self.c),'AIM_ERROR,8\n')
        for angle in (-31,86,float('nan')):
            self.assertEqual(self.plan(angle),'AIM_ERROR,8\n')

    def test_invalid_speeds_spans_and_long_sweeps_are_rejected(self):
        for field,value in (('sweep_half_span_deg',0),('sweep_half_span_deg',11),
                            ('sweep_pitch_rate_deg_s',0),('sweep_pitch_rate_deg_s',11)):
            with self.subTest(field=field,value=value):
                self.assertEqual(self.plan(0,replace(self.c,**{field:value})),'AIM_ERROR,8\n')
        self.assertEqual(self.plan(0,replace(self.c,sweep_half_span_deg=10,sweep_pitch_rate_deg_s=1)),
                         'AIM_ERROR,8\n')
        for start,end,rate in ((5,-5,5),(0,0,5),(0,5,0),(0,float('nan'),5)):
            with self.assertRaises(ValueError):
                shooting_planner.vertical_sweep_plan(start,end,rate)

    def test_pump_opt_in_cannot_be_used_in_practice_or_point_only_mode(self):
        for extra in (['--practice-aim'],['--point-aim-only']):
            with patch.object(sys,'argv',['main.py','--port','MOCK','--allow-pump']+extra):
                with self.assertRaises(SystemExit) as result:
                    main()
                self.assertEqual(result.exception.code,2)


if __name__=='__main__':
    unittest.main()
