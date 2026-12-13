"""One-turn software simulation; no ROS, sockets, or physical output."""
import math
import pathlib
import sys
import unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'src'))
from qdog_c1_interface.scan import RotationScan


class ScanTests(unittest.TestCase):
    def ready(self):
        s=RotationScan();self.assertTrue(s.start(10.,3.,(0.,0.,.5),10.,0.,10.)[0]);return s

    def test_one_turn_wraps_and_settles_without_claiming_localization(self):
        s=self.ready()
        for i in range(1,1255):
            now=10+i*.025;progress=i*.005
            yaw=math.atan2(math.sin(3+progress),math.cos(3+progress))
            s.step(now,yaw,(0.,0.,.5),now,.2,now)
        # Turn reaches within 0.06 rad, then actual gyro must settle.
        self.assertEqual(s.state,'settling')
        for i in range(30):
            now=41.375+i*.025;s.step(now,yaw,(0.,0.,.5),now,0.,now)
        self.assertEqual(s.state,'completed');self.assertFalse(s.snapshot()['localization_confirmed'])
        self.assertEqual(s.command,0.)

    def test_yaw_command_is_rate_and_acceleration_limited(self):
        s=self.ready();previous=0.
        for i in range(1,15):
            now=10+i*.05;cmd=s.step(now,3.,(0.,0.,.5),now,0.,now)
            self.assertEqual(cmd[:2],(0.,0.));self.assertLessEqual(cmd[2],.20)
            self.assertLessEqual(cmd[2]-previous,.25*.05+1e-9);previous=cmd[2]

    def test_repeated_odometry_sample_does_not_accumulate_twice(self):
        s=self.ready();s.step(10.1,3.01,(0.,0.,.5),10.1,.1,10.1)
        progress=s.progress;s.step(10.12,3.01,(0.,0.,.5),10.1,.1,10.12)
        self.assertEqual(s.progress,progress)

    def test_stale_or_invalid_sensors_abort(self):
        cases=[(11.,3.,(0.,0.,.5),10.,0.,11.),(11.,3.,(0.,0.,.5),11.,0.,10.),
               (10.1,float('nan'),(0.,0.,.5),10.1,0.,10.1),
               (10.1,3.,None,10.1,0.,10.1),(10.1,3.,(0.,0.,.5),10.1,1.,10.1)]
        for args in cases:
            s=self.ready();self.assertIsNone(s.step(*args));self.assertEqual(s.state,'failed')

    def test_translation_abort(self):
        s=self.ready();s.step(10.1,3.,(.26,0.,.5),10.1,0.,10.1)
        self.assertEqual(s.reason,'scan_body_translation_excessive')

    def test_wrong_direction_abort(self):
        s=self.ready()
        for i in range(1,20):
            now=10+i*.1;s.step(now,3.-i*.01,(0.,0.,.5),now,-.1,now)
        self.assertEqual(s.reason,'scan_wrong_direction_or_overshoot')

    def test_yaw_jump_abort(self):
        s=self.ready();s.step(10.1,2.,(0.,0.,.5),10.1,0.,10.1)
        self.assertEqual(s.reason,'scan_yaw_discontinuity')

    def test_timeout_and_backwards_clock_abort(self):
        for now in (9.,86.):
            s=self.ready();s.step(now,3.,(0.,0.,.5),now,0.,now)
            self.assertEqual(s.reason,'scan_timeout_or_clock_reversal')

    def test_odometry_clock_reverse_abort(self):
        s=self.ready();s.step(10.1,3.,(0.,0.,.5),9.99,0.,10.1)
        self.assertEqual(s.reason,'scan_odometry_clock_reversed')

    def test_no_start_while_already_turning(self):
        s=RotationScan();self.assertFalse(s.start(10.,0.,(0.,0.,.5),10.,.1,10.)[0])
        self.assertEqual(s.state,'idle')

    def test_cancel_is_terminal_and_never_automatically_restarts(self):
        s=self.ready();s.cancel();self.assertEqual(s.state,'cancelled')
        self.assertIsNone(s.step(10.1,3.,(0.,0.,.5),10.1,0.,10.1));self.assertEqual(s.command,0.)

    def test_invalid_configuration_refused(self):
        for args in [dict(max_rate=.5),dict(timeout=-1),dict(sensor_timeout=float('nan'))]:
            with self.assertRaises(ValueError):RotationScan(**args)


if __name__=='__main__':unittest.main(verbosity=2)
