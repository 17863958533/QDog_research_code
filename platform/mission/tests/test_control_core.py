"""Safety regressions for the remote command arbiter without ROS/Gazebo."""
import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('control_core', Path(__file__).parents[1] / 'scripts/control_core.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
Core = module.VelocityMuxCore


class MuxCoreTests(unittest.TestCase):
    def active(self):
        core = Core()
        core.update_hold('off')
        core.heartbeat(0.0)
        self.assertTrue(core.request('teleop_on', 0.0))
        core.tick(0.0)
        return core

    def test_only_selected_input_and_teleop_limits_reach_output(self):
        core = self.active()
        self.assertFalse(core.request('nav_on', 0.0))
        core.input('nav', 1.2, 0.6, 0.01)
        core.input('teleop', 9, -9, 0.01)
        core.heartbeat(0.25)
        core.input('teleop', 9, -9, 0.25)
        vx, wz, _ = core.tick(0.5)
        self.assertAlmostEqual(vx, 0.5)
        self.assertAlmostEqual(wz, -0.5)
        core.heartbeat(0.5)
        core.input('teleop', 9, -9, 0.5)
        vx, wz, _ = core.tick(0.55)
        self.assertLessEqual(vx, 1.0)
        self.assertGreaterEqual(wz, -0.5)
        core.heartbeat(0.9)
        core.input('teleop', 9, -9, 0.9)
        self.assertAlmostEqual(core.tick(1.0)[0], 1.0)

    def test_deadman_brakes_with_elapsed_wall_time(self):
        core = self.active()
        now = 0.0
        for _ in range(20):
            now += 0.02
            core.heartbeat(now)
            core.input('teleop', 0.4, 0.0, now)
            core.tick(now)
        self.assertAlmostEqual(core.linear_x, 0.4)
        last = core.linear_x
        for dt in (0.015, 0.03, 0.018, 0.027) * 16:
            now += dt
            core.heartbeat(now)
            vx, _, _ = core.tick(now)
            self.assertLessEqual(last - vx, Core.MAX_DECEL * dt + 1e-9)
            last = vx
        self.assertEqual(core.linear_x, 0.0)

    def test_estop_waits_for_stop_and_hold_ack_then_unlocks_stationary(self):
        core = self.active()
        core.input('teleop', 0.4, 0.0, 0.0)
        core.tick(0.4)
        self.assertTrue(core.request('estop', 0.4))
        self.assertFalse(core.request('teleop_on', 0.4))
        self.assertIsNone(core.tick(0.5)[2])
        core.odom(0.01, 0.81)
        self.assertEqual(core.tick(0.82)[2], 'lock')
        self.assertEqual(core.mode, 'BRAKING')
        core.update_hold('locked')
        self.assertEqual(core.mode, 'LOCKED')
        self.assertTrue(core.request('unlock', 0.9))
        core.update_hold('recovering')
        self.assertEqual(core.mode, 'RECOVERING')
        self.assertEqual(core.tick(1.0)[:2], (0.0, 0.0))
        core.update_hold('off')
        self.assertEqual(core.mode, 'IDLE')

    def test_missing_hold_ack_keeps_braking_and_reports_error(self):
        core = self.active()
        core.request('estop', 0.0)
        core.tick(0.02)
        core.odom(0.0, 0.03)
        self.assertEqual(core.tick(0.04)[2], 'lock')
        self.assertIsNone(core.tick(0.65)[2])
        self.assertEqual(core.state()['error'], 'hold_ack_timeout')
        self.assertEqual(core.mode, 'BRAKING')
        self.assertIsNone(core.tick(1.5)[2])
        core.request('estop', 1.6)
        self.assertEqual(core.tick(1.61)[2], 'lock')
        self.assertEqual(core.brake_at, 0.0)

    def test_repeated_estop_does_not_delay_lock_and_external_hold_stops_drive(self):
        core = self.active()
        core.input('teleop', 0.4, 0.0, 0.0)
        core.tick(0.2)
        core.request('estop', 0.2)
        core.request('estop', 0.9)
        self.assertEqual(core.brake_at, 0.2)
        self.assertEqual(core.tick(1.21)[2], 'lock')
        core.update_hold('locked')
        core.update_hold('off')
        self.assertEqual(core.mode, 'BRAKING')
        self.assertEqual(core.tick(1.3)[:2], (0.0, 0.0))
        self.assertEqual(core.error, 'hold_state_lost')
        core.odom(0.0, 1.31)
        self.assertEqual(core.tick(1.32)[2], 'lock')
        self.assertEqual(core.mode, 'BRAKING')
        core.update_hold('locked')
        self.assertEqual(core.mode, 'LOCKED')
        self.assertEqual(core.error, '')

        other = self.active()
        other.input('teleop', 0.4, 0.0, 0.0)
        other.tick(0.1)
        other.update_hold('locked')
        self.assertEqual(other.mode, 'LOCKED')
        self.assertEqual(other.tick(0.11)[:2], (0.0, 0.0))

    def test_webui_crash_releases_motion_without_auto_reenable(self):
        core = self.active()
        core.input('teleop', 0.4, 0.0, 0.1)
        core.tick(0.2)
        self.assertEqual(core.mode, 'TELEOP')
        core.tick(0.6)
        self.assertEqual(core.mode, 'BRAKING')
        core.odom(0.0, 1.6)
        core.tick(1.61)
        self.assertEqual(core.mode, 'IDLE')
        core.input('teleop', 0.4, 0.0, 1.62)
        core.tick(1.7)
        self.assertEqual(core.linear_x, 0.0)

    def test_external_recovery_preempts_teleop_and_requires_new_enable(self):
        core = self.active()
        core.input('teleop', 0.4, 0.0, 0.01)
        core.tick(0.1)
        core.update_hold('recovering')
        self.assertEqual(core.mode, 'RECOVERING')
        self.assertEqual(core.tick(0.11)[:2], (0.0, 0.0))
        self.assertFalse(core.request('teleop_on', 0.12))
        core.update_hold('off')
        self.assertEqual(core.mode, 'IDLE')
        self.assertEqual(core.tick(0.2)[:2], (0.0, 0.0))

    def test_external_recovery_during_estop_relocks_after_recovery(self):
        core = self.active()
        core.request('estop', 0.0)
        core.update_hold('recovering', 0.1)
        self.assertEqual(core.mode, 'RECOVERING')
        core.update_hold('off', 1.6)
        self.assertEqual(core.mode, 'BRAKING')
        core.odom(0.0, 1.7)
        self.assertEqual(core.tick(1.71)[2], 'lock')

    def test_contact_wait_and_failure_never_claim_locked_or_retry_automatically(self):
        core = self.active()
        core.request('estop', 0.0)
        core.tick(0.0)
        core.odom(0.0, 0.02)
        self.assertEqual(core.tick(0.03)[2], 'lock')
        core.update_hold('waiting_contact', 0.05)
        self.assertEqual(core.mode, 'BRAKING')
        self.assertIsNone(core.tick(0.8)[2])
        core.update_hold('contact_timeout', 0.81)
        self.assertEqual(core.error, 'hold_contact_timeout')
        self.assertFalse(core.request('unlock', 0.82))
        self.assertIsNone(core.tick(0.82)[2])
        core.request('estop', 0.83)
        self.assertEqual(core.tick(0.84)[2], 'lock')
        # If the first manual retry is lost, another user press can try again.
        core.request('estop', 0.86)
        self.assertEqual(core.tick(0.87)[2], 'lock')
        core.update_hold('waiting_contact', 0.88)
        self.assertIsNone(core.tick(2.0)[2])
        self.assertEqual(core.mode, 'BRAKING')
        self.assertEqual(core.state()['hold_state'], 'waiting_contact')
        core.update_hold('locked', 2.01)
        self.assertEqual(core.mode, 'LOCKED')

    def test_restarted_mux_recovers_contact_wait_without_duplicate_lock(self):
        core = Core()
        core.update_hold('waiting_contact', 10.0)
        self.assertEqual(core.mode, 'BRAKING')
        self.assertIsNone(core.tick(11.0)[2])
        core.update_hold('locked', 11.1)
        self.assertEqual(core.mode, 'LOCKED')


if __name__ == '__main__':
    unittest.main()
