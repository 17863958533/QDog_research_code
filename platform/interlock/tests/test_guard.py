import copy
import json
import pathlib
import sys
import unittest
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]/'src'))
from qdog_c1_interface.guard import Guard, ZERO

STATUS = dict(schema='robot.navigation/1', ok=True, control_source='navigation', epoch='epoch-1',
              rc_fresh=True, controller_fresh=True, mode='motion', state='RL', policy_id='terrain',
              fault=None, navigation_requires_stand=False, manual_requires_ch5_edge=False)


class GuardTests(unittest.TestCase):
    def test_scan_requires_startup_opt_in_but_not_navigation_tracking(self):
        g=self.ready();g.update_controller('hold: odometry or cloud stale',10)
        self.assertEqual(g.arm(True,10,mode='relocalization_scan'),(False,'startup_scan_disabled'))
        g.scan_enabled=True
        self.assertTrue(g.arm(True,10,mode='relocalization_scan')[0])
        self.assertEqual(g.arm_mode,'relocalization_scan')
        self.assertIsNone(g.submit_candidate([.3,0,0,0,0,0],10.01))
        self.assertEqual(g.submit_candidate([0,0,0,0,0,.2],10.02,source='relocalization_scan'),(0,0,.2))
        g.disarm('test');self.assertIsNone(g.arm_mode)

    def test_scan_never_bypasses_robot_motion_authority_or_lease(self):
        for field,value in [('state','DAMPED'),('control_source','manual'),('rc_fresh',False),('policy_id','other')]:
            g=self.ready();g.scan_enabled=True;s=copy.deepcopy(STATUS);s[field]=value;g.update_status(s,10)
            self.assertFalse(g.arm(True,10,mode='relocalization_scan')[0])

    def test_scan_stale_candidate_and_epoch_still_disarm(self):
        g=self.ready();g.scan_enabled=True;g.arm(True,10,mode='relocalization_scan')
        g.submit_candidate([0,0,0,0,0,.1],10.01,source='relocalization_scan')
        self.assertEqual(g.tick(10.3)[1],ZERO);self.assertFalse(g.armed)
        g=self.ready();g.scan_enabled=True;g.arm(True,10,mode='relocalization_scan')
        s=copy.deepcopy(STATUS);s['epoch']='epoch-new';g.update_status(s,10.01);self.assertFalse(g.armed)

    def ready(self, hardware=True, now=10):
        g = Guard(hardware_enabled=hardware)
        g.update_status(copy.deepcopy(STATUS), now)
        g.heartbeat('session-alpha', 1, now)
        g.update_odom(True, now)
        g.update_controller('track /position_cmd vx=0.1 wz=0 dist=1', now)
        g.update_localization(dict(fresh=True,verified=True,map_id='test-map',revision=1),now)
        return g

    def test_navigation_requires_verified_map_but_collection_does_not(self):
        g=self.ready();g.update_localization(dict(fresh=False,verified=False),10)
        self.assertEqual(g.arm(True,10)[1],'map_localization_unverified_or_stale')
        g.scan_enabled=True;self.assertTrue(g.arm(True,10,mode='relocalization_scan')[0])

    def test_map_revision_change_or_unverified_report_disarms(self):
        for value in [dict(fresh=True,verified=True,map_id='other',revision=1),
                      dict(fresh=True,verified=True,map_id='test-map',revision=2),
                      dict(fresh=True,verified=False,map_id='test-map',revision=1),
                      dict(fresh=True,verified=1,map_id='test-map',revision=1),'null']:
            g=self.ready();g.arm(True,10);g.update_localization(value,10.01)
            self.assertFalse(g.armed);self.assertEqual(g.tick(10.02)[1],ZERO)

    def test_map_freshness_expiry_and_same_map_heartbeat(self):
        g=self.ready();g.arm(True,10)
        self.assertTrue(g.update_localization(dict(fresh=True,verified=True,map_id='test-map',revision=1),10.1))
        self.assertTrue(g.armed)
        g.localization_at=8.;self.assertEqual(g.tick(10.1)[1],ZERO);self.assertFalse(g.armed)

    def test_default_cannot_arm_even_with_all_status(self):
        g = self.ready(False)
        self.assertEqual(g.arm(True, 10), (False, 'startup_hardware_disabled'))
        self.assertIsNone(g.submit_candidate([.1,0,0,0,0,0], 10))
        self.assertEqual(g.tick(10)[0], (.1,0,0))

    def test_preview_is_bounded_and_expires_without_lease(self):
        g = Guard()
        g.submit_candidate([99,-99,0,0,0,99], 10)
        self.assertEqual(g.tick(10)[0], (.3,-.15,.4))
        self.assertEqual(g.tick(10.26)[0], ZERO)

    def test_no_candidate_replay_on_arm_and_no_timer_refresh(self):
        g = self.ready()
        g.submit_candidate([.1,0,0,0,0,0], 10)
        self.assertTrue(g.arm(True,10)[0])
        self.assertEqual(g.tick(10)[0],ZERO)
        self.assertIsNone(g.tick(10)[1])
        self.assertEqual(g.submit_candidate([.2,0,0,0,0,0],10.01),(.2,0,0))
        self.assertIsNone(g.tick(10.02)[1])

    def test_candidate_timeout_disarms_and_sends_one_zero(self):
        g = self.ready();g.arm(True,10)
        g.submit_candidate([.1,0,0,0,0,0],10)
        self.assertEqual(g.tick(10.26)[1],ZERO)
        self.assertFalse(g.armed)
        self.assertIsNone(g.tick(10.27)[1])
        self.assertIsNone(g.submit_candidate([.1,0,0,0,0,0],10.28))

    def test_bad_status_and_gateway_error_fail_closed(self):
        for bad in ['bad', 'null', '[]', '{"gateway_connected":false}', '{"schema":"robot.navigation/1","ok":true}']:
            with self.subTest(bad=bad):
                g=self.ready();g.arm(True,10);g.update_status(bad,10.01)
                self.assertFalse(g.armed)
                self.assertEqual(g.tick(10.02)[1],ZERO)

    def test_missing_each_required_field_blocks(self):
        for field in STATUS:
            with self.subTest(field=field):
                g=self.ready();s=copy.deepcopy(STATUS);del s[field];g.update_status(s,10.01)
                self.assertFalse(g.arm(True,10.01)[0])

    def test_null_safety_fields_block(self):
        for field in ['rc_fresh','controller_fresh','epoch','mode','state','policy_id','navigation_requires_stand','manual_requires_ch5_edge']:
            with self.subTest(field=field):
                g=self.ready();s=copy.deepcopy(STATUS);s[field]=None;g.update_status(s,10.01)
                self.assertFalse(g.arm(True,10.01)[0])

    def test_all_interlock_losses_disarm(self):
        values={'control_source':'manual','rc_fresh':False,'controller_fresh':False,'fault':'motor_timeout',
                'mode':'observe','state':'FAULT','navigation_requires_stand':True,'manual_requires_ch5_edge':True,'policy_id':'fast'}
        for field,value in values.items():
            with self.subTest(field=field):
                g=self.ready();g.arm(True,10);s=copy.deepcopy(STATUS);s[field]=value;g.update_status(s,10.01)
                self.assertFalse(g.armed)

    def test_epoch_and_reconnect_never_rearm(self):
        g=self.ready();g.arm(True,10);s=copy.deepcopy(STATUS);s['epoch']='epoch-2'
        g.update_status(s,10.01);self.assertFalse(g.armed)
        g.update_status(STATUS,10.02);self.assertFalse(g.armed)
        self.assertIsNone(g.submit_candidate([.1,0,0,0,0,0],10.03))

    def test_status_gap_reconnect_disarms_even_before_watchdog(self):
        g=self.ready();g.arm(True,10);g.update_status(STATUS,10.6)
        self.assertFalse(g.armed)

    def test_duplicate_heartbeat_cannot_renew_and_owner_is_exclusive(self):
        g=self.ready();self.assertFalse(g.heartbeat('session-alpha',1,11));self.assertEqual(g.lease_at,10)
        self.assertFalse(g.heartbeat('session-other',1,11));self.assertEqual(g.session,'session-alpha')
        self.assertTrue(g.heartbeat('session-other',1,13));self.assertEqual(g.session,'session-other')

    def test_expired_lease_cannot_auto_restore_arm(self):
        g=self.ready();g.arm(True,10);g.heartbeat('session-alpha',2,13)
        self.assertFalse(g.armed)

    def test_freshness_and_invalid_odometry(self):
        for kind in ['status','odom','controller']:
            with self.subTest(kind=kind):
                g=self.ready();g.arm(True,10)
                setattr(g,kind+'_at',9)
                g.tick(10);self.assertFalse(g.armed)
        g=self.ready();g.update_odom(False,10);self.assertFalse(g.arm(True,10)[0])

    def test_controller_prose_classification(self):
        for text,allowed in [('track /position_cmd vx=0.1',True),('hold: within 0.1m of the command',True),
                             ('hold: command stale or stopped',False),('back off obstacle vx=-0.4',False),
                             ('hold: odometry or cloud stale',False),('unknown',False)]:
            with self.subTest(text=text):
                g=self.ready();g.update_controller(text,10);self.assertEqual(g.arm(True,10)[0],allowed)

    def test_nonfinite_and_unused_components_disarm(self):
        for values in [[float('nan'),0,0,0,0,0],[0,0,0,0,0,float('inf')],[0,0,1,0,0,0],[0,0,0,1,0,0]]:
            with self.subTest(values=values):
                g=self.ready();g.arm(True,10);self.assertIsNone(g.submit_candidate(values,10));self.assertFalse(g.armed)

    def test_unknown_fields_are_forward_compatible(self):
        g=self.ready();s=copy.deepcopy(STATUS);s['new_future_field']={'x':1};g.update_status(s,10)
        self.assertTrue(g.arm(True,10)[0])

    def test_services_require_explicit_hardware_and_navigation(self):
        g=self.ready(False)
        for action in ['stand','start_rl','hold','lie_down','stop']:
            self.assertEqual(g.action_allowed(action,10),'startup_hardware_disabled')
        g=self.ready();s=copy.deepcopy(STATUS);s['control_source']='manual';g.update_status(s,10)
        self.assertIsNotNone(g.action_allowed('stop',10))

    def test_recovery_requires_new_stand_and_state_confirmation(self):
        g=self.ready();s=copy.deepcopy(STATUS);s.update(state='DAMPED',navigation_requires_stand=True);g.update_status(s,10)
        self.assertIsNone(g.action_allowed('stand',10))
        self.assertIsNotNone(g.action_allowed('start_rl',10))
        self.assertFalse(g.action_confirmed('stand','epoch-1',10,10))
        s.update(state='STAND',navigation_requires_stand=False);g.update_status(s,10.1)
        self.assertTrue(g.action_confirmed('stand','epoch-1',10,10.1))

    def test_idle_pose_sequence_does_not_require_navigation_goal(self):
        g=Guard(hardware_enabled=True)
        s=copy.deepcopy(STATUS);s.update(mode='observe',state='OBSERVE',policy_id=None)
        g.update_status(s,10);g.heartbeat('session-alpha',1,10)
        self.assertIsNone(g.action_allowed('stand',10))
        s.update(mode='motion',state='STAND');g.update_status(s,10.1)
        self.assertIsNone(g.action_allowed('start_rl',10.1))
        s.update(state='RL',policy_id='terrain');g.update_status(s,10.2)
        self.assertFalse(g.arm(True,10.2)[0])  # no navigation odometry/controller yet

    def test_stop_confirmation_requires_observation_mode(self):
        g=self.ready();s=copy.deepcopy(STATUS);s['state']='DAMPED';g.update_status(s,10.1)
        self.assertFalse(g.action_confirmed('stop','epoch-1',10,10.1))
        s['mode']='observe';g.update_status(s,10.2)
        self.assertTrue(g.action_confirmed('stop','epoch-1',10,10.2))

    def test_bad_configuration_and_monotonic_rollback(self):
        for kwargs in [dict(hardware_enabled='false'),dict(status_timeout=-1),dict(max_vx=float('nan'))]:
            with self.assertRaises(ValueError):Guard(**kwargs)
        g=self.ready();self.assertFalse(g.arm(True,9)[0])

if __name__ == '__main__':unittest.main(verbosity=2)
