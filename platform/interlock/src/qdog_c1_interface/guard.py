"""Fail-closed velocity interlock, independent of ROS and wall-clock jumps."""
import json
import math

ZERO = (0.0, 0.0, 0.0)
ACTIONS = ('stand', 'start_rl', 'hold', 'lie_down', 'stop')


class Guard:
    def __init__(self, hardware_enabled=False, status_timeout=.5, odom_timeout=.5,
                 controller_timeout=.5, lease_timeout=2.5, candidate_timeout=.25,
                 max_vx=.3, max_reverse=.15, max_vy=.15, max_wz=.4, scan_enabled=False,
                 require_map_localization=True, localization_timeout=1.):
        if type(hardware_enabled) is not bool:
            raise ValueError('hardware_enabled must be an explicit boolean')
        self.hardware_enabled = hardware_enabled  # immutable startup choice
        if type(scan_enabled) is not bool:
            raise ValueError('scan_enabled must be an explicit boolean')
        self.scan_enabled = scan_enabled
        if type(require_map_localization) is not bool:
            raise ValueError('require_map_localization must be an explicit boolean')
        self.require_map_localization = require_map_localization
        self.localization_at = None
        self.map_key = None
        self.limits = (max_vx, max_reverse, max_vy, max_wz)
        self.timeouts = dict(status=status_timeout, odom=odom_timeout,
                             controller=controller_timeout, lease=lease_timeout,
                             candidate=candidate_timeout, localization=localization_timeout)
        if any(not math.isfinite(x) or x <= 0 for x in self.limits + tuple(self.timeouts.values())):
            raise ValueError('finite positive limits and timeouts required')
        self.status = None
        self.status_at = self.odom_at = self.controller_at = None
        self.controller_text = ''
        self.epoch = None
        self.session = None
        self.lease_at = None
        self.sequence = -1
        self.candidate = ZERO
        self.candidate_at = None
        self.armed = False
        self.arm_mode = None
        self.armed_at = None
        self.generation = 0
        self.zero_pending = False
        self.hold_latched = False
        self.hold_preview_allowed = False
        self.last_reason = 'startup_disarmed'
        self.battery = {'known': False, 'voltage': None, 'percentage': None,
                        'estimated': True, 'source': 'unavailable'}

    @staticmethod
    def fresh(at, now, timeout):
        return at is not None and 0 <= now - at <= timeout

    def disarm(self, reason):
        if self.armed and self.hardware_enabled:
            self.zero_pending = True
        self.armed = False
        self.arm_mode = None
        self.armed_at = None
        self.candidate_at = None
        self.candidate = ZERO
        self.last_reason = reason
        self.generation += 1

    def update_status(self, text, now):
        previous = self.status
        try:
            value = json.loads(text) if isinstance(text, str) else text
            if not isinstance(value, dict) or value.get('schema') != 'robot.navigation/1' or value.get('ok') is not True:
                raise ValueError('gateway/status unknown')
            if value.get('gateway_connected') is False:
                raise ValueError('gateway disconnected')
            epoch = value.get('epoch')
            if not isinstance(epoch, str) or not epoch:
                raise ValueError('epoch unknown')
        except (ValueError, TypeError, json.JSONDecodeError):
            self.status = None
            self.status_at = None
            self.disarm('robot_status_unknown')
            return False
        if previous is None or epoch != self.epoch or not self.fresh(self.status_at, now, self.timeouts['status']):
            self.disarm('status_reconnected_or_epoch_changed')
        self.status, self.status_at, self.epoch = value, now, epoch
        if self.armed:
            reason = self.readiness(now)
            if reason:
                self.disarm(reason)
        return True

    def heartbeat(self, session, sequence, now):
        if not isinstance(session, str) or not 8 <= len(session) <= 160 or type(sequence) is not int or sequence < 0:
            return False
        old_fresh = self.fresh(self.lease_at, now, self.timeouts['lease'])
        if self.session is not None and not old_fresh:
            self.disarm('operator_lease_expired')
        if self.session != session:
            if old_fresh:
                return False  # one browser lease owner; do not oscillate ownership
            self.disarm('operator_session_changed')
            self.session, self.sequence = session, -1
        if sequence <= self.sequence:
            return False  # a replay cannot renew the lease
        self.sequence, self.lease_at = sequence, now
        return True

    def update_odom(self, valid, now):
        self.odom_at = now if valid else None

    def update_controller(self, text, now):
        self.controller_text = text if isinstance(text, str) else ''
        self.controller_at = now

    def update_localization(self, value, now):
        try:
            value=json.loads(value) if isinstance(value,str) else value
            key=(value.get('map_id'),value.get('revision'))
            if (value.get('fresh') is not True or value.get('verified') is not True or
                    not isinstance(key[0],str) or not 1<=len(key[0])<=160 or
                    type(key[1]) not in (str,int) or key[1]==''):
                raise ValueError('unverified map localization')
        except (ValueError,TypeError,AttributeError):
            self.localization_at=None;self.map_key=None
            if self.armed and self.arm_mode=='navigation':self.disarm('map_localization_unverified')
            return False
        if (self.armed and self.arm_mode=='navigation' and
                (key!=self.map_key or not self.fresh(self.localization_at,now,self.timeouts['localization']))):
            self.disarm('map_localization_changed_or_reconnected')
        self.map_key=key;self.localization_at=now
        return True

    def authority(self, now, recovery_allowed=False, require_lease=True):
        if not self.fresh(self.status_at, now, self.timeouts['status']) or self.status is None:
            return 'robot_status_stale_or_unknown'
        s = self.status
        for key, expected in [('control_source', 'navigation'), ('rc_fresh', True), ('controller_fresh', True)]:
            if s.get(key) != expected or (type(expected) is bool and type(s.get(key)) is not bool):
                return key + '_not_valid'
        if 'fault' not in s or s['fault'] not in (None, ''):
            return 'robot_fault_or_unknown'
        if s.get('manual_requires_ch5_edge') is not False:
            return 'manual_recovery_required_or_unknown'
        if not recovery_allowed and s.get('navigation_requires_stand') is not False:
            return 'navigation_stand_required_or_unknown'
        if require_lease and not self.fresh(self.lease_at, now, self.timeouts['lease']):
            return 'operator_lease_stale'
        return None

    def latch_hold(self, startup=False):
        self.hold_latched = True
        self.hold_preview_allowed = startup is True
        self.disarm('emergency_hold_latched')
        self.zero_pending = self.hardware_enabled

    def release_hold(self):
        self.hold_latched = False
        self.hold_preview_allowed = False
        self.disarm('hold_released_new_RL_and_navigation_arm_required')

    def hold_authority(self, now):
        """Stopping needs no browser lease; board ownership and state still apply."""
        if not self.hardware_enabled:
            return 'startup_hardware_disabled'
        reason = self.authority(now, require_lease=False)
        if reason:
            return reason
        if self.status.get('mode') != 'motion' or self.status.get('state') not in ('RL', 'STAND', 'HOLD', 'STANDING'):
            return 'hold_state_not_allowed'
        return None

    def hold_confirmed(self, now):
        return (self.hold_authority(now) is None and self.status.get('state') == 'HOLD')

    def motion_readiness(self, now):
        reason = self.authority(now)
        if reason:
            return reason
        if self.status.get('mode') != 'motion' or self.status.get('state') != 'RL':
            return 'robot_not_motion_RL'
        if self.status.get('policy_id') != 'terrain':
            return 'terrain_policy_unconfirmed'
        if not self.fresh(self.odom_at, now, self.timeouts['odom']):
            return 'odometry_stale_or_invalid'
        return None

    def readiness(self, now, mode=None):
        if self.hold_latched:
            return 'emergency_hold_latched'
        reason = self.motion_readiness(now)
        if reason:
            return reason
        mode = mode or self.arm_mode or 'navigation'
        if mode == 'relocalization_scan':
            return None if self.scan_enabled else 'startup_scan_disabled'
        if mode != 'navigation':
            return 'unknown_arm_mode'
        if (self.require_map_localization and
                (self.map_key is None or not self.fresh(self.localization_at,now,self.timeouts['localization']))):
            return 'map_localization_unverified_or_stale'
        if not self.fresh(self.controller_at, now, self.timeouts['controller']):
            return 'navigation_controller_stale'
        if not (self.controller_text.startswith('track ') or self.controller_text.startswith('hold: within ')):
            return 'navigation_controller_not_ready'
        return None

    def arm(self, enable, now, mode='navigation'):
        if not enable:
            self.disarm('operator_disarmed')
            return True, self.last_reason
        if not self.hardware_enabled:
            return False, 'startup_hardware_disabled'
        reason = self.readiness(now, mode)
        if reason:
            self.disarm(reason)
            return False, reason
        self.disarm('new_arm_barrier')
        self.armed, self.armed_at = True, now
        self.arm_mode = mode
        self.last_reason = 'armed_waiting_new_candidate'
        return True, self.last_reason

    def submit_candidate(self, components, now, source='navigation'):
        if self.hold_latched and not self.hold_preview_allowed:
            self.candidate, self.candidate_at = ZERO, None
            return None
        if self.armed and source != self.arm_mode:
            return None  # a navigation stream cannot replace a collection turn
        if len(components) != 6 or any(type(x) not in (int, float) or not math.isfinite(x) for x in components):
            self.disarm('candidate_nonfinite_or_invalid')
            return None
        vx, vy, vz, wx, wy, wz = components
        if any(abs(x) > 1e-9 for x in (vz, wx, wy)):
            self.disarm('unused_twist_components_nonzero')
            return None
        self.check(now)
        fwd, back, lateral, yaw = self.limits
        self.candidate = (max(-back, min(fwd, vx)), max(-lateral, min(lateral, vy)), max(-yaw, min(yaw, wz)))
        self.candidate_at = now
        if self.armed and self.hardware_enabled and not self.readiness(now):
            self.last_reason = 'armed_current_candidate'
            return self.candidate
        return None

    def check(self, now):
        if self.armed:
            reason = self.readiness(now)
            if not reason:
                candidate_clock = self.candidate_at if self.candidate_at is not None else self.armed_at
                if not self.fresh(candidate_clock, now, self.timeouts['candidate']):
                    reason = 'candidate_stale'
            if reason:
                self.disarm(reason)

    def tick(self, now):
        self.check(now)
        preview = self.candidate if (not self.hold_latched or self.hold_preview_allowed) and self.fresh(self.candidate_at, now, self.timeouts['candidate']) else ZERO
        real_zero = ZERO if self.zero_pending and self.hardware_enabled else None
        self.zero_pending = False
        return preview, real_zero

    def action_allowed(self, action, now):
        if self.hold_latched:
            return 'emergency_hold_latched'
        if action not in ACTIONS:
            return 'unknown_action'
        if not self.hardware_enabled:
            return 'startup_hardware_disabled'
        reason = self.authority(now, recovery_allowed=(action in ('stand', 'stop')))
        if reason:
            return reason
        state, mode = self.status.get('state'), self.status.get('mode')
        if action == 'stand' and state not in ('OBSERVE', 'STOPPED', 'DAMPED', 'STAND', 'HOLD', 'RL'):
            return 'stand_state_not_allowed'
        if action == 'start_rl' and (mode != 'motion' or state not in ('STAND', 'HOLD', 'RL')):
            return 'start_rl_requires_STAND_or_HOLD'
        if action == 'hold' and (mode != 'motion' or state not in ('RL', 'STAND', 'HOLD', 'STANDING')):
            return 'hold_state_not_allowed'
        if action == 'lie_down' and (mode != 'motion' or state not in ('RL', 'STAND', 'HOLD', 'STANDING')):
            return 'lie_down_state_not_allowed'
        return None

    def action_confirmed(self, action, epoch, after, now):
        if self.epoch != epoch or self.status_at is None or self.status_at <= after or self.authority(now, recovery_allowed=True):
            return False
        state, mode = self.status.get('state'), self.status.get('mode')
        if action == 'stop':
            return mode == 'observe' and state in ('OBSERVE', 'STOPPED', 'DAMPED')
        if action == 'lie_down':
            return state == 'DAMPED'
        expected = {'stand': 'STAND', 'start_rl': 'RL', 'hold': 'HOLD'}[action]
        return mode == 'motion' and state == expected

    def snapshot(self, now):
        self.check(now)
        return {'schema': 'qdog.c1.guard/1', 'hardware_enabled': self.hardware_enabled,
                'arm_mode': self.arm_mode, 'scan_enabled': self.scan_enabled,
                'map_localization_required': self.require_map_localization,
                'map_localization_fresh': self.fresh(self.localization_at,now,self.timeouts['localization']),
                'map_id': self.map_key[0] if self.map_key else None,
                'map_revision': self.map_key[1] if self.map_key else None,
                'armed': self.armed, 'reason': self.last_reason,
                'emergency_hold_latched': self.hold_latched,
                'eligible': self.readiness(now) is None,
                'blocked_by': self.readiness(now), 'epoch': self.epoch,
                'generation': self.generation, 'operator_session_id': self.session,
                'operator_lease_fresh': self.fresh(self.lease_at, now, self.timeouts['lease']),
                'robot_status_fresh': self.fresh(self.status_at, now, self.timeouts['status']),
                'controller_status': self.controller_text,
                'battery': dict(self.battery),
                'tcp_adapter': 'bundled_vendor_c1_navigation_bridge',
                'protocol_available': True,
                'preview_only': not self.hardware_enabled}
