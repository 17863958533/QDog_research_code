"""Wall-clock velocity arbitration for the remote Qdog simulation.

This module has no ROS dependency so timing and state transitions can be tested
without a running simulator. Only qdog_cmd_mux publishes the selected velocity.
"""

import math


def approach(current, target, change):
    return current + max(-change, min(change, target - current))


class VelocityMuxCore:
    INPUT_TIMEOUT = 0.3
    WEBUI_TIMEOUT = 0.5
    BRAKE_TIMEOUT = 1.0
    STOP_SPEED = 0.05
    MAX_DECEL = 1.0
    MAX_ACCEL = 1.0
    MAX_ANG_RATE = 1.5

    def __init__(self, hold_ack_timeout=0.6):
        self.hold_ack_timeout = hold_ack_timeout
        self.mode = "IDLE"
        self.hold_state = "unknown"
        self.brake_to = "IDLE"
        self.brake_at = None
        self.hold_request_at = None
        self.hold_failed = False
        self.manual_retry_lock = False
        self.unlock_request_at = None
        self.unlock_retried = False
        self.relock_after_recovery = False
        self.error = ""
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.teleop = (0.0, 0.0)
        self.teleop_at = None
        self.nav = (0.0, 0.0)
        self.nav_at = None
        self.webui_at = None
        self.odom_speed = None
        self.odom_at = None
        self.last_tick = None

    def heartbeat(self, now):
        self.webui_at = now

    def input(self, source, linear_x, angular_z, now):
        if source not in ("teleop", "nav") or not all(math.isfinite(v) for v in (linear_x, angular_z)):
            return
        if source == "teleop":
            self.teleop = (max(-1.0, min(1.0, linear_x)), max(-0.5, min(0.5, angular_z)))
            self.teleop_at = now
        else:
            self.nav = (max(-1.5, min(1.5, linear_x)), max(-1.5, min(1.5, angular_z)))
            self.nav_at = now

    def odom(self, speed, now):
        if math.isfinite(speed):
            self.odom_speed, self.odom_at = abs(speed), now

    def request(self, op, now):
        if op == "sim_reset":
            self.mode, self.hold_state, self.brake_to = "IDLE", "unknown", "IDLE"
            self.linear_x = self.angular_z = 0.0
            self.teleop_at = self.nav_at = None
            self.hold_failed = False
            self.manual_retry_lock = False
            self.error = ""
            return True
        if op == "estop":
            if self.mode != "LOCKED" and not (self.mode == "BRAKING" and self.brake_to == "LOCKED"):
                self.mode, self.brake_to, self.brake_at = "BRAKING", "LOCKED", now
                self.hold_request_at = None
            elif self.mode == "BRAKING" and (
                self.hold_state == "contact_timeout" or self.error == "hold_ack_timeout"
            ):
                self.hold_failed = False
                self.manual_retry_lock = True
                self.hold_request_at = None
                if self.error == "hold_ack_timeout":
                    self.error = ""
            self.teleop = self.nav = (0.0, 0.0)
            self.teleop_at = self.nav_at = None
            return True
        if op == "teleop_on" and self.mode == "IDLE" and self.hold_state == "off":
            self.mode, self.teleop_at = "TELEOP", None
            return True
        if op == "nav_on" and self.mode == "IDLE" and self.hold_state == "off":
            self.mode, self.nav_at = "NAV", None
            return True
        if (op == "teleop_off" and self.mode == "TELEOP") or (op == "nav_off" and self.mode == "NAV"):
            self.mode, self.brake_to, self.brake_at = "BRAKING", "IDLE", now
            self.teleop_at = self.nav_at = None
            return True
        if op == "unlock" and self.mode == "LOCKED" and self.hold_state == "locked":
            self.mode = "RECOVERING"
            self.relock_after_recovery = False
            self.unlock_request_at, self.unlock_retried = now, False
            return True
        return False

    def update_hold(self, state, now=None):
        if state not in ("off", "locked", "recovering", "waiting_contact", "contact_timeout"):
            return
        self.hold_state = state
        if state in ("waiting_contact", "contact_timeout"):
            if self.mode != "BRAKING" or self.brake_to != "LOCKED":
                self.mode, self.brake_to = "BRAKING", "LOCKED"
                self.brake_at = self.last_tick if now is None else now
                self.linear_x = self.angular_z = 0.0
            if self.hold_request_at is None:
                self.hold_request_at = self.last_tick if now is None else now
            if state == "waiting_contact" and not self.hold_failed:
                self.error = ""
            if state == "contact_timeout":
                self.hold_failed = True
                self.error = "hold_contact_timeout"
        elif self.mode == "BRAKING" and self.brake_to == "LOCKED" and self.hold_request_at is not None and state == "locked":
            self.mode, self.error = "LOCKED", ""
        elif state == "locked" and self.mode not in ("LOCKED", "RECOVERING"):
            self.mode, self.brake_to = "LOCKED", "LOCKED"
            self.linear_x = self.angular_z = 0.0
            self.error = "external_hold"
        elif state == "recovering" and self.mode != "RECOVERING":
            self.relock_after_recovery = self.mode == "LOCKED" or (
                self.mode == "BRAKING" and self.brake_to == "LOCKED")
            self.mode = "RECOVERING"
            self.linear_x = self.angular_z = 0.0
            self.error = "external_recovery"
        elif self.mode == "LOCKED" and state == "off":
            self.mode, self.brake_to = "BRAKING", "LOCKED"
            self.brake_at = self.last_tick if now is None else now
            self.hold_request_at = None
            self.error = "hold_state_lost"
        if self.mode == "RECOVERING" and state == "off":
            if self.relock_after_recovery:
                self.mode, self.brake_to = "BRAKING", "LOCKED"
                self.brake_at = self.last_tick if now is None else now
                self.hold_request_at = None
                self.error = "hold_state_lost"
            else:
                self.mode, self.error = "IDLE", ""

    def tick(self, now):
        """Return (linear_x, angular_z, hold_action), preserving actual dt."""
        dt = 0.0 if self.last_tick is None else max(0.0, now - self.last_tick)
        self.last_tick = now
        webui_fresh = self.webui_at is not None and now - self.webui_at < self.WEBUI_TIMEOUT
        if not webui_fresh and self.mode in ("TELEOP", "NAV"):
            self.request("teleop_off" if self.mode == "TELEOP" else "nav_off", now)

        target = (0.0, 0.0)
        if self.mode == "TELEOP" and self.teleop_at is not None and now - self.teleop_at < self.INPUT_TIMEOUT:
            target = self.teleop
        elif self.mode == "NAV" and self.nav_at is not None and now - self.nav_at < self.INPUT_TIMEOUT:
            target = self.nav
        linear_rate = self.MAX_DECEL if abs(target[0]) < abs(self.linear_x) else self.MAX_ACCEL
        self.linear_x = approach(self.linear_x, target[0], linear_rate * dt)
        self.angular_z = approach(self.angular_z, target[1], self.MAX_ANG_RATE * dt)
        if self.mode == "LOCKED" and self.hold_state != "locked":
            self.linear_x = self.angular_z = 0.0

        hold_action = None
        if self.mode == "BRAKING":
            stopped = self.odom_at is not None and now - self.odom_at < 0.3 and self.odom_speed < self.STOP_SPEED
            timed_out = self.brake_at is not None and now - self.brake_at >= self.BRAKE_TIMEOUT
            output_zero = abs(self.linear_x) < self.STOP_SPEED and abs(self.angular_z) < self.STOP_SPEED
            if self.brake_to == "LOCKED":
                if self.manual_retry_lock and output_zero:
                    self.manual_retry_lock = False
                    self.hold_request_at = now
                    hold_action = "lock"
                elif self.hold_failed or self.hold_state in ("waiting_contact", "contact_timeout"):
                    pass
                elif self.hold_request_at is None and output_zero and (stopped or timed_out):
                    self.hold_request_at = now
                    hold_action = "lock"
                elif self.hold_request_at is not None and now - self.hold_request_at >= self.hold_ack_timeout and not self.error:
                    self.error = "hold_ack_timeout"
            elif output_zero and (stopped or timed_out):
                self.mode = "IDLE"
        elif self.mode == "RECOVERING" and self.hold_state == "locked" and self.unlock_request_at is not None:
            if now - self.unlock_request_at >= 1.5:
                self.mode, self.error = "LOCKED", "unlock_ack_timeout"
            elif now - self.unlock_request_at >= 0.7 and not self.unlock_retried:
                self.unlock_retried = True
                hold_action = "unlock"
        return self.linear_x, self.angular_z, hold_action

    def state(self):
        return {"mode": self.mode, "hold_state": self.hold_state, "linear_x": self.linear_x,
                "angular_z": self.angular_z, "error": self.error,
                "estop": self.brake_to == "LOCKED" and self.mode in ("BRAKING", "LOCKED", "RECOVERING")}
