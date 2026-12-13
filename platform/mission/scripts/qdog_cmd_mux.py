#!/usr/bin/env python3
"""Independent 50 Hz command arbiter; the only production /cmd_vel publisher."""

import json
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from control_core import VelocityMuxCore

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class MuxNode:
    def __init__(self):
        self.hardware = bool(rospy.get_param('~hardware', False))
        # Physical HOLD confirmation can take longer than the simulation contact ack.
        self.core = VelocityMuxCore(hold_ack_timeout=8.0 if self.hardware else 0.6)
        self.webui_session = None
        self.estop_token = None
        self.lock = threading.RLock()
        # On the robot, qdog_c1_interface is the only /cmd_vel publisher.
        self.cmd_pub = None if self.hardware else rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.state_pub = rospy.Publisher('/qdog/control/state', String, queue_size=1, latch=True)
        self.hold_pub = rospy.Publisher('/c1/hold', String, queue_size=1)
        rospy.Subscriber('/qdog/teleop/cmd_vel', Twist, self._teleop, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('/qdog/nav/cmd_vel', Twist, self._nav, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('/qdog/control/request', String, self._request, queue_size=10, tcp_nodelay=True)
        rospy.Subscriber('/qdog/control/heartbeat', String, self._heartbeat, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('/c1/hold_state', String, self._hold, queue_size=1, tcp_nodelay=True)
        if self.hardware:
            rospy.Subscriber('/qdog/c1/guard_status', String, self._guard, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('/qdog/odom', Odometry, self._odom, queue_size=1, tcp_nodelay=True)

    def _teleop(self, msg):
        with self.lock:
            self.core.input('teleop', msg.linear.x, msg.angular.z, time.monotonic())

    def _nav(self, msg):
        with self.lock:
            self.core.input('nav', msg.linear.x, msg.angular.z, time.monotonic())

    def _request(self, msg):
        try:
            request = json.loads(msg.data)
            op = request['op']
        except (ValueError, KeyError, TypeError):
            return
        if op not in ('teleop_on', 'teleop_off', 'nav_on', 'nav_off', 'estop', 'unlock', 'sim_reset'):
            return
        with self.lock:
            accepted = self.core.request(op, time.monotonic())
            if accepted and op == 'estop' and isinstance(request.get('token'), str):
                self.estop_token = request['token']
            elif accepted and op == 'sim_reset':
                self.estop_token = None
        if accepted and op == 'unlock':
            self.hold_pub.publish(String(data='unlock'))

    def _heartbeat(self, msg):
        try:
            session = json.loads(msg.data)['session']
        except (TypeError, ValueError, KeyError):
            return
        if not isinstance(session, str) or not session:
            return
        with self.lock:
            if self.webui_session is not None and session != self.webui_session:
                if self.core.mode in ('TELEOP', 'NAV'):
                    self.core.request('teleop_off' if self.core.mode == 'TELEOP' else 'nav_off', time.monotonic())
            self.webui_session = session
            self.core.heartbeat(time.monotonic())

    def _hold(self, msg):
        if self.hardware:
            return
        with self.lock:
            self.core.update_hold(msg.data, time.monotonic())

    def _guard(self, msg):
        try:
            hold = json.loads(msg.data).get('emergency_hold') or {}
        except (TypeError, ValueError):
            return
        if hold.get('confirmed') is True:
            state = 'locked'
        elif self.core.mode in ('BRAKING', 'LOCKED', 'RECOVERING') and self.core.brake_to == 'LOCKED':
            state = 'waiting_contact'
        else:
            state = 'off'
        with self.lock:
            self.core.update_hold(state, time.monotonic())

    def _call_hold(self, service_name):
        from std_srvs.srv import Trigger
        try:
            rospy.wait_for_service(service_name, timeout=1.0)
            rospy.ServiceProxy(service_name, Trigger)()
        except (rospy.ROSException, rospy.ServiceException) as exc:
            rospy.logwarn('C1 %s failed: %s', service_name, exc)

    def _odom(self, msg):
        v = msg.twist.twist.linear
        with self.lock:
            self.core.odom(math.hypot(v.x, v.y), time.monotonic())

    def run(self):
        next_state = 0.0
        while not rospy.is_shutdown():
            now = time.monotonic()
            with self.lock:
                vx, wz, hold_action = self.core.tick(now)
                state = self.core.state()
                state['estop_token'] = self.estop_token
            twist = Twist()
            twist.linear.x, twist.angular.z = vx, wz
            hardware = getattr(self, 'hardware', False)
            if getattr(self, 'cmd_pub', None) is not None:
                self.cmd_pub.publish(twist)
            if hold_action == 'lock' and hardware:
                threading.Thread(target=self._call_hold, args=('/qdog/c1/emergency_hold',), daemon=True).start()
            elif hold_action == 'unlock' and hardware:
                threading.Thread(target=self._call_hold, args=('/qdog/c1/release_hold',), daemon=True).start()
            elif hold_action:
                self.hold_pub.publish(String(data=hold_action))
            if now >= next_state:
                self.state_pub.publish(String(data=json.dumps(state, separators=(',', ':'))))
                next_state = now + 0.2
            time.sleep(0.02)


def main():
    rospy.init_node('qdog_cmd_mux')
    MuxNode().run()


if __name__ == '__main__':
    main()
