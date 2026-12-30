#!/usr/bin/env python3
"""One robot at the V2X intersection.

Drives along its right-hand lane, through the intersection to the end of the
road, turns around and comes back, again and again. On the way it:
  * listens to the traffic light's SPaT over I2V and stops at the stop line on
    red (and on yellow if it can still stop); no signal for 1 s = treat as red
  * keeps a gap to the robot ahead in the same lane, using the others' V2V beacons
  * stops if the LiDAR sees something right in front (last-resort safety)
  * as the emergency robot (during the emergency window) asks the light for
    priority over V2I when it approaches, and clears the request once through
Its own position comes from wheel odometry, placed in the shared "world" frame
at its spawn pose.
"""
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .common import (BOX, DIR_YAW, LANE, OPPOSITE, SPAWN, TURN_AT, along, axis, dir_from_yaw,
                     dist_to_stop, lateral, wrap, yaw_from_quat)


class Agent(Node):
    def __init__(self):
        super().__init__('agent')
        self.declare_parameter('robot', 'robot1')
        self.declare_parameter('cruise', 0.18)          # m/s
        self.declare_parameter('emergency', False)      # this robot is the emergency vehicle
        self.declare_parameter('emergency_start', 60.0)  # s after start
        self.declare_parameter('emergency_end', 150.0)
        self.declare_parameter('emergency_speed', 0.21)
        self.declare_parameter('gap', 0.5)              # min gap to the robot ahead (m)
        self.declare_parameter('signal_timeout', 1.0)   # s without SPaT -> treat as red
        self.declare_parameter('request_priority', True)  # False: emergency speed but no V2I request
        self.declare_parameter('start_delay', 0.0)        # s to wait before driving off (varies traffic)
        g = lambda k: self.get_parameter(k).value
        self.name = g('robot')
        self.cruise, self.gap = g('cruise'), g('gap')
        self.is_em = g('emergency')
        self.em_win = (g('emergency_start'), g('emergency_end'))
        self.em_speed = g('emergency_speed')
        self.sig_to = g('signal_timeout')
        self.req_prio = g('request_priority')
        self.start_delay = g('start_delay')
        self.x0, self.y0, self.yaw0 = SPAWN[self.name]
        self.dir = dir_from_yaw(self.yaw0)
        self.mode = 'DRIVE'
        self.pose = None
        self.v_cmd = 0.0
        self.spat = None
        self.spat_t = -1e9
        self.others = {}             # name -> beacon dict (+ rx time)
        self.front = 9.9             # LiDAR min range ahead
        self.committed = False       # crossed the stop line, must clear the box
        self.prio_sent = False
        self.prio_last = -1e9
        self.clear_left = 0
        self.t0 = None
        self.state = 'START'
        ns = f'/{self.name}'
        self.cmd = self.create_publisher(Twist, f'{ns}/cmd_vel', 10)
        self.tx = self.create_publisher(String, f'{ns}/v2x/out', 10)
        self.st_pub = self.create_publisher(String, f'{ns}/agent_state', 10)
        self.create_subscription(Odometry, f'{ns}/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, f'{ns}/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, f'{ns}/v2x/in', self.on_rx, 50)
        self.create_timer(0.05, self.control)
        self.create_timer(0.1, self.beacon)
        self.create_timer(0.2, self.publish_state)
        self.get_logger().info(f'{self.name} up, heading {self.dir}' +
                               (f', EMERGENCY vehicle {self.em_win[0]:.0f}-{self.em_win[1]:.0f} s'
                                if self.is_em else ''))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def t(self):
        return 0.0 if self.t0 is None else self.now() - self.t0

    def emergency_active(self):
        return self.is_em and self.em_win[0] <= self.t() <= self.em_win[1]

    # ---------------- inputs
    def on_odom(self, m):
        p = m.pose.pose.position
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        x = self.x0 + c * p.x - s * p.y
        y = self.y0 + s * p.x + c * p.y
        yaw = wrap(self.yaw0 + yaw_from_quat(m.pose.pose.orientation))
        self.pose = (x, y, yaw)
        if self.t0 is None:
            self.t0 = self.now()

    def on_scan(self, m):
        best = 9.9
        for i, r in enumerate(m.ranges):
            a = wrap(m.angle_min + i * m.angle_increment)
            if abs(a) < math.radians(25) and m.range_min < r < best:
                best = r
        self.front = best

    def on_rx(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if d.get('type') == 'spat':
            if self.spat is None or d['seq'] > self.spat['seq']:
                self.spat, self.spat_t = d, self.now()
        elif d.get('type') == 'bsm':
            d['rx'] = self.now()
            self.others[d['sender']] = d

    # ---------------- outputs
    def send(self, d):
        d['sender'] = self.name
        self.tx.publish(String(data=json.dumps(d)))

    def beacon(self):
        if self.pose:
            x, y, yaw = self.pose
            self.send({'type': 'bsm', 'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 3),
                       'v': round(self.v_cmd, 3), 'dir': self.dir,
                       'emergency': self.emergency_active()})

    def publish_state(self):
        if not self.pose:
            return
        x, y, _ = self.pose
        sig = self.signal()
        self.st_pub.publish(String(data=json.dumps({
            'robot': self.name, 't': round(self.t(), 2), 'dir': self.dir, 'mode': self.mode,
            'state': self.state, 'signal': sig, 'ds': round(dist_to_stop(self.dir, x, y), 3),
            'emergency': self.emergency_active(), 'v': round(self.v_cmd, 3)})))

    def signal(self):
        if self.spat is None or self.now() - self.spat_t > self.sig_to:
            return 'none'
        return self.spat[axis(self.dir)]

    # ---------------- control
    def control(self):
        if not self.pose:
            return
        x, y, yaw = self.pose
        dt = 0.05
        tw = Twist()
        if self.t() < self.start_delay:
            self.state = 'START'
            self.cmd.publish(tw)
            return
        if self.mode == 'TURN':
            err = wrap(DIR_YAW[self.dir] - yaw)
            if abs(err) < 0.06:
                self.mode = 'DRIVE'
            else:
                tw.angular.z = max(-1.2, min(1.2, 2.0 * err))
                self.state = 'TURN'
                self.v_cmd = 0.0
                self.cmd.publish(tw)
                return

        d = self.dir
        a = along(d, x, y)
        if a >= TURN_AT:                                    # end of the road: turn around
            self.dir = OPPOSITE[d]
            self.mode = 'TURN'
            self.committed = False
            self.v_cmd = 0.0
            self.cmd.publish(Twist())
            return

        em = self.emergency_active()
        v = self.em_speed if em else self.cruise
        self.state = 'GO'
        ds = dist_to_stop(d, x, y)

        # 1) traffic light (I2V)
        if ds < -0.03:
            self.committed = True
        if a > BOX + 0.1:
            if self.committed and self.prio_sent:
                self.clear_left = 3                         # tell the light we are through
                self.prio_sent = False
            self.committed = False
        sig = self.signal()
        if not self.committed and ds > -0.03:
            # on yellow: go only if we reach the line before it turns red, else stop
            eta = ds / max(self.v_cmd, 0.05)
            late = sig == 'yellow' and eta > (self.spat or {}).get('t_left', 0.0) - 0.3
            must_stop = sig in ('red', 'none') or late
            if must_stop:
                v = min(v, max(0.0, 0.7 * (ds - 0.05)))
                if ds < 0.08:
                    v = 0.0
                if v < 0.02 and ds < 0.6:
                    self.state = {'red': 'WAIT_RED', 'yellow': 'WAIT_YELLOW',
                                  'none': 'NO_SIGNAL'}[sig]

        # 2) emergency priority request (V2I)
        if em and self.req_prio and not self.committed and 0.0 < ds < 2.5:
            ack = self.spat is not None and self.spat.get('prio') == self.name
            if not ack and self.now() - self.prio_last > 0.5:
                self.send({'type': 'prio_req', 'axis': axis(d)})
                self.prio_last = self.now()
            self.prio_sent = True
        if self.clear_left > 0:
            self.send({'type': 'prio_clear'})
            self.clear_left -= 1

        # 3) car following (V2V): robot ahead in the same lane
        for o in self.others.values():
            if self.now() - o['rx'] > 1.0:
                continue
            if o['dir'] == d and abs(lateral(d, o['x'], o['y']) - lateral(d, x, y)) < 0.2:
                gap = along(d, o['x'], o['y']) - a
                if 0.0 < gap < 1.5:
                    v = min(v, max(0.0, 0.8 * (gap - self.gap)))
                    if v < 0.02:
                        self.state = 'FOLLOW'
            # any robot in front of us (e.g. one turning round at the road end): slow, then stop
            dx, dy = o['x'] - x, o['y'] - y
            ahead = dx * math.cos(yaw) + dy * math.sin(yaw)
            side = -dx * math.sin(yaw) + dy * math.cos(yaw)
            if 0.0 < ahead < 0.9 and abs(side) < 0.3:
                v = min(v, max(0.0, 0.6 * (ahead - 0.4)))
                if v < 0.02:
                    self.state = 'YIELD'

        # 4) LiDAR safety stop
        if self.front < 0.22:
            v = 0.0
            self.state = 'BLOCKED'

        # lane keeping: steer to a point 0.4 m ahead on the lane centre
        lat = lateral(d, x, y)
        des = DIR_YAW[d] - math.atan2(lat, 0.4)
        w = max(-1.2, min(1.2, 2.5 * wrap(des - yaw)))
        # acceleration limit
        acc = 0.5 * dt
        self.v_cmd = max(self.v_cmd - 2 * acc, min(self.v_cmd + acc, v))
        tw.linear.x = self.v_cmd
        tw.angular.z = w if self.v_cmd > 0.01 else 0.5 * w
        self.cmd.publish(tw)


def main():
    rclpy.init()
    node = Agent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cmd.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()
