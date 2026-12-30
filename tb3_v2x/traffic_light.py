#!/usr/bin/env python3
"""Central infrastructure node: a V2X traffic light at the intersection.

Fixed cycle   EW green -> EW yellow -> all red -> NS green -> NS yellow -> all red
Broadcasts    SPaT (signal phase and timing) at 10 Hz over the radio (/infra/v2x/out)
Listens       /infra/v2x/in for priority requests from emergency robots:
              {"type": "prio_req", "sender": "robot3", "axis": "EW"}
              {"type": "prio_clear", "sender": "robot3"}
Clearance: the all-red phase is held until no robot is inside the box, using
the robots' V2V/V2I beacons (BSMs), so slow robots always clear it.
Emergency priority: the other axis is cut short (min green, then yellow and all
red), the requested axis turns green and is held until the robot sends
prio_clear (or a timeout), then the normal cycle resumes.

Also publishes the true light state on /v2x/light_truth (for the metrics, not
through the radio) and RViz markers on /v2x/markers.
"""
import json

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .common import ARM, BOX, HALF, LANE, STOP, in_box

RGB = {'green': (0.15, 0.85, 0.3), 'yellow': (1.0, 0.8, 0.1), 'red': (0.9, 0.15, 0.1)}


class TrafficLight(Node):
    def __init__(self):
        super().__init__('traffic_light')
        self.declare_parameter('green_s', 10.0)
        self.declare_parameter('yellow_s', 2.0)
        self.declare_parameter('allred_s', 1.5)
        self.declare_parameter('min_green_s', 2.0)    # shortest green before a priority cut
        self.declare_parameter('prio_timeout_s', 30.0)
        self.declare_parameter('max_clear_s', 12.0)    # longest all-red hold for box clearance
        g = lambda k: self.get_parameter(k).value
        self.G, self.Y, self.R = g('green_s'), g('yellow_s'), g('allred_s')
        self.min_g, self.prio_to = g('min_green_s'), g('prio_timeout_s')
        self.max_clear = g('max_clear_s')
        self.bsm = {}                 # robot -> (x, y, rx time), from the radio
        self.cycle = [('EW', 'green'), ('EW', 'yellow'), (None, 'allred'),
                      ('NS', 'green'), ('NS', 'yellow'), (None, 'allred')]
        self.idx = 0
        self.t_phase = None
        self.prio = None              # {'robot', 'axis', 't'}
        self.preemptions = 0
        self.seq = 0
        self.out = self.create_publisher(String, '/infra/v2x/out', 10)
        self.truth = self.create_publisher(String, '/v2x/light_truth', 10)
        self.mk = self.create_publisher(MarkerArray, '/v2x/markers', 10)
        self.create_subscription(String, '/infra/v2x/in', self.on_rx, 50)
        self.create_timer(0.1, self.step)
        self.create_timer(1.0, self.static_markers)
        self.get_logger().info(f'traffic light up: green {self.G}s, yellow {self.Y}s, all-red {self.R}s')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def dur(self, i):
        return {'green': self.G, 'yellow': self.Y, 'allred': self.R}[self.cycle[i][1]]

    def go(self, i):
        self.idx = i % len(self.cycle)
        self.t_phase = self.now()
        ax, c = self.cycle[self.idx]
        self.get_logger().info(f'phase -> {ax or "ALL"} {c}' +
                               (f'  (priority for {self.prio["robot"]})' if self.prio else ''))

    def on_rx(self, msg):
        try:
            m = json.loads(msg.data)
        except ValueError:
            return
        if m.get('type') == 'bsm':
            self.bsm[m['sender']] = (m['x'], m['y'], self.now())
        elif m.get('type') == 'prio_req':
            if self.prio is None:
                self.prio = {'robot': m['sender'], 'axis': m['axis'], 't': self.now()}
                self.preemptions += 1
                self.get_logger().warn(f'EMERGENCY priority request from {m["sender"]} on {m["axis"]}')
            elif self.prio['robot'] == m['sender']:
                self.prio['axis'] = m['axis']
        elif m.get('type') == 'prio_clear' and self.prio and self.prio['robot'] == m['sender']:
            self.get_logger().info(f'{m["sender"]} cleared the intersection, normal cycle resumes')
            self.prio = None

    def state(self):
        ax, c = self.cycle[self.idx]
        sig = {'EW': 'red', 'NS': 'red'}
        if ax:
            sig[ax] = c
        return sig

    def box_busy(self):
        t = self.now()
        return any(t - rt < 1.0 and in_box(x * 0.72, y * 0.72) for x, y, rt in self.bsm.values())

    def step(self):
        t = self.now()
        if self.t_phase is None:
            self.t_phase = t
        if self.prio and t - self.prio['t'] > self.prio_to:
            self.get_logger().warn('priority timed out')
            self.prio = None
        ax, c = self.cycle[self.idx]
        el = t - self.t_phase
        p = self.prio['axis'] if self.prio else None
        if c == 'green' and p == ax:
            pass                                        # hold green for the emergency robot
        elif c == 'green' and p and p != ax and el >= self.min_g:
            self.go(self.idx + 1)                       # cut the other axis short
        elif c == 'allred' and self.box_busy() and el < self.max_clear:
            pass                                        # wait until the box is empty
        elif el >= self.dur(self.idx):
            nxt = self.idx + 1
            if c == 'allred' and p:
                nxt = self.cycle.index((p, 'green'))    # next green goes to the emergency axis
            self.go(nxt)
        ax, c = self.cycle[self.idx]
        sig = self.state()
        left = max(0.0, self.dur(self.idx) - (t - self.t_phase))
        self.seq += 1
        m = {'type': 'spat', 'sender': 'infra', 'seq': self.seq, 'EW': sig['EW'], 'NS': sig['NS'],
             'phase': f'{ax or "ALL"}_{c}'.upper(), 't_left': round(left, 1),
             'prio': self.prio['robot'] if self.prio else None,
             'preemptions': self.preemptions}
        s = String(data=json.dumps(m))
        self.out.publish(s)
        self.truth.publish(s)
        self.light_markers(sig)

    def marker(self, mid, mtype, frame='world'):
        mk = Marker()
        mk.header.frame_id = frame
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = 'v2x', mid, mtype, Marker.ADD
        mk.pose.orientation.w = 1.0
        return mk

    def light_markers(self, sig):
        arr = MarkerArray()
        # one lamp per approach, on the right-hand corner before the stop line
        lamps = {'E': (-STOP - 0.1, -HALF - 0.12, 'EW'), 'W': (STOP + 0.1, HALF + 0.12, 'EW'),
                 'N': (HALF + 0.12, -STOP - 0.1, 'NS'), 'S': (-HALF - 0.12, STOP + 0.1, 'NS')}
        for i, (d, (x, y, ax)) in enumerate(lamps.items()):
            mk = self.marker(100 + i, Marker.SPHERE)
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = x, y, 0.25
            mk.scale.x = mk.scale.y = mk.scale.z = 0.22
            r, g, b = RGB[sig[ax]]
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = r, g, b, 1.0
            arr.markers.append(mk)
        txt = self.marker(110, Marker.TEXT_VIEW_FACING)
        txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = 0.0, 0.0, 0.9
        txt.scale.z = 0.22
        txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
        ax, c = self.cycle[self.idx]
        txt.text = f'{ax or "ALL"} {c.upper()}' + (f'  |  PRIORITY {self.prio["robot"]}' if self.prio else '')
        arr.markers.append(txt)
        self.mk.publish(arr)

    def static_markers(self):
        arr = MarkerArray()
        lines = self.marker(1, Marker.LINE_LIST)
        lines.scale.x = 0.03
        lines.color.r = lines.color.g = lines.color.b = 0.9
        lines.color.a = 1.0
        P = lambda x, y: Point(x=float(x), y=float(y), z=0.01)
        # stop lines (right-hand half of each approach)
        for (x1, y1, x2, y2) in [(-STOP, -HALF, -STOP, 0.0), (STOP, 0.0, STOP, HALF),
                                 (0.0, -STOP, HALF, -STOP), (-HALF, STOP, 0.0, STOP)]:
            lines.points += [P(x1, y1), P(x2, y2)]
        # road edges
        for s in (-1, 1):
            lines.points += [P(-ARM, s * HALF), P(-HALF, s * HALF), P(HALF, s * HALF), P(ARM, s * HALF),
                             P(s * HALF, -ARM), P(s * HALF, -HALF), P(s * HALF, HALF), P(s * HALF, ARM)]
        arr.markers.append(lines)
        box = self.marker(2, Marker.LINE_STRIP)
        box.scale.x = 0.02
        box.color.r, box.color.g, box.color.b, box.color.a = 1.0, 0.8, 0.1, 0.8
        box.points = [P(-BOX, -BOX), P(BOX, -BOX), P(BOX, BOX), P(-BOX, BOX), P(-BOX, -BOX)]
        arr.markers.append(box)
        lanes = self.marker(3, Marker.LINE_LIST)
        lanes.scale.x = 0.015
        lanes.color.r, lanes.color.g, lanes.color.b, lanes.color.a = 0.6, 0.6, 0.6, 0.6
        for s in (-1, 1):
            lanes.points += [P(-ARM, s * LANE), P(ARM, s * LANE), P(s * LANE, -ARM), P(s * LANE, ARM)]
        arr.markers.append(lanes)
        self.mk.publish(arr)


def main():
    rclpy.init()
    node = TrafficLight()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
