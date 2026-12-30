#!/usr/bin/env python3
"""Logs Task 4 metrics (ground truth from Gazebo) and prints a summary on exit.

Every 0.1 s it checks each robot's true position against the true light state:
  crossing            robot passes its stop line (counted per robot = throughput)
  red_light_violation it passed the stop line while its light was red
  wait time           time stopped before the line until it crossed
  box conflict        an EW robot and an NS robot inside the box at the same time
  collision           two robots closer than 0.22 m (centre to centre)
Emergency crossings (emergency robot inside its window) are counted apart, so
their wait can be compared with normal crossings.
CSV every 0.5 s, events CSV and summary JSON go to ~/task4_results/.
It also publishes RViz markers for the robots (/v2x/robot_markers).
"""
import csv
import json
import math
import os
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .common import COLLISION_DIST, COLORS, axis, dist_to_stop, in_box, robots, yaw_from_quat


class Metrics(Node):
    def __init__(self):
        super().__init__('task4_metrics')
        self.declare_parameter('num_robots', 3)
        self.declare_parameter('out_dir', os.path.expanduser('~/task4_results'))
        self.declare_parameter('duration_s', 0.0)
        self.declare_parameter('label', '')
        self.names = robots(self.get_parameter('num_robots').value)
        out = self.get_parameter('out_dir').value
        os.makedirs(out, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        lab = self.get_parameter('label').value
        tag = f'{stamp}_{lab}' if lab else stamp
        self.csv_path = os.path.join(out, f'run_{tag}.csv')
        self.ev_path = os.path.join(out, f'events_{tag}.csv')
        self.sum_path = os.path.join(out, f'summary_{tag}.json')
        self.gt, self.st, self.light, self.v2x = {}, {}, None, {}
        self.prev_ds = {}
        self.wait_start = {}
        self.events = []
        self.min_d = 99.0
        self.coll = 0
        self.conflict = 0
        self.prio_seen = set()
        self.t0 = None
        self.k = 0
        self.create_subscription(ModelStates, '/gazebo/model_states', self.on_states, 10)
        self.create_subscription(String, '/v2x/light_truth',
                                 lambda m: setattr(self, 'light', json.loads(m.data)), 10)
        self.create_subscription(String, '/v2x/stats', lambda m: self.v2x.update(json.loads(m.data)), 10)
        for n in self.names:
            self.create_subscription(String, f'/{n}/agent_state',
                                     lambda m, n=n: self.st.__setitem__(n, json.loads(m.data)), 10)
        self.mk = self.create_publisher(MarkerArray, '/v2x/robot_markers', 10)
        self.fh = open(self.csv_path, 'w', newline='')
        self.w = None
        self.create_timer(0.1, self.sample)
        self.get_logger().info(f'logging to {self.csv_path}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_states(self, msg):
        for name, pose, tw in zip(msg.name, msg.pose, msg.twist):
            if name in self.names:
                self.gt[name] = (pose.position.x, pose.position.y,
                                 yaw_from_quat(pose.orientation), math.hypot(tw.linear.x, tw.linear.y))

    def sample(self):
        if len(self.gt) < len(self.names) or self.light is None or len(self.st) < len(self.names):
            return
        now = self.now()
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0
        dur = self.get_parameter('duration_s').value
        if dur > 0 and t > dur:
            raise SystemExit
        L = self.light
        if L.get('prio'):
            self.prio_seen.add(L['preemptions'])
        inside = {'EW': 0, 'NS': 0}
        for n in self.names:
            x, y, _, v = self.gt[n]
            s = self.st[n]
            d = s['dir']
            ds = dist_to_stop(d, x, y)
            sig = L[axis(d)]
            if in_box(x, y):
                inside[axis(d)] += 1
            # waiting before the line
            if 0.0 < ds < 0.6 and v < 0.02 and s.get('mode') != 'TURN':
                self.wait_start.setdefault(n, t)
            prev = self.prev_ds.get(n)
            if prev is not None and prev > 0.0 >= ds and abs(prev - ds) < 0.5:
                w = t - self.wait_start.pop(n, t)
                self.events.append({'t': round(t, 2), 'robot': n, 'dir': d, 'signal': sig,
                                    'violation': sig == 'red', 'wait_s': round(w, 2),
                                    'emergency': bool(s.get('emergency'))})
                self.get_logger().info(f'{n} crossed ({d}) on {sig}, waited {w:.1f} s' +
                                       (' [EMERGENCY]' if s.get('emergency') else ''))
            if ds > 0.6 or ds < -0.5:
                self.wait_start.pop(n, None)
            self.prev_ds[n] = ds
        if inside['EW'] and inside['NS']:
            self.conflict += 1
        for i, a in enumerate(self.names):
            for b in self.names[i + 1:]:
                dd = math.dist(self.gt[a][:2], self.gt[b][:2])
                self.min_d = min(self.min_d, dd)
                if dd < COLLISION_DIST:
                    self.coll += 1
        self.k += 1
        if self.k % 5 == 0:
            self.write_row(t)
        self.markers()

    def write_row(self, t):
        L = self.light
        row = {'t': round(t, 2), 'EW': L['EW'], 'NS': L['NS'], 'phase': L['phase'],
               'prio': L.get('prio') or ''}
        for n in self.names:
            x, y, _, v = self.gt[n]
            s = self.st[n]
            row.update({f'{n}_x': round(x, 3), f'{n}_y': round(y, 3), f'{n}_v': round(v, 3),
                        f'{n}_state': s['state'], f'{n}_dir': s['dir'],
                        f'{n}_emergency': int(bool(s.get('emergency')))})
        for k in ('delivery_rate', 'i2v_delivery_rate', 'v2i_delivery_rate', 'latency_ms'):
            row[f'v2x_{k}'] = self.v2x.get(k, '')
        if self.w is None:
            self.w = csv.DictWriter(self.fh, fieldnames=list(row))
            self.w.writeheader()
        self.w.writerow(row)

    def markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, n in enumerate(self.names):
            x, y, yaw, _ = self.gt[n]
            s = self.st[n]
            r, g, b = COLORS.get(n, (0.8, 0.8, 0.8))
            body = Marker()
            body.header.frame_id, body.header.stamp = 'world', stamp
            body.ns, body.id, body.type = 'robots', i, Marker.CYLINDER
            body.pose.position.x, body.pose.position.y, body.pose.position.z = x, y, 0.08
            body.pose.orientation.w = 1.0
            body.scale.x, body.scale.y, body.scale.z = 0.2, 0.2, 0.16
            body.color.r, body.color.g, body.color.b, body.color.a = r, g, b, 1.0
            txt = Marker()
            txt.header.frame_id, txt.header.stamp = 'world', stamp
            txt.ns, txt.id, txt.type = 'labels', i, Marker.TEXT_VIEW_FACING
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = x, y, 0.45
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.16
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            txt.text = f'{n} {s["state"]}' + (' EMERGENCY' if s.get('emergency') else '')
            arr.markers += [body, txt]
        self.mk.publish(arr)

    def summary(self):
        ev = self.events
        norm = [e for e in ev if not e['emergency']]
        emer = [e for e in ev if e['emergency']]
        waited = [e['wait_s'] for e in norm if e['wait_s'] > 0.05]
        mean = lambda xs: round(sum(xs) / len(xs), 2) if xs else 0.0
        s = {
            'duration_s': round(self.now() - self.t0, 1) if self.t0 else 0,
            'crossings': len(ev),
            'crossings_per_robot': {n: sum(e['robot'] == n for e in ev) for n in self.names},
            'red_light_violations': sum(e['violation'] for e in ev),
            'box_conflict_samples': self.conflict,
            'collision_samples': self.coll,
            'min_robot_distance_m': round(self.min_d, 3),
            'mean_wait_per_robot_s': {n: mean([e['wait_s'] for e in ev if e['robot'] == n])
                                      for n in self.names},
            'stops_per_robot': {n: sum(e['robot'] == n and e['wait_s'] > 0.05 for e in ev)
                                for n in self.names},
            'normal_mean_wait_s': mean([e['wait_s'] for e in norm]),
            'normal_mean_wait_when_stopped_s': mean(waited),
            'normal_stops': len(waited),
            'emergency_crossings': len(emer),
            'emergency_mean_wait_s': mean([e['wait_s'] for e in emer]),
            'preemptions': (self.light or {}).get('preemptions', 0),
            'v2x': self.v2x,
            'csv': self.csv_path,
        }
        return s

    def close(self):
        self.fh.close()
        with open(self.ev_path, 'w', newline='') as f:
            if self.events:
                w = csv.DictWriter(f, fieldnames=list(self.events[0]))
                w.writeheader()
                w.writerows(self.events)
        s = self.summary()
        with open(self.sum_path, 'w') as f:
            json.dump(s, f, indent=2)
        print('\n===== TASK 4 SUMMARY =====\n' + json.dumps(s, indent=2), flush=True)


def main():
    rclpy.init()
    node = Metrics()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
