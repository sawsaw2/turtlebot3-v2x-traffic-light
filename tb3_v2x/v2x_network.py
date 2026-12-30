#!/usr/bin/env python3
"""Emulated V2X radio: vehicle-to-vehicle (V2V) and vehicle-to-infrastructure (V2I/I2V).

Senders publish JSON strings on
    /<robot>/v2x/out      robots (BSM beacons, priority requests)
    /infra/v2x/out        the traffic light (SPaT signal state)
and this node delivers each message to every other node's inbox
    /<robot>/v2x/in       /infra/v2x/in
like a radio channel: limited range, random packet loss and a latency.
Range uses the true positions from Gazebo (that is the "physics" of the radio);
the light sits at the intersection centre (0, 0).
Statistics are published as JSON on /v2x/stats once per second.
"""
import json
import math
import random

import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from std_msgs.msg import String

from .common import robots

INFRA = 'infra'


class V2XNetwork(Node):
    def __init__(self):
        super().__init__('v2x_network')
        self.declare_parameter('num_robots', 3)
        self.declare_parameter('range_v2v', 6.0)
        self.declare_parameter('range_i2v', 5.0)
        self.declare_parameter('loss_prob', 0.05)
        self.declare_parameter('latency_s', 0.05)
        self.declare_parameter('jitter_s', 0.02)
        self.declare_parameter('seed', 1)
        g = lambda k: self.get_parameter(k).value
        self.names = robots(g('num_robots'))
        self.nodes = self.names + [INFRA]
        self.r_v2v, self.r_i2v = g('range_v2v'), g('range_i2v')
        self.loss, self.lat, self.jit = g('loss_prob'), g('latency_s'), g('jitter_s')
        self.rng = random.Random(g('seed'))
        self.pos = {INFRA: (0.0, 0.0)}
        self.queue = []
        self.stats = {'sent': 0, 'delivered': 0, 'lost': 0, 'out_of_range': 0, 'lat_sum': 0.0,
                      'i2v_sent': 0, 'i2v_delivered': 0, 'v2i_sent': 0, 'v2i_delivered': 0}
        self.inbox = {n: self.create_publisher(String, f'/{n}/v2x/in', 50) for n in self.nodes}
        for n in self.nodes:
            self.create_subscription(String, f'/{n}/v2x/out',
                                     lambda m, n=n: self.on_tx(n, m), 50)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.on_states, 10)
        self.stats_pub = self.create_publisher(String, '/v2x/stats', 10)
        self.create_timer(0.005, self.flush)
        self.create_timer(1.0, self.publish_stats)
        self.get_logger().info(
            f'V2X network up: {self.nodes}, V2V range {self.r_v2v} m, I2V range {self.r_i2v} m, '
            f'loss {self.loss:.0%}, latency {1000 * self.lat:.0f} ms')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_states(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            if name in self.names:
                self.pos[name] = (pose.position.x, pose.position.y)

    def on_tx(self, tx, msg):
        t = self.now()
        for rx in self.nodes:
            if rx == tx:
                continue
            link = 'i2v' if tx == INFRA else ('v2i' if rx == INFRA else 'v2v')
            self.stats['sent'] += 1
            if link != 'v2v':
                self.stats[f'{link}_sent'] += 1
            a, b = self.pos.get(tx), self.pos.get(rx)
            rng = self.r_v2v if link == 'v2v' else self.r_i2v
            if a is None or b is None or math.dist(a, b) > rng:
                self.stats['out_of_range'] += 1
                continue
            if self.rng.random() < self.loss:
                self.stats['lost'] += 1
                continue
            delay = max(0.0, self.rng.gauss(self.lat, self.jit))
            self.queue.append((t + delay, rx, msg, t, link))

    def flush(self):
        t = self.now()
        keep = []
        for item in self.queue:
            due, rx, msg, sent, link = item
            if due <= t:
                self.inbox[rx].publish(msg)
                self.stats['delivered'] += 1
                self.stats['lat_sum'] += t - sent
                if link != 'v2v':
                    self.stats[f'{link}_delivered'] += 1
            else:
                keep.append(item)
        self.queue = keep

    def publish_stats(self):
        s = dict(self.stats)
        s['latency_ms'] = round(1000 * s.pop('lat_sum') / max(1, s['delivered']), 1)
        s['delivery_rate'] = round(s['delivered'] / max(1, s['sent']), 3)
        s['i2v_delivery_rate'] = round(s['i2v_delivered'] / max(1, s['i2v_sent']), 3)
        s['v2i_delivery_rate'] = round(s['v2i_delivered'] / max(1, s['v2i_sent']), 3)
        self.stats_pub.publish(String(data=json.dumps(s)))


def main():
    rclpy.init()
    node = V2XNetwork()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
