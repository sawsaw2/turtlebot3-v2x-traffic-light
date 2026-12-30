#!/usr/bin/env python3
"""Records the overhead Gazebo camera to an MP4 with a HUD (light phase, lamps, robot states).

Each camera frame (5 Hz sim time) becomes one video frame; at 10 fps the video
plays at 2x speed. Needs python3-opencv.
"""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .common import HALF, STOP, robots

LAMPS = {'E': (-STOP - 0.1, -HALF - 0.12, 'EW'), 'W': (STOP + 0.1, HALF + 0.12, 'EW'),
         'N': (HALF + 0.12, -STOP - 0.1, 'NS'), 'S': (-HALF - 0.12, STOP + 0.1, 'NS')}
BGR = {'green': (80, 210, 40), 'yellow': (30, 200, 255), 'red': (40, 40, 230)}
RCOL = {'robot1': (27, 84, 242), 'robot2': (230, 161, 29), 'robot3': (94, 197, 34)}


class Recorder(Node):
    def __init__(self):
        super().__init__('v2x_recorder')
        self.declare_parameter('out_dir', os.path.expanduser('~/task4_results'))
        self.declare_parameter('label', '')
        self.declare_parameter('fps', 10.0)
        self.declare_parameter('cam_height', 6.5)     # camera height above the ground (m)
        self.declare_parameter('hfov', 1.15)
        g = lambda k: self.get_parameter(k).value
        out = g('out_dir')
        os.makedirs(out, exist_ok=True)
        lab = g('label')
        self.path = os.path.join(out, f'video_{time.strftime("%Y%m%d_%H%M%S")}{"_" + lab if lab else ""}.mp4')
        self.fps, self.Z, self.hfov = g('fps'), g('cam_height'), g('hfov')
        self.vw = None
        self.light = None
        self.st = {}
        self.t0 = None
        self.create_subscription(Image, '/overhead/cam/image_raw', self.on_img, qos_profile_sensor_data)
        self.create_subscription(String, '/v2x/light_truth', lambda m: setattr(self, 'light', json.loads(m.data)), 10)
        for n in robots(3):
            self.create_subscription(String, f'/{n}/agent_state',
                                     lambda m, n=n: self.st.__setitem__(n, json.loads(m.data)), 10)
        self.get_logger().info(f'recording to {self.path}')

    def px(self, x, y, w, h):
        f = (w / 2) / math.tan(self.hfov / 2)
        return int(w / 2 + x * f / self.Z), int(h / 2 - y * f / self.Z)

    def on_img(self, m):
        a = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
        img = a.reshape(m.height, m.width, 3)
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding.lower().startswith('rgb') else img.copy()
        h, w = img.shape[:2]
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        L = self.light
        if L:
            for d, (x, y, ax) in LAMPS.items():
                c = BGR[L[ax]]
                cv2.circle(img, self.px(x, y, w, h), 13, (20, 20, 20), -1, cv2.LINE_AA)
                cv2.circle(img, self.px(x, y, w, h), 10, c, -1, cv2.LINE_AA)
        # HUD panel
        cv2.rectangle(img, (0, 0), (w, 64), (28, 25, 23), -1)
        txt = f't = {now - self.t0:5.1f} s'
        if L:
            txt += f'   EW {L["EW"].upper():6s}  NS {L["NS"].upper():6s}'
            if L.get('prio'):
                txt += f'   PRIORITY {L["prio"]}'
        cv2.putText(img, txt, (16, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (235, 236, 238), 2, cv2.LINE_AA)
        y0 = h - 16 - 30 * (len(self.st) - 1)
        for i, n in enumerate(sorted(self.st)):
            s = self.st[n]
            lab = f'{n}: {s["state"]}' + ('  EMERGENCY' if s.get('emergency') else '')
            cv2.rectangle(img, (10, y0 + 30 * i - 22), (360, y0 + 30 * i + 8), (28, 25, 23), -1)
            cv2.circle(img, (26, y0 + 30 * i - 7), 8, RCOL.get(n, (200, 200, 200)), -1, cv2.LINE_AA)
            cv2.putText(img, lab, (42, y0 + 30 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (235, 236, 238), 2, cv2.LINE_AA)
        cv2.putText(img, 'Gazebo overhead camera  |  video 2x speed', (w - 470, h - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (235, 236, 238), 2, cv2.LINE_AA)
        if self.vw is None:
            self.vw = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (w, h))
        self.vw.write(img)

    def close(self):
        if self.vw is not None:
            self.vw.release()
            self.get_logger().info(f'video saved: {self.path}')


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
