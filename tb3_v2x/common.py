"""Shared geometry and helpers for Task 4 (V2X traffic light).

The world is a 4-way intersection centred at (0, 0). Roads run along the x axis
(east-west, "EW") and the y axis (north-south, "NS"), each 1.2 m wide and 3 m
long from the centre. Robots drive on the right-hand lane.
"""
import math

ARM = 3.0          # road length from the centre (m)
HALF = 0.6         # half road width (m)
LANE = 0.25        # lane centre offset from the road centre line (m)
BOX = 0.6          # intersection box half-size (m)
STOP = 0.85        # stop line distance from the centre (m)
TURN_AT = 2.45     # robots turn around this far from the centre (m)
COLLISION_DIST = 0.22

# spawn poses (x, y, yaw) on the right-hand lane, facing the intersection
SPAWN = {
    'robot1': (-2.4, -LANE, 0.0),            # eastbound
    'robot2': (LANE, -2.4, math.pi / 2),     # northbound
    'robot3': (2.4, LANE, math.pi),          # westbound
}
DIR_YAW = {'E': 0.0, 'N': math.pi / 2, 'W': math.pi, 'S': -math.pi / 2}
OPPOSITE = {'E': 'W', 'W': 'E', 'N': 'S', 'S': 'N'}
COLORS = {'robot1': (0.95, 0.33, 0.11), 'robot2': (0.11, 0.63, 0.90),
          'robot3': (0.13, 0.77, 0.37)}


def robots(n):
    return [f'robot{i}' for i in range(1, n + 1)]


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def dir_from_yaw(yaw):
    return min(DIR_YAW, key=lambda d: abs(wrap(yaw - DIR_YAW[d])))


def axis(d):
    return 'EW' if d in ('E', 'W') else 'NS'


def along(d, x, y):
    """Progress along the direction of travel (negative = before the centre)."""
    return {'E': x, 'W': -x, 'N': y, 'S': -y}[d]


def lateral(d, x, y):
    """Offset from this direction's lane centre, positive = left of the lane."""
    return {'E': y + LANE, 'W': LANE - y, 'N': LANE - x, 'S': x + LANE}[d]


def dist_to_stop(d, x, y):
    """Distance to the stop line ahead (> 0 before the line, < 0 past it)."""
    return -STOP - along(d, x, y)


def in_box(x, y):
    return abs(x) < BOX and abs(y) < BOX
