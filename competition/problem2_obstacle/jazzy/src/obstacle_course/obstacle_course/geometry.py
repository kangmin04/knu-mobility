"""Provided public map geometry and coordinate conversion. No obstacle placements."""
import json
import math
from pathlib import Path

import numpy as np

from .layout import center, edges, walls


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Geometry:
    def __init__(self, path):
        self.layout = json.loads(Path(path).read_text(encoding='utf-8'))
        self.scale = float(self.layout['cell_m'])
        self.resolution = float(self.layout['grid_resolution'])
        self.robot_radius = float(self.layout['robot_radius'])
        self.margin = float(self.layout['safety_margin'])
        if not (0.03 <= self.resolution <= .2 and self.robot_radius > 0 and self.margin >= 0):
            raise ValueError('Invalid grid or robot dimensions')
        self.start = center(self.layout['start'], self.scale)
        self.goal = center(self.layout['goal'], self.scale)
        self.origin = (-.4, -.4)
        self.width = self.height = math.ceil(((self.layout['size']+1)*self.scale+.8) / self.resolution)
        ys, xs = np.indices((self.height, self.width))
        self.xs = self.origin[0] + (xs+.5)*self.resolution
        self.ys = self.origin[1] + (ys+.5)*self.resolution
        self.static = np.zeros((self.height, self.width), dtype=np.uint8)
        for _, (ax, ay), (bx, by) in walls(self.layout['size'], edges(self.layout)):
            low_x, high_x = min(ax, bx)*self.scale-.06, max(ax, bx)*self.scale+.06
            low_y, high_y = min(ay, by)*self.scale-.06, max(ay, by)*self.scale+.06
            self.static[(self.xs >= low_x) & (self.xs <= high_x) &
                        (self.ys >= low_y) & (self.ys <= high_y)] = 100

    def cell(self, point):
        return tuple(math.floor((value-origin)/self.resolution)
                     for value, origin in zip(point[:2], self.origin))

    def point(self, cell):
        return tuple(origin+(value+.5)*self.resolution for value, origin in zip(cell, self.origin))

    def inside(self, cell):
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height


class OdomPose:
    """Use the given start pose to place provided odometry in public map coordinates."""
    def __init__(self, geometry):
        self.start = geometry.start
        self.origin = None

    def update(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if self.origin is None:
            self.origin = (p.x, p.y)
        return (p.x-self.origin[0]+self.start[0], p.y-self.origin[1]+self.start[1], yaw)
