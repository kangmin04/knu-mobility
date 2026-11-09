"""Environment-only red lap marker, shared by Gazebo and its synthetic camera."""

import math

import cv2
import numpy as np


def marker_corners(marker):
    x, y = marker["center"]
    yaw = marker.get("yaw", 0.0)
    c, s = math.cos(yaw), math.sin(yaw)
    a, b = marker["length"] / 2, marker["width"] / 2
    return [
        (x + c * u - s * v, y + s * u + c * v)
        for u, v in ((-a, -b), (a, -b), (a, b), (-a, b))
    ]


def draw_marker(frame, course, pose):
    """Project a floor patch; never send marker position to the controller."""
    marker = course.get("lap_marker")
    if not marker:
        return
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    polygon = [
        ((px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c)
        for px, py in marker_corners(marker)
    ]
    near = course.get("camera_near", 0.55)
    # Clip at the camera near plane before dividing by forward distance.
    clipped = []
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        a_visible, b_visible = a[0] >= near, b[0] >= near
        if a_visible:
            clipped.append(a)
        if a_visible != b_visible:
            t = (near - a[0]) / (b[0] - a[0])
            clipped.append((near, a[1] + t * (b[1] - a[1])))
    if len(clipped) < 3:
        return
    focal = course.get("camera_focal", 190.0)
    height = course.get("camera_height", 0.5)
    pixels = np.array(
        [
            (160 - focal * left / forward, 65 + focal * height / forward)
            for forward, left in clipped
        ],
        dtype=np.int32,
    )
    cv2.fillConvexPoly(frame, pixels, tuple(marker.get("bgr", (0, 0, 255))))
