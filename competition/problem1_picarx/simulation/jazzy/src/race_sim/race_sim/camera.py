"""Synthetic arena camera: black road boundaries and the red start line."""

import math
import cv2
import numpy as np
from .course import boundary_paths
from .lap_marker import draw_marker


def sample_boundary(path):
    """Keep straight segments visible even when an endpoint is behind the camera."""
    points = np.asarray(path, dtype=np.float64)
    spans = []
    for a, b in zip(points, points[1:]):
        count = max(1, math.ceil(math.dist(a, b) / 0.012))
        spans.append(np.linspace(a, b, count, endpoint=False))
    return np.vstack([*spans, points[-1:]])


def render_camera(course, pose):
    frame = np.full((240, 320, 3), (52, 78, 60), dtype=np.uint8)
    frame[:65] = (190, 150, 95)
    frame[65:] = course.get("floor_color", (45, 48, 52))
    # Ground projection: x forward, y left, pinhole projection.
    x, y, yaw = pose
    if "_camera_paths" not in course:
        course["_camera_paths"] = [
            sample_boundary(path) for path in boundary_paths(course)
        ]
    near = course.get("camera_near", 0.55)
    focal = course.get("camera_focal", 190.0)
    height = course.get("camera_height", 0.5)
    for path in course["_camera_paths"]:
        points = np.asarray(path, dtype=np.float64)
        dx, dy = points[:, 0] - x, points[:, 1] - y
        forward = dx * math.cos(yaw) + dy * math.sin(yaw)
        left = -dx * math.sin(yaw) + dy * math.cos(yaw)
        valid = (forward > near) & (forward < 16)
        safe_forward = np.maximum(near, forward)
        projected = np.column_stack(
            (
                np.clip(160 - focal * left / safe_forward, -2000, 2000),
                65 + focal * height / safe_forward,
            )
        ).astype(np.int32)
        # Split invisible portions so a line behind the car never bridges the image.
        indices = np.flatnonzero(valid)
        for run in np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1):
            if len(run) > 1:
                cv2.polylines(
                    frame,
                    [projected[run]],
                    False,
                    tuple(course.get("line_color", (235, 235, 235))),
                    3,
                )
    draw_marker(frame, course, pose)
    cv2.putText(
        frame,
        "SYNTHETIC CAMERA",
        (7, 232),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.4,
        (170, 180, 190),
        1,
    )
    return frame
