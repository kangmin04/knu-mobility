"""Public arena settings and environment-only road/marker geometry."""

import json
import math
from pathlib import Path


def load_course(path=None):
    if path is None or str(path) in ("", "arena"):
        path = Path(__file__).resolve().parents[1] / "config/arena.json"
        if not path.exists():
            from ament_index_python.packages import get_package_share_directory

            path = Path(get_package_share_directory("race_sim")) / "config/arena.json"
    course = json.loads(Path(path).read_text(encoding="utf-8"))
    if course.get("id") != "arena" or course.get("lap_count") != 4:
        raise ValueError("This package supports the four-lap arena course only")
    for key in (
        "road_width",
        "car_radius",
        "max_speed",
        "max_yaw_rate",
        "time_limit",
        "checkpoint_radius",
        "camera_near",
        "camera_focal",
        "camera_height",
    ):
        if not math.isfinite(course[key]) or course[key] <= 0:
            raise ValueError(f"Invalid course value: {key}")
    marker = course["lap_marker"]
    if marker["length"] <= 0 or marker["width"] <= 0:
        raise ValueError("Invalid red start-line dimensions")
    return _arena(course)


def _arc(cx, cy, radius, first, last, step=3):
    count = max(2, int(abs(last - first) / step) + 1)
    return [
        (
            cx
            + radius * math.cos(math.radians(first + (last - first) * i / (count - 1))),
            cy
            + radius * math.sin(math.radians(first + (last - first) * i / (count - 1))),
        )
        for i in range(count)
    ]


def _line(a, b, spacing=0.04):
    count = max(1, math.ceil(math.dist(a, b) / spacing))
    return [
        (a[0] + (b[0] - a[0]) * i / count, a[1] + (b[1] - a[1]) * i / count)
        for i in range(count + 1)
    ]


def _arena(course):
    radius = course["geometry"]["turn_radius"]
    half_straight = course["geometry"]["half_straight"]
    half_width = course["road_width"] / 2
    loops = {}
    for branch, sign in (("right", 1), ("left", -1)):
        top = _arc(radius, half_straight, radius, 180, 0)
        bottom = _arc(radius, -half_straight, radius, 0, -180)
        right = (
            _line((0, 0), (0, half_straight))
            + top[1:]
            + _line((2 * radius, half_straight), (2 * radius, -half_straight))[1:]
            + bottom[1:]
            + _line((0, -half_straight), (0, 0))[1:]
        )
        loops[branch] = [(sign * x, y) for x, y in right]
    course["roads"] = [loops["right"], loops["left"]]
    outer = radius + half_width
    angle = math.degrees(math.acos(radius / outer))
    boundary = (
        _arc(radius, half_straight, outer, 180 - angle, 0)
        + [(radius + outer, -half_straight)]
        + _arc(radius, -half_straight, outer, 0, -180 + angle)[1:]
        + _arc(-radius, -half_straight, outer, -angle, -180)[1:]
        + [(-radius - outer, half_straight)]
        + _arc(-radius, half_straight, outer, 180, angle)[1:]
    )
    boundary.append(boundary[0])
    course["boundaries"] = [boundary]
    for sign in (-1, 1):
        inner = radius - half_width
        island = (
            _arc(sign * radius, half_straight, inner, 0, 180)
            + [(sign * radius - inner, -half_straight)]
            + _arc(sign * radius, -half_straight, inner, 180, 360)[1:]
        )
        island.append(island[0])
        course["boundaries"].append(island)
    return course


def boundary_paths(course):
    return course["boundaries"]


def public_settings(course):
    """Participant input excludes marker coordinates, road paths and ground truth."""
    return dict(
        id=course["id"],
        name=course["name"],
        max_speed=course["max_speed"],
        lap_count=4,
        right_laps_required=2,
        left_laps_required=2,
    )


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def segment_distance(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_squared = dx * dx + dy * dy
    if length_squared == 0:
        return math.dist(point, a)
    t = max(
        0.0,
        min(1.0, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length_squared),
    )
    return math.dist(point, (a[0] + t * dx, a[1] + t * dy))


def road_error(course, x, y):
    return min(
        segment_distance((x, y), a, b)
        for path in course["roads"]
        for a, b in zip(path, path[1:])
    )


def crossed_start_line(marker, previous, current):
    """Referee crossing of the finite line in its forward direction."""
    cx, cy = marker["center"]
    c, s = math.cos(marker.get("yaw", 0.0)), math.sin(marker.get("yaw", 0.0))
    before = -(previous[0] - cx) * s + (previous[1] - cy) * c
    after = -(current[0] - cx) * s + (current[1] - cy) * c
    if not before < 0 <= after:
        return False
    t = -before / (after - before)
    x = previous[0] + t * (current[0] - previous[0]) - cx
    y = previous[1] + t * (current[1] - previous[1]) - cy
    return abs(x * c + y * s) <= marker["length"] / 2
