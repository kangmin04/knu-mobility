"""Arena progress referee. Inputs are physics observations, never ROS objects."""

from dataclasses import dataclass
import math
from .course import crossed_start_line, road_error, wrap
from .seminar_scoring import summary


@dataclass
class Command:
    speed: float = 0.0
    yaw_rate: float = 0.0


def limit_command(command, course):
    if not (math.isfinite(command.speed) and math.isfinite(command.yaw_rate)):
        return Command()
    return Command(
        max(0.0, min(course["max_speed"], command.speed)),
        max(-course["max_yaw_rate"], min(course["max_yaw_rate"], command.yaw_rate)),
    )


class Race:
    def __init__(self, course):
        self.course = course
        self.pose = tuple(course["start"])
        self.elapsed = self.speed = 0.0
        self.checkpoint = 0
        self.branch_choices = []
        self.offroad_count = 0
        self.was_offroad = False
        self.status, self.reason = "running", ""
        self.events = []

    def event(self, kind, message):
        self.events.append(
            dict(time=round(self.elapsed, 2), kind=kind, message=message)
        )

    def _advance_progress(self, previous):
        x, y, yaw = self.pose
        if self.checkpoint % 2 == 0:
            radius = self.course["geometry"]["turn_radius"]
            for branch, sign in (("right", 1), ("left", -1)):
                if (
                    math.dist((x, y), (sign * 2 * radius, 0))
                    > self.course["checkpoint_radius"]
                ):
                    continue
                if self.branch_choices.count(branch) >= 2:
                    self.status, self.reason = (
                        "failed",
                        "Each side must be used exactly twice",
                    )
                    self.event("branch_quota_violation", self.reason)
                    return
                self.branch_choices.append(branch)
                self.checkpoint += 1
                self.event("checkpoint", f"Lap {(self.checkpoint + 1) // 2}: {branch}")
                return
        elif abs(wrap(yaw - math.pi / 2)) < math.pi / 3 and crossed_start_line(
            self.course["lap_marker"], previous, self.pose
        ):
            self.checkpoint += 1
            self.event(
                "checkpoint", f"Lap {self.checkpoint // 2}: red start-line crossing"
            )
            if self.checkpoint == 2 * self.course["lap_count"]:
                self.status, self.reason = (
                    "finished",
                    "Four red start-line crossings after outer-loop gates",
                )
                self.event("mission_done", self.reason)

    def _update_departures(self):
        offroad = (
            road_error(self.course, *self.pose[:2]) + self.course["car_radius"]
            > self.course["road_width"] / 2
        )
        if offroad and not self.was_offroad:
            self.offroad_count += 1
            self.event("offroad", "Lane departure")
        self.was_offroad = offroad

    def advance(self, dt, external_pose, external_speed=None):
        if self.status != "running":
            return
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Physics time step must be finite and positive")
        pose = tuple(external_pose)
        if len(pose) != 3 or not all(math.isfinite(value) for value in pose):
            raise ValueError("Physics pose must contain three finite values")
        previous = self.pose
        speed = (
            abs(external_speed)
            if external_speed is not None
            else math.dist(previous[:2], pose[:2]) / dt
        )
        if not math.isfinite(speed):
            raise ValueError("Physics speed must be finite")
        self.pose, self.speed = pose, speed
        self.elapsed += dt
        self._advance_progress(previous)
        self._update_departures()
        if self.status == "running" and self.elapsed >= self.course["time_limit"]:
            self.status, self.reason = "failed", "Time limit"
            self.event("failed", self.reason)

    def snapshot(self):
        return dict(
            status=self.status,
            reason=self.reason,
            elapsed=round(self.elapsed, 3),
            pose=self.pose,
            speed=self.speed,
            checkpoint=self.checkpoint,
            course_id=self.course["id"],
            checkpoint_total=2 * self.course["lap_count"],
            laps_completed=self.checkpoint // 2,
            branch_choices=list(self.branch_choices),
            events=list(self.events),
            **summary(self),
        )
