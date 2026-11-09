"""Optional progress report; time normalization stays outside the referee."""


def summary(race):
    finished = race.status == "finished"
    segments = race.checkpoint
    branches = race.branch_choices[: segments // 2]
    course_points = 45 * segments / 8
    return dict(
        score=course_points,
        score_kind="course_progress_only",
        course_points=course_points,
        course_max_points=45,
        completed_segments=segments,
        total_segments=8,
        right_loops_completed=branches.count("right"),
        left_loops_completed=branches.count("left"),
        offroad_count=race.offroad_count,
        corrected_time=round(race.elapsed + 5 * race.offroad_count, 3)
        if finished
        else None,
        record_points=None,
        hardware_finish_bonus=0,
        record_points_note="Calculated offline within the same environment",
    )
