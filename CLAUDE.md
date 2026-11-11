# knu-mobility

Team repo for the KNU autonomous mobility competition (PiCar-X lane driving + obstacle course).
Stack: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic. Team docs are in Korean under `docs/`.

## Git rules

- Never force-push to `main` (`git push --force`, `--force-with-lease`) and never rewrite published history. Five people push to this repo.
- Always `git pull` before starting work and before pushing. If a push is rejected, pull and retry; do not force.
- Commit message prefix: `feat.` / `fix.` / `docs.` / `chore.` followed by a short lowercase summary (see `git log`).
- Never commit `build/`, `install/`, `log/`, `output/`, secrets, or Wi-Fi/account passwords.

## Where to work

- Edit, build and run code only in a clone that has ROS 2 Jazzy (the Ubuntu VM or a Linux machine), so what is committed is what was actually run.
- Docs (`docs/`, `README.md`) can be edited from any clone. Avoid editing the same file from two clones at once.

## Organizer files (`competition/`)

Only these files may be modified (details: `docs/운영진_문제_분석.md`):

| Problem | Existing files you may edit | New files you may add |
|---|---|---|
| P1 sim | `problem1_picarx/simulation/jazzy/src/race_student/race_student/controller.py`, `figure_eight.json` | `race_student/student_*.py` |
| P1 real | same two files under `problem1_picarx/real/jazzy/`, plus `src/picar_lane/picar_lane/driver_student.py` | `race_student/student_*.py` |
| P2 | `problem2_obstacle/jazzy/src/obstacle_course/obstacle_course/student/{perception,planner,controller}.py` | `student/*.py` (not `__init__.py`) |

- Everything else in `competition/` is organizer-provided and must stay byte-identical. Verify before committing:
  ```bash
  for d in competition/problem1_picarx/simulation/jazzy competition/problem1_picarx/real/jazzy competition/problem2_obstacle/jazzy; do
    (cd "$d" && sha256sum -c PROVIDED_FILES.sha256 --quiet && echo "OK  $d")
  done
  ```
  (`shasum -a 256 -c` on macOS.) Any FAILED line means a protected file was changed.
- The P1 `controller.py` must be identical in `simulation/jazzy` and `real/jazzy`. Edit the simulation copy, then copy it to `real/`, and `diff` the two before committing.
- Never bypass or weaken safety features (`safety_bypass_forbidden`), modify official input files, or change official run conditions.
