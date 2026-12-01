# Changelog

Built from the git history. `avoid` was merged into `main` on 2026-11-30.

## [Unreleased]
### Fixed (2026-12-01, after car session 1)
- Backing up never started when the car was jammed against a wall with a forward command, held by the TTC brake, or stuck in TRACK (D-014).
- A chicane (two cones on opposite sides of the line) was passed as one obstacle, which squeezed the car into a wall (D-015).
- Walls not quite where the map has them triggered AVOID, and AVOID could last for ever (D-016).
### Added (2026-12-01)
- Launch arg `demo:=1|2|3` (1 and 2 turn the other-car search off, `track_moving`).
- The T2 log gives the reason for every mode change (obstacle size and place, side, stuck, watchdog).
- `tests/sim2d.py`: solid walls and cones (`solid`, the car stops at them), `chicane()`, `wall_strips()`, `offset_point()`; `tests/demo_sim.py`: layouts `strips`, `straights`, `chicane`, `--set key=value`, AVOID time per run.
### Added (2026-11-30)
- Backing up when boxed in in front of an obstacle (D-012).
- Each static obstacle keeps its passing side (D-013).
- `tests/demo_sim.py`: the three demos for 10 laps each in the 2D sim, with a summary table.
- `scripts/waypoint_logger.py` (from the pure pursuit lab) and `sim/maps/levine_obs` (from the gap follow lab).
- Docs: ARCHITECTURE, TECH_STACK, DECISIONS, ROADMAP, DEMOS, this changelog.
### Changed (2026-11-30)
- The speed while avoiding is capped at pure pursuit's speed.
- Obstacles are kept 0.12 m away while passing.
- Only obstacle points ahead set the passing side.
- Gap follow keeps the car within 0.65 m of the raceline.
- Overtaking: margins widened for a swaying driver, and the return to the line waits until the other car is 1.5 m behind.
### Fixed (2026-11-30)
- Static cones were sometimes taken for the moving car (FOLLOW behind a cone).
- When no arc fits, gap follow now keeps the most room instead of taking the longest clear arc and brushing the obstacle.

### Added
- Obstacle avoidance and overtaking (`avoid.py`, `gap_follow.py`). TRACK / AVOID / FOLLOW modes,
  moving-object tracking with prediction, and a TTC brake in every mode. `/controller/mode` and
  `/controller/offset` topics, launch arg `avoid:=`, a 4th `plot_run` panel (offset, AVOID
  shaded). (`ad22b12`)
- Boxes, an opponent car and contact checks in the 2D test sim (`ad22b12`).

### Changed
- `car_setup.sh`: a non-git copy mode was added (`637033e`) and then reverted (`0a0753c`).

## 2026-11-16 (merged to `main`)
### Added
- `plot_run` shows confidence on the inlier panel (`850ba01`).
### Fixed
- `bag_to_csv` reads bags with `sqlite3` directly (Foxy has no `rosbag2_py`). `replay.sh` checks
  that the input bag was closed properly (`e6be569`).

## 2026-11-12: rebuild
### Changed
- The filter and the controller are rebuilt on ROS-free, testable cores (`mcl.py`,
  `pure_pursuit.PurePursuit`). Confidence is now the scan inlier ratio, and `/pf/stats` is
  `[inlier, spread, ess]`. The filter publishes TF `map → pf_laser`. A 2D closed-loop sim and
  fake-ROS tests were added. (`b702573`)
### Fixed
- Particle headings are averaged as angles (`98f7f09`).
- The nearest waypoint is re-acquired globally after a pose jump of more than 1 m (`8cd3460`).

## 2026-11-10
### Added
- Class track map and raceline (`311987c`).
- rviz2 config with raceline and lookahead markers (`a8f85f6`).
### Fixed
- Launch parameters are merged into one dict so overrides take effect on Foxy (`7e7d29e`).
- Odometry is re-anchored when the particles are reset (`4e9c1f0`).

## 2026-11-05
### Added
- Confidence-aware pure pursuit controller, `/pf/confidence`, adaptive motion noise, and
  `summarize.py` (`aae58e2`).
- `car_setup.sh` (one-command setup) and `replay.sh`. CPU ray casting is now the default
  (`87be0c1`).

## 2026-10-27
### Added
- Vendored particle filter package (`fwc_pf`) with `/pf/stats`, plus record, convert and plot
  scripts (`2a71248`, `65f4147`).
