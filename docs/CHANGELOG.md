# Changelog

Built from the git history. `avoid` was merged into `main` on 2026-11-30.

## [Unreleased]
### Added (2026-12-03, demo 3 against a steady ~2 m/s car)
- `fwc_controller/overtake.py`: passing lanes, tracking the other car along the raceline, and forward-simulated pass / merge checks (D-019). Launch `demo:=3` uses it instead of gap follow; mode 3 = PASS on `/controller/mode`; the followed line is on `/dynamic_viz` id 4.
- `tests/test_overtake.py`; `sim2d.run_laps(overtake_on=True)`, opponent `offset`; `demo_sim.py` demo 3 cases 1.0 / 1.5 / 2.0 m/s (sway, offset line).
### Fixed (2026-12-03, from the session 2 bags)
- Confidence stayed 0 on the car (inlier ~0.6 < sim `conf_low` 0.7), so the car never went faster than 0.8 m/s. Car thresholds 0.35 / 0.55; the inlier ratio leaves out beams that hit something not in the map (D-018).
- `summarize.py`: two particle filters publishing at once (demo 1 bag) are detected and warned about, instead of counting 323 pose jumps.
### Changed (2026-12-02, top speed ≥ 2 m/s)
- New speed profile for `speed_scale` 1.0: 2.4 m/s on the straights, 2.5 m/s² lateral, 0.9 m/s floor, 2.5 m/s² braking (was 5.0 / 5.0 / 1.5 / 5.0 at 0.3). AVOID capped at 1.0 m/s (`overtake_max_speed` 1.2 while the other car is in view), `trigger_time` 0.5 (D-017).
### Added (2026-12-02)
- `speed_preview`: pure pursuit uses the slowest profile speed over the next `speed_preview` s.
- `tests/sim2d.py`: command `latency`, `steer_rate` and `grip` (understeer) options; `CAR_LIKE` model calibrated against the car sessions; `demo_sim.py` uses it by default (`--ideal`, `--car`), default `--speed` 1.0, prints top speed.
- `analysis/summarize.py`: `v_top` (real top speed from the filter pose), `v_vs_odom`, `v_vs_cmd` (VESC speed gain check), `inlier_p05` (conf_high candidate), `pf_hz`. `scripts/monitor.py` prints the real top speed of the last second.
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
