# Technical decisions

## D-001: Vendor the f1tenth particle filter instead of writing one (2026-10-27)
- **Problem:** The project needs a working localizer to read uncertainty from. Writing one is not the research question.
- **Decision:** Copy f1tenth/particle_filter (`foxy-devel`, MIT) into `fwc_pf`, renamed so it can sit next to an upstream copy.
- **Reasoning:** Known to work on this car class. The changes stay small and readable as diffs.
- **Alternatives considered:** Writing MCL from scratch: more risk, no benefit to the project question.
- **Trade-offs:** The upstream code was hard to test (it was rewritten later, D-004).
- **Status:** Accepted

## D-002: Python controller, reusing Lab 4 pure pursuit (2026-11-05)
- **Problem:** The original plan had a C++ controller, which takes time to build and debug with only two car sessions.
- **Decision:** Python controller based on the Lab 4 pure pursuit node.
- **Reasoning:** Already tuned on this car. Can be shared with the test harness.
- **Alternatives considered:** C++: faster, but a new code base.
- **Trade-offs:** Python overhead. It hasn't been a bottleneck at the measured rates.
- **Status:** Accepted

## D-003: Confidence = scan inlier ratio at the pose, not particle spread (2026-11-12)
- **Problem:** Spread was inflated by the adaptive motion noise (k = 0.5 → +28 % spread) and by the per-update noise. It sat at 0.07–0.11 m even when localization was perfect, so a spread-based confidence never reached 1.
- **Decision:** Confidence = the fraction of beams within `inlier_threshold` (0.2 m) of the ray cast at the estimated pose, mapped between `conf_low` and `conf_high`.
- **Reasoning:** It depends only on the pose, not on the particle cloud, so the adaptive noise doesn't affect it.
- **Alternatives considered:** Spread, ESS, and the log mean weight ("match"). All three are still recorded or were tried. Spread and ESS stay in `/pf/stats` for comparison.
- **Trade-offs:** It can't see sliding along corridors longer than the lidar range: the scan still fits. Seen on levine, not on the class track.
- **Consequences:** `conf_low`/`conf_high` should be set from clean-lap car bags (`summarize.py --signals`). The sim defaults make confidence jitter.
- **Status:** Accepted

## D-004: Rebuild on ROS-free, testable cores (2026-11-12)
- **Problem:** In VM testing the car left the line and confidence stayed at 0. The node-level code couldn't be tested without ROS.
- **Decision:** Move the MCL, controller logic and later the avoidance into ROS-free modules. The nodes become thin wrappers. Add a 2D closed-loop simulator and a fake ROS bus for tests.
- **Reasoning:** Bugs show up on a laptop in minutes instead of in a VM or on the car.
- **Trade-offs:** The test sim is simpler than gym and the real car (blind opponent, ideal lidar).
- **Consequences:** VM gates A and B passed on 2026-11-16, and the work was merged to `main`.
- **Status:** Accepted

## D-005: CPU ray casting (`cddt`, 2000 particles) by default (2026-11-05)
- **Problem:** A CUDA build of range_libc on the car is fragile and session time is short.
- **Decision:** `range_method: cddt` on the CPU, 2000 particles, `particles:=1000` as a launch fallback.
- **Trade-offs:** Fewer particles per second than `rmgpu`.
- **Status:** Accepted

## D-006: One merged parameter dict per node in the launch file (2026-11-10)
- **Problem:** On Foxy, a yaml file keyed by node name beats a dict passed after it, so launch overrides (sim odom topic, k = 0 for baseline, particle count) were silently ignored.
- **Decision:** `experiment_launch.node_params` merges `localize.yaml` + `experiment.yaml` + overrides into one dict.
- **Consequences:** Never pass the yaml files plus an override dict again. `tests/test_nodes.py` covers the launch setup.
- **Status:** Accepted

## D-007: Three course demos replace the 4-config ablation (2026-11-20)
- **Problem:** New course requirements: 3 demos × 10 laps (path tracking, static obstacles, overtaking a slower car).
- **Decision:** Keep confidence-aware speed as a feature (`config:=both`). Drop the 4-config comparison and the baseline speed sweep.
- **Trade-offs:** No controlled measurement of the confidence feature's effect on the car.
- **Status:** Accepted. Supersedes the ablation plan in the project proposal.

## D-008: Avoid by switching to follow-the-gap, triggered by off-map points on the raceline (2026-11-20)
- **Problem:** The car must get around cones and a slower car, then return to the raceline.
- **Decision:** TRACK (pure pursuit) → AVOID (follow-the-gap, guided towards pure pursuit's target, on a chosen side) → TRACK. The trigger is scan points that aren't near a map wall, inside a corridor along the raceline ahead. A moving cluster is tracked and predicted ahead. If there is no room beside it, FOLLOW keeps a gap behind it. A TTC brake runs in every mode.
- **Reasoning:** Reuses the course gap-follow lab. Reacts to whatever the lidar sees, without needing a perfect obstacle model.
- **Alternatives considered:** Shifting the raceline sideways around the obstacle: smoother, but it depends on the pose being right near obstacles, where confidence drops.
- **Trade-offs:** In the 2D sim, the left hairpin and the narrow bottom-left section (~1.1 m wide) mostly fail with a box there. The overtake can side-swipe the simulated opponent in the right curve (`tests/test_avoid.py`, xfail).
- **Status:** Accepted

## D-009: Code reaches the car by USB, not git (2026-11-20)
- **Problem:** Getting code onto the car during short sessions.
- **Decision:** Copy the repo folder by USB stick and `colcon build` on the car. `car_setup.sh` still assumes a git clone (a non-git variant was added and then reverted, `637033e` → `0a0753c`).
- **Consequences:** Settings changed on the car come back via `experiment.yaml` on the stick, and have to be copied into the repo by hand.
- **Status:** Accepted

## D-010: Demo speed matches the course reference node (2026-11-30)
- **Problem:** The 3 demos must be 10 clean laps each. Faster runs leave less room for error.
- **Decision:** `speed_scale` 0.3 (0.45–1.5 m/s), the same range as the course's reference pure pursuit node (0.5/1.0/1.5 m/s).
- **Trade-offs:** Slower laps. A slower car only gets caught if it drives ≲ 0.5 m/s.
- **Status:** Accepted

## D-011: Keep follow-the-gap for avoidance and fix it, rather than planning a bypass path (2026-11-30)
- **Problem:** 10-lap sim checks at speed 0.3: only 1 of 12 random 4-cone layouts was clean.
- **Decision:** Keep the reactive gap follow (D-008) and fix what the traces showed:
  - static cones counted as the moving car;
  - the passing side changing for the same cone;
  - avoiding faster than tracking;
  - no recovery when boxed in;
  - the side window forcing hard turns alongside a cone;
  - wide swings into open areas.
- **Alternatives considered:** Pure pursuit on the raceline shifted around the remembered obstacle (planned bypass). Likely smoother at tight bends, but a bigger change 1–2 days before the demos.
- **Trade-offs:** A cone right on the line just after a bend tighter than ~1 m radius is still hard: the car can't turn tighter than ~0.74 m.
- **Status:** Accepted (user decision)

## D-012: Back up when boxed in (2026-11-30)
- **Problem:** With no drivable arc, gap follow stops, and the car stays stopped for good.
- **Decision:** After `stuck_time` (1 s) standing still in AVOID, back up `reverse_dist` (0.4 m) at 0.4 m/s. Go straight back if something is beside the car; otherwise turn the nose towards the passing side. Then try again. After two tries, take the other side.
- **Consequences:** Needs reverse through the mux/VESC (checked on the car first). `stuck_time: 999` turns it off.
- **Status:** Accepted

## D-013: Rules that keep avoidance predictable (2026-11-30)
- **Decision:**
  - The speed while avoiding is at most pure pursuit's speed (`speed_scale` and confidence apply).
  - A static obstacle keeps its passing side, also on later laps (`side_memory`). Close calls go to the side the car is already on.
  - An object counts as moving only after travelling `moving_dist` (0.5 m) from where it was first seen.
  - Static obstacles are kept `obstacle_margin` (0.12 m) away. When no arc fits, the arc with the most room is taken.
  - Only obstacle points ≥ 0.3 m ahead set the passing window.
  - Arcs ending more than `max_offset` (0.65 m) from the raceline are dropped.
  - The other car's predicted points are widened by `moving_sway` (0.15 m), and the car returns to the line only once the other car is 1.5 m behind.
- **Reasoning:** Each rule fixes a failure seen in a sim trace (see DEMOS.md).
- **Status:** Accepted

## D-014: Stuck = the pose doesn't move, in any mode (2026-12-01)
- **Problem (car session 1):** After hitting a wall the car often never backed up. D-012 counted the car as stuck only in AVOID, only when gap follow had no arc (command 0), and only when the odometry speed was ~0. On the car, a jammed car still had a forward command (the body model misses the corners), or the TTC brake held it (the stuck check never saw that), or it hit the wall in TRACK, where there was no recovery. The 2D sim let the car drive through walls, so this never showed.
- **Decision:** Stuck = the PF pose moved less than `stuck_move` (5 cm) in `stuck_time` (1 s), the car has driven ≥ 0.3 m since the start, and something is within `stuck_near` (0.1 m) of the body (or, in AVOID, gap follow has no arc). This applies in TRACK and AVOID, not FOLLOW. Then: AVOID, 0 speed for `reverse_pause` (0.2 s, ESC brake → reverse), back up `reverse_dist` by the pose, then gap follow for at least `recover_hold` (1 s). The sim's `solid` option now stops the car at walls and cones.
- **Consequences:** Releasing RB in the open doesn't make the car back up. Releasing it while touching something does.
- **Status:** Accepted

## D-015: One obstacle at a time for the passing side (2026-12-01)
- **Problem (car session 1, sim):** With two cones on opposite sides of the line less than 1 m apart, the side was chosen for both together, and the side window came from the outermost edge of both. The car was pushed outside the second cone, into the wall.
- **Decision:** Obstacle points are clustered (`cluster_dist`). The side and the side window come from the nearest cluster still ≥ `window_ahead` in front of the laser. When that cluster starts more than `new_obstacle` (0.4 m, was 1.0) beyond the one the side was chosen for, its side is chosen afresh. Arc clearance still uses every point. While the other car is in view this re-choice is off (its points move ahead every scan and would look like a new obstacle each time, which flipped the side mid-overtake in the sim).
- **Status:** Accepted

## D-016: Fewer false AVOIDs and an AVOID watchdog (2026-12-01)
- **Problem (car session 1):** Sometimes AVOID with no cone, and sometimes the car stayed in AVOID for good. Likely cause, with no bags to confirm: the real walls are not exactly where the map has them, so wall pieces count as obstacles. The visible part of a wall piece moves along with the car, which can also look like the other car.
- **Decision:**
  - Runs of off-map points longer than `max_obstacle` (0.7 m) are walls, not obstacles.
  - `demo:=1|2` turns the other-car search off (`track_moving`).
  - After `max_avoid_time` (4 s) in AVOID, a clear narrow corridor (±0.2 m, 1.5 m ahead, nothing behind the car up to `exit_behind`) is enough to go back to TRACK.
  - The log gives the reason for each switch.
- **Trade-offs:** Where a misplaced wall bends, only short pieces of it are off the map; those still count. A persistent object just off the line gives TRACK ↔ AVOID every ~4 s.
- **Status:** Accepted
