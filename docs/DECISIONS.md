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

## D-017: A speed profile for ≥ 2 m/s, tuned on a car-like sim (2026-12-02)
- **Problem:** The course needs a top speed of at least 2 m/s in all three demos. The car did well at `speed_scale` 0.3 (0.45–1.5 m/s) but hit walls at 1.0 (1.5–5 m/s). `speed_scale` scaled the bends as much as the straights, and the 2D sim (no latency, instant steering, unlimited grip) drove 5 m/s cleanly, so it couldn't say what the car survives.
- **Decision:**
  - The sim gets command latency, a servo rate limit and a grip limit. `CAR_LIKE` (0.1 s, 6 rad/s, 3 m/s²) is chosen so the Nov 30 profile crashes at 1.0 and does chicanes and cones at 0.3 about as well as the car did.
  - New profile for scale 1.0: 2.4 m/s max, 2.5 m/s² lateral, 0.9 m/s floor, 2.5 m/s² braking.
  - `speed_preview` 0.3 s: brake for a bend early.
  - `avoid_max_speed` 1.0 (1.2 lost a 1 m chicane to latency), `overtake_max_speed` 1.2 while the other car is in view (at 1.0 the cars stayed side by side long enough to touch in a bend), `trigger_time` 0.5 (sees obstacles ~2.9 m ahead at 2.4 m/s).
  - The sweep showed `lookahead_speed_gain` 0.2 only loosens tracking, so it stays at 0.05.
- **Results (car-like sim, 3 laps):** clean laps at 1.0 reach 2.4 m/s on both straights, 0.07 m from the line, no contact, also with grip 2.2 or latency 0.25. Cones and the 0.5 m/s opponent did about as well as the old profile at 0.3 (see DEMOS.md).
- **Trade-offs:** The sim calibration has only two car data points. Confidence slowing (`conf_high` 0.95, a sim value) and the VESC speed gain can still keep the real car under 2 m/s: check with `summarize.py` v_top / v_vs_cmd and the monitor's real top speed.
- **Status:** Accepted

## D-018: Confidence thresholds from the car, short beams left out (2026-12-03)
- **Problem (session 2 bags):** On the car, the scan inlier ratio on clean laps is ~0.6 (p05 0.49), below the sim's `conf_low` 0.7. So `/pf/confidence` stayed at 0 for both demo bags, and `config:=both` capped the car at `conf_min_speed` (0.8 m/s): the commanded speed had a median of 0.80 and a max of 0.96 m/s. With those thresholds the car could never reach 2 m/s. Recomputing the ratio from the bag scans and the map gives the same number, so the filter is right: ~25 % of beams read longer than the map, 10–15 % shorter (cones, people). The other car right in front would block many more beams.
- **Decision:** The inlier ratio leaves out beams shorter than the map by more than `inlier_threshold` (something not in the map). It still divides by at least `inlier_min_beams` (0.7) of all beams, so a half-blocked lidar still lowers it. On the bags this ratio is p01 0.53–0.57, p05 0.58–0.60, median 0.73, and the same in both demos (the old ratio dropped with cones: median 0.61 vs 0.67). Car thresholds: `conf_low` 0.35, `conf_high` 0.55. The 2D sim keeps 0.7 / 0.95 (`sim2d.SIM_CONFIDENCE`, its map is perfect).
- **Trade-offs:** A lost filter that sees walls closer than the map at its wrong pose loses some of those beams from the count. The kidnap and occlusion tests still drop confidence below 0.3.
- **Status:** Accepted

## D-019: Passing lanes, not gap follow, for the other car (2026-12-03)
- **Problem:** Demo 3's other car now drives a steady ~2 m/s. The old overtake (gap follow with the other car's predicted points, capped at 1.2 m/s) can't pass anything that fast, and gap follow's short arcs and per-scan steering are jerky at 2–3 m/s on a 1.4–2 m wide track.
- **Decision:** `overtake.py` (launch `demo:=3`; gap follow stays for cones in demos 1 and 2):
  - Pure pursuit always drives: TRACK the raceline, FOLLOW a gap behind the other car, PASS on a lane beside the raceline. The lane is up to 0.55 m out, kept off the walls, with no inside lane through bends tighter than 1 m.
  - The other car is tracked along the raceline: its rear relative to our laser, and its speed from a 0.6 s least-squares slope.
  - A pass starts only when a forward simulation (4 s) says it finishes without the bodies coming within 5 cm (+5 cm drift), and the merge after it isn't caught in the next bend (2 s). That check uses a slower lateral move and a slightly faster other car than the one that keeps the pass going.
  - The followed line moves out gradually, and the simulation models pure pursuit's ~1 m lag behind it.
  - FOLLOW waits on the lane with more room ahead, and closes to 0.3 m once it is clear of the other car's line.
  - Never brake with the other car behind us. Abort a pass that stops working before we're alongside.
- **Findings (sim) that shaped it:**
  - A sideways step to the lane in a bend at 2 m/s threw the car into the wall (hence the gradual line).
  - On the outside of a bend, progress along the raceline is v / (1 − κd), so outside passes in bends lose.
  - Braking after a pass got us rear-ended.
  - At the start/finish line the other car's position wrapped, so its speed read 0 (fixed by unwrapping).
- **Trade-offs:** The track is the limit. Lanes wide enough for two cars side by side exist on ~7 m each side (left: bottom and top straight; right: outside of the right-hand bend), and there is none round the hairpin. Against a steady 2 m/s car, a pass fits only if it starts at s ≈ 6–9 and our straights do ≥ 3.6 m/s (speed_scale 1.5, which needs ~5.5 m/s² of grip). Otherwise the car follows it, without contact.
- **Status:** Accepted

## D-020: Passing lanes drive their own speed profile (2026-12-03)
- **Problem:** The track's right-hand end has ~2 m of unused room outside the raceline (it turns at x ≈ 8.8 m, the end wall is at ≈ 10.8 m). The passing lanes were never allowed to be faster than the raceline at the same waypoint, so the outside lane round that bend (0.55 m out, a gentler curve) was always slower than the other car on the raceline.
- **Checked first (offline, s 3.5–10, the bend and its straights):** a wider outside lane is *slower*. The extra room is only ~1.5 m long around the apex, so a lane out to 1.0–1.1 m adds more distance than it gains in speed (scale 1.5: 2.50 s at 0.55 m, 2.69–2.73 s at 1.0–1.1 m; the other car at 2 m/s takes 3.25 s). What held the lane back was the cap: 2.87 s capped vs 2.50 s on its own profile.
- **Decision:** `ot_lane_own_speed: true` (default): each lane's speeds come from its own curvature with the same lateral-acceleration budget as the raceline, capped only at the raceline's top speed. `lane_offset` stays 0.55. `false` brings back the old cap.
- **Results (car-like sim, 3 laps, DEMOS.md):** 0 contacts in all 15 runs. New passes: the steady 2.0 m/s car at scale 1.5 (round the right-hand end, s 2.3 → 11.2), 1.5 m/s at scale 1.25, a second pass of 1.0 m/s at scale 1.0.
- **Trade-offs:** The outside lane uses the same grip as the raceline profile, not more, but it is now the fastest way round that bend, so a wrong lane curvature (a noisy raceline) shows up as speed there. If the car slides on the outside lane, set `ot_lane_own_speed: false`.
- **Status:** Accepted

## D-021: FOLLOW keeps its side, lane speeds only once out, back-up in the overtaker (2026-12-08)
- **Problem:** A grid of passes against a steady 2 m/s car (12 starts × 5 laps per scale, car-like sim) showed wall touches while following it on a lane at scale ≥ 1.25 (s ≈ 8, 10.3, 14.9 on the old track). FOLLOW had no back-up, so a car pinned on a wall stayed there. Causes found: FOLLOW switched lanes by "most room ahead" even when the car was already out on the other lane (a sweep across the track at speed), the lane's own (faster) speeds were used while the line was still moving out, and at 3 m/s the 1.5 m lane change overshot the lane.
- **Decision:**
  - `follow_side`: out on one side by `follow_switch_d` (0.15 m) or more, FOLLOW waits on that side, and a pass only starts on that side.
  - `line_speeds`: the lane's own speeds count only where the followed line has reached the lane and stays out; moving out or back, no faster than the raceline (the forward simulation does the same).
  - `lane_change_time` 0.8 s (`ot_lane_change_time`): the lane change takes at least this long, so it is flatter at speed.
  - Stuck back-up in `Overtaker` (`reverse`, then `recover_speed` 1.0 m/s for `recover_hold`), with avoid's `stuck_*` / `reverse_*` keys (`overtake.SHARED`). avoid.py's scan helpers moved to module level, so both can use them.
- **Results (old track, 2 m/s car, 12 starts × 5 laps):** passes at scale 0.85–1.25 0/12, 1.35 1/12, 1.5 9/12; no wall touches anywhere (6 runs before). At 0.85 the faster sim car (which never reacts) runs into our back in 12/12 runs, at 1.0 in 1/12. Slower cars: 1.0 m/s passed 2–3 times at scale 0.85 / 1.0 / 1.15.
- **Trade-offs:** Fewer pass attempts (one side only once out), slightly slower lane changes at speed.
- **Status:** Accepted (in demo 3 the overtaker's own back-up is now turned off, because avoid.Driver backs up instead: D-023)

## D-022: The re-mapped class track replaces the old map and raceline (2026-12-09)
- **Problem:** The class track was changed slightly and mapped again. All code, tests and results used the old map (`fwc_pf/maps/track.*`, origin (−1.55, −1.96)) and raceline (`waypoints/track.csv`, start (3.09, −0.51), heading ≈ 0).
- **Decision:** The new map and raceline replace the old files under the same names (`track.pgm/yaml`, `track.csv`), so the launch file, `localize.yaml`, `sim2d` and the tests load them unchanged. The gym copy in `sim/maps/` was regenerated, and its spawn moved. The old files stay in git history.
- **The new track** (raceline through `prepare_path`, map at 5 cm):
  - the same counter-clockwise loop, rotated in the map frame: origin (−9.18, −5.18), raceline start (−4.92, −2.21) heading 0.91 rad (52°);
  - lap 19.5 m (old 20.2), tightest bend R 0.81 m;
  - narrowest point 1.55 m (old 1.35); the raceline stays ≥ 0.60 m from the walls (old 0.50);
  - straights s 0–5.5 and 8.5–14.5; loops s 5.9–8.3 and 15.6–18.3;
  - passing lanes wide enough for two cars: left s 2.5–5.0 and 9.1–14.8; right s 15.5 → 3.1 (across the start) and 5.7–7.6. Before, the right lane ran s 2.2–12.1 round the right-hand end; now the outside of the end loop before the start is where a lane is faster than the raceline.
- **Changed with it:** test placements that assumed the old geometry (`test_mcl` START and particle heading, the strip / post / pinned-at-a-wall tests in `test_avoid`, the lane-speed and pass-check places in `test_overtake`, `demo_sim` STRIP_PLACES and STRIP_INSETS). The other s-based layouts (cones at s 1.5 / 2.5 / 10.5 / 11.5) still fall on straights.
- **Not re-checked:** the car's confidence thresholds (`conf_low` 0.35 / `conf_high` 0.55) were taken from bags on the old map; check the inlier ratio with `monitor.py` on the first laps.
- **Status:** Accepted

## D-023: Demo stacks, and a layered demo 3 (2026-12-09)
- **Problem:** The demos were redefined: demo 1 = pure pursuit only, demo 2 = pure pursuit + gap follow, demo 3 = pure pursuit + gap follow + overtaking. Until now `demo:=1` still had gap follow on, and `demo:=3` turned gap follow off.
- **Decision:** `demo:=1` → avoid off, overtake off; `demo:=2` → avoid on; `demo:=3` → both on, arbitrated by `fwc_controller/layered.py` (`Layered`), which the controller node and `sim2d` both use:
  - each scan the overtaker runs first and finds the other car; its beams (± 2) are left out of gap follow's obstacle search, trigger and TTC (`Driver.step(car_beams=)`), but gap follow's arcs still see them;
  - gap follow in AVOID (a cone, a still object, or stuck → back-up) wins; otherwise the overtaker's mode, line and speed cap, with pure pursuit steering;
  - an object never seen faster than `ot_static_speed` 0.3 m/s is handed to gap follow, and the overtaker ignores that spot (`ot_static_radius` 0.5 m) afterwards;
  - only gap follow backs up when stuck (the overtaker's back-up is off inside `Layered`).
- **Alternatives:** gap follow overtaking the car itself (the Nov approach; it touched the car once confidence no longer slowed it, D-019); overtaker only, with gap follow just for being stuck (no cone handling in demo 3).
- **Limit:** a pass doesn't check for cones on the lane. Demo 3 has only the other car on the track, so this doesn't come up.
- **Status:** Accepted

## D-024: FOLLOW may cross behind the other car (2026-12-09)
- **Problem:** On the re-mapped track the passing lanes swap sides (left on the straights, right round the end loops). With D-021's "stay on your side once out", a car following on the right of a 1.0 m/s car never reached a lane where a pass fits, so it never passed.
- **Decision:** `follow_side` measures each side's room against the other car's real edges and counts a side only with ≥ `ot_pass_room_length` 1.5 m of lane free past it. Out on a side, FOLLOW still crosses to the other side if its own side doesn't fit and the other does, and either it follows slowly (≤ `ot_follow_cross_speed` 1.5 m/s) or the car itself is in the way. Near the line a side changes only if the other is roomier by `ot_follow_hysteresis` 0.02 m.
- **Result:** sim, 1.0 m/s car: every start / sway / offset variant passed (before: the 0.2 m right-offset car was never passed). 1.5 / 2.0 m/s: no contact.
- **Status:** Accepted

## D-025: Gap follow waits for an obstacle round a bend (2026-12-09)
- **Problem:** On the new track a cone at the exit of the first loop (s 8.5–9.2) always failed. AVOID started inside the loop, ~2.3 m before the cone, and gap follow's straight-line side windows steered only +0.2 rad where the loop needs ~0.3: the car drifted to the outside wall, stopped, backed up and hit it.
- **Decision:** While the raceline to the nearest obstacle ahead is further than `engage_dist` (1.3 m) and bends tighter than `curve_radius` on average, AVOID keeps pure pursuit's steering (at the AVOID speed); gap follow steers from there on.
- **Alternatives:** a larger `outside_room` / smaller `obstacle_margin` (no better); `engage_dist` 1.0 (s 9.2 still failed) or 1.6 (broke s 17.9).
- **Result:** a single cone at s 9.2 now passes; s 8.5–9.1 still fail (the loop exit has too little room to swing out to either side). 10 laps at 0.85: random 4-cone layouts 9/12 (failures: cones at s 8.7 / 8.8, and s 18.2), straights 4/4, chicanes 5/8 (all chicanes with cones ≥ 1.2 m apart clean), DEMOS.md.
- **Status:** Accepted, known limit at s 8.5–9.1
