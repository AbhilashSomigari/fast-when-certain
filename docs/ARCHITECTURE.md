# Architecture

## Overview

Two ROS 2 nodes run on the car. The particle filter (`fwc_pf`) localizes the car on a known map.
It also reports how well the lidar scan fits the map at that pose, as a confidence value from 0 to 1.
The controller (`fwc_controller`) follows a recorded raceline with pure pursuit and slows down
when confidence is low. What else runs depends on the course demo (launch `demo:=`, D-023):

| Demo | Stack | Modules |
|---|---|---|
| 1 path tracking | pure pursuit only | `PurePursuit` |
| 2 cones | pure pursuit + gap follow | + `avoid.Driver` → `gap_follow.GapFollow` |
| 3 overtaking | pure pursuit + gap follow + overtaking | + `overtake.Overtaker`, both under `layered.Layered` |

Gap follow takes over while something that isn't in the map (a cone) blocks the raceline, then
the car returns to the line. In demo 3 the overtaker handles the moving car on passing lanes,
and gap follow handles anything that stands still.

All the algorithms are in ROS-free Python modules. The nodes are thin wrappers that convert
messages and call them, so the whole stack runs in closed loop on a laptop under pytest
(`tests/sim2d.py`, `tests/fake_ros.py`).

```mermaid
flowchart LR
  scan[/scan/] --> PF
  odom[/odom/] --> PF
  init[/initialpose/] --> PF
  subgraph fwc_pf
    PF[particle_filter node] --> MCL[mcl.ParticleFilter + mcl.Confidence]
  end
  PF -->|/pf/pose/odom| C
  PF -->|/pf/confidence| C
  PF -->|/pf/stats| rec[(bag)]
  scan --> C
  map[/map_server/map/] --> C
  subgraph fwc_controller
    C[controller node] --> PP[pure_pursuit.PurePursuit]
    C --> L[layered.Layered: demo 3]
    C --> D[avoid.Driver: demos 2, 3]
    L --> D
    L --> OT[overtake.Overtaker: demo 3]
    D --> GF[gap_follow.GapFollow]
  end
  C -->|/drive| car[VESC / sim]
  C -->|/controller/mode, /controller/offset| rec
```

## Components

| Component | Location | Responsibility |
|---|---|---|
| MCL core | `fwc_pf/fwc_pf/mcl.py` | Resample → motion model (noise × (1 + k·\|v\|)) → beam sensor model (log-space table) → weighted-mean pose (circular heading) → stats `[inlier, spread, ess]`. Ray caster is injected. |
| Confidence | `fwc_pf/fwc_pf/mcl.py` (`Confidence`) | Inlier ratio mapped linearly to 0–1 between `conf_low` and `conf_high`, EMA (`conf_alpha`), reset to 0 on every pose reset. |
| Filter node | `fwc_pf/fwc_pf/particle_filter.py` | range_libc ray casting, odometry deltas, `/initialpose` (local init) and `/clicked_point` (global init), publishes pose, stats, confidence, TF `map → pf_laser`, RViz topics. Publishes nothing before a 2D Pose Estimate. |
| Pure pursuit | `fwc_controller/fwc_controller/pure_pursuit.py` | Path prep (clean, cut to one lap, resample, smooth, speed profile), lookahead goal, steering, confidence-aware speed and lookahead. |
| Avoidance state machine | `fwc_controller/fwc_controller/avoid.py` (`Driver`) | Off-map points (`WallMask`), raceline corridor check, passing-side choice, moving-object tracking and prediction, TRACK / AVOID / FOLLOW modes, TTC brake. |
| Overtaking (demo 3) | `fwc_controller/fwc_controller/overtake.py` (`Overtaker`) | Passing lanes beside the raceline, the other car tracked along the raceline (rear, sides, speed), forward-simulated pass and merge checks, TRACK / FOLLOW / PASS, the line pure pursuit follows (moved out gradually), TTC brakes (relative for the other car) (D-019). With `hand_off` (demo 3) an object that never moves is left to gap follow. |
| Demo 3 stack | `fwc_controller/fwc_controller/layered.py` (`Layered`) | Runs `Overtaker` then `Driver` on each scan. The other car's beams (`car_beams`) are left out of the Driver's obstacle search and brake. Driver in AVOID → gap follow drives, else the overtaker's line and cap. Brake = either; stuck back-up = the Driver only (D-023). |
| Follow the gap | `fwc_controller/fwc_controller/gap_follow.py` | Port of the course gap-follow lab, plus a guided mode: choose among drivable steering arcs the one closest to pure pursuit's target, on the chosen side. |
| Controller node | `fwc_controller/fwc_controller/controller_node.py` | Wires the modules: pose → pure pursuit, scan → `Driver` (avoid on), `Overtaker` (overtake on) or `Layered` (both), picks which command goes to `/drive`. |
| Launch | `fwc_controller/launch/experiment_launch.py` | Starts filter + controller (+ map server on the car), with `config`, `speed_scale`, `sim`, `avoid`, `demo`, `replay` args. `demo:=1/2/3` picks the stack (table above). |
| Scripts | `scripts/` | `car_setup.sh` (install + build), `record.sh`, `bag_to_csv.py` (sqlite3 reader), `replay.sh`, `monitor.py`. |
| Analysis | `analysis/` | `summarize.py` (laps, failures, `--signals`), `plot_run.py` (one run on the map). |
| Tests | `tests/` | `sim2d.py` (2D world: EDT ray caster, bicycle model, drifting odometry), `fake_ros.py` (runs both nodes and the launch setup on a fake bus), unit and closed-loop tests. |

## Topics

| Topic | Type | From → to | Meaning |
|---|---|---|---|
| `/pf/pose/odom` | Odometry | filter → controller | Laser pose in `map` (not base_link), particle covariance, current speed |
| `/pf/confidence` | Float32 | filter → controller | 0–1; older than `conf_timeout` counts as 0 |
| `/pf/stats` | Float32MultiArray | filter → bag | `[inlier, spread, ess]` |
| `/controller/mode` | Int8 | controller → bag | 0 TRACK, 1 AVOID, 2 FOLLOW, 3 PASS |
| `/controller/offset` | Float32 | controller → bag | Distance from the nearest raceline point (m) |
| `/dynamic_viz` | Marker | controller → RViz | id 1 goal point, id 2 obstacle points (orange), id 3 predicted other car (magenta), id 4 the line followed while it isn't the raceline (green, demo 3) |

## Execution flow: one control cycle

1. A `/scan` and an `/odom` message arrive. `particle_filter.odom_callback` computes the odometry
   delta and calls `ParticleFilter.update` (`mcl.py`), then `Confidence.update(stats[0])`.
2. The node publishes `/pf/pose/odom`, `/pf/stats` and `/pf/confidence`
   (`particle_filter.py`, `update`).
3. `controller_node.pose_callback` runs `PurePursuit.step`. It finds the nearest waypoint and
   takes the profile speed × `speed_scale`. With `adaptive_speed` on, it blends that speed down
   towards `conf_min_speed` and lengthens the lookahead as confidence drops. Confidence may fall
   at once but only rises at `conf_rise_rate`. In TRACK and FOLLOW this command goes to
   `/drive`. FOLLOW caps the speed at `Driver.follow_speed`.
4. `controller_node.scan_callback` runs `Driver.step` (`avoid.py`) on the full scan:
   - every beam becomes a map point, and points near a map wall are dropped;
   - clusters are tracked from scan to scan. One that is faster than `moving_speed` and has
     travelled `moving_dist` from where it was first seen counts as the other car. Its points
     are also predicted `predict_time` ahead and widened sideways by `moving_sway`;
   - the mode is updated (below). In AVOID, `avoid_command` → `GapFollow.step` gives the
     `/drive` command:
     - the passing side: kept per static obstacle (`decide_side`);
     - room: static obstacles kept `obstacle_margin` away;
     - arcs: only those ending within `max_offset` of the raceline;
     - speed: capped at pure pursuit's command and `avoid_max_speed`;
   - when stuck in AVOID (no drivable arc, standing still for `stuck_time`), `recover` backs
     up `reverse_dist` and then tries again (after two tries, the other side);
   - `braking` is set when the time to collision along the current steering arc is under
     `ttc_brake`. `publish_drive` then sends speed 0 in every mode.
5. With `overtake` on (and `avoid` on: demo 3), `controller_node.layered_callback` runs
   `Layered.step`: first `Overtaker.step` (`overtake.py`), then `Driver.step` with the other
   car's beams left out (`car_beams`). The overtaker:
   - off-map objects are measured along the raceline; the one on the line ahead is the other
     car, followed from scan to scan;
   - the raceline, the left lane and the right lane are simulated 4 s ahead against it, which
     gives the mode (TRACK / FOLLOW / PASS), a speed cap and the line to follow;
   - `pose_callback` then steers with a second `PurePursuit` on that line, which moves out to
     the lane and back gradually;
   - an object ahead whose speed, once known, stays under `static_speed` (a cone) is dropped
     and never taken again, so the Driver sees it and gap follow goes round it (AVOID wins over
     the overtaker's line while it lasts).

```mermaid
stateDiagram-v2
  [*] --> TRACK
  TRACK --> AVOID: ≥ min_points off-map points in the corridor ahead for enter_scans scans (and room to pass, if it is the moving car)
  TRACK --> FOLLOW: the moving car is ahead and the room beside it < pass_room
  FOLLOW --> AVOID: room ≥ pass_room for room_scans scans
  FOLLOW --> TRACK: the car has left the corridor for exit_time
  AVOID --> FOLLOW: no room for room_scans scans and the car is still > 0.5 m ahead
  AVOID --> TRACK: corridor clear from exit_behind (static) / exit_behind_moving (car) behind, for exit_time
```

## Configuration

- `fwc_pf/config/localize.yaml`: filter defaults (particles, sensor model, motion noise, ray
  caster, map name).
- `fwc_controller/config/experiment.yaml`: every tuned value (confidence mapping, noise gain,
  pure pursuit, avoidance, `gap_*` keys for gap follow).
- `experiment_launch.py config:=baseline|noise|speed|both` switches only `noise_speed_gain` and
  `adaptive_speed` on or off.

## Invariants and constraints

- **One merged parameter dict per node.** On Foxy, a yaml file keyed by node name wins over a
  dict passed after it, so launch overrides were silently ignored. `node_params` merges
  `localize.yaml` + `experiment.yaml` + overrides into one dict. Don't go back to passing the
  yaml files directly (see `DECISIONS.md`, D-006).
- **Keep the cores ROS-free.** `mcl.py`, `pure_pursuit.py`, `avoid.py`, `overtake.py`, `layered.py` and
  `gap_follow.py` must not import ROS. The tests depend on it.
- **The pose is the laser pose.** `/pf/pose/odom` and the TF child frame `pf_laser` are at the
  lidar, not at `base_link`. Gap follow's arcs account for this with `gap_rear_offset`.
- **Avoiding is never faster than tracking.** The AVOID speed is capped at pure pursuit's
  command, so `speed_scale` and the confidence slowdown apply in every mode.
- **No output before a 2D Pose Estimate.** The filter does no global init at start-up. The
  controller sends no `/drive` until it has a pose.
- **Map file location.** The map must be in `fwc_pf/maps/` and the package rebuilt. The
  controller's wall mask reads the same map through `/map_server/map`.
- **Bags for replay must contain `/initialpose`**: start recording before the 2D Pose Estimate.
