# Fast When Certain

Uncertainty-aware speed control for an F1TENTH car. The particle filter reports how sure it is of the car's pose, and the car slows down only when it isn't sure. Course project, Fall 2026. **Complete:** demos 1 and 2 ran 10 clean laps on the car at `speed_scale` 0.85; demo 3 was evaluated in simulation.

The car also gets around obstacles that aren't in the map. Course demos (10 laps each, top speed ≥ 2 m/s), each one adding a layer (`demo:=1|2|3`):

1. path tracking: pure pursuit only;
2. 3–4 cones on the track: pure pursuit + follow-the-gap around the cones, then back to the line;
3. overtaking a slower car: pure pursuit + follow-the-gap + passing lanes for the other car.

More: [demos](docs/DEMOS.md) · [architecture](docs/ARCHITECTURE.md) · [decisions](docs/DECISIONS.md) · [roadmap](docs/ROADMAP.md) · [changelog](docs/CHANGELOG.md) · [tech stack](docs/TECH_STACK.md) · [run log](docs/run_log.md)

## Demo videos (real car, re-mapped track, `speed_scale` 0.85)

<table>
<tr>
<td align="center"><a href="https://github.com/user-attachments/assets/5e9838ff-acc4-41a8-bf1b-f9fd98f02248"><img width="240" height="426" alt="Demo 1: path tracking" src="https://github.com/user-attachments/assets/55bafe36-08c3-432c-a3d9-e2328e5b6bee"></a><br><b>Demo 1: path tracking</b><br>pure pursuit only</td>
<td align="center"><a href="https://github.com/user-attachments/assets/a4e72512-fc64-458d-a333-8ee11181b838"><img width="240" height="426" alt="Demo 2: static obstacles" src="https://github.com/user-attachments/assets/eea23682-d0ba-4613-b4e2-1b3758a83541"></a><br><b>Demo 2: static obstacles</b><br>pure pursuit + follow-the-gap</td>
</tr>
</table>

The GIFs run at 1.5× speed; click one for the full-speed video.

## Repository layout

```
fwc_pf/          particle filter (ROS 2 package): the f1tenth/particle_filter math in a
                 ROS-free core (mcl.py) with a thin node, plus /pf/stats, /pf/confidence
                 and speed-scaled motion noise
  maps/          track map goes here (track.pgm + track.yaml); levine is the sim map
fwc_controller/  pure pursuit with confidence-aware speed (from my Lab 4 node),
                 obstacle avoidance (avoid.py: TRACK / AVOID; gap_follow.py: the
                 gap-follow lab, guided towards the raceline), overtaking on passing
                 lanes (overtake.py: TRACK / FOLLOW / PASS), demo 3's stack of both
                 (layered.py) and the experiment launch file
  config/        experiment.yaml: all tuned values
  waypoints/     raceline: track.csv (car), levine.csv (sim)
scripts/         car_setup.sh (install + build), record.sh (record a run), monitor.py
                 (filter health once a second), bag_to_csv.py (bag -> CSV files),
                 replay.sh (rerun the filter on a bag), waypoint_logger.py (record a
                 one-lap raceline straight to x,y CSV)
sim/             gym assets: levine_obs map (obstacles drawn in), see sim/README.md
analysis/        plot_run.py (one run on the map), summarize.py (laps, failures, results)
docs/            DEMOS (course demos: code, commands, evidence), ARCHITECTURE, DECISIONS,
                 ROADMAP, CHANGELOG, TECH_STACK, run_log
tests/           pytest on a laptop, no ROS: a 2D simulator (sim2d.py) drives the real
                 filter and controller code in closed loop; fake_ros.py runs the two
                 nodes and the launch file's parameter setup against it
```

## Tests (no ROS needed)

```bash
python3 -m venv ~/fwc-venv && ~/fwc-venv/bin/pip install numpy scipy matplotlib pyyaml pytest
~/fwc-venv/bin/python -m pytest tests          # ~15 minutes; -s prints a line per run
~/fwc-venv/bin/python tests/demo_sim.py --speed 0.85 --laps 10    # the 3 demos, 10 laps each
```

## Setup on the car (ROS 2 Foxy)

**1. Install and build** (one command; rerun it any time to update to the latest version)

```bash
git clone https://github.com/AbhilashSomigari/fast-when-certain.git ~/f1tenth_ws/src/fast-when-certain
bash ~/f1tenth_ws/src/fast-when-certain/scripts/car_setup.sh      # in the VM: ... car_setup.sh ~/sim_ws
source ~/f1tenth_ws/install/setup.bash
```

It installs the Python/ROS dependencies and range_libc (CPU build; the filter uses `cddt` ray
casting with 2000 particles, so no CUDA is needed), then builds `fwc_pf` and `fwc_controller`.

**2. Map the track**

```bash
ros2 launch f1tenth_stack bringup_launch.py
ros2 launch slam_toolbox online_async_launch.py \
  params_file:=$HOME/f1tenth_ws/src/f1tenth_system/f1tenth_stack/config/f1tenth_online_async.yaml
# drive 2 slow laps with the joystick, end where you started, then:
ros2 run nav2_map_server map_saver_cli -f ~/f1tenth_ws/src/fast-when-certain/fwc_pf/maps/track
```

Stop SLAM, rebuild `fwc_pf` so the map gets installed, then commit and push `fwc_pf/maps/track.*`.
Then drive 2 slow, smooth laps from the start mark while recording (step 4), and copy that
bag's `pose.csv` to `fwc_controller/waypoints/track.csv`. The controller cuts it to one lap
and smooths it. Without a bag: `python3 scripts/waypoint_logger.py ~/track.csv` while you drive one
lap (filter running, pose set), then copy that file instead.

**3. Localize**

```bash
ros2 launch f1tenth_stack bringup_launch.py
ros2 launch fwc_pf localize_launch.py
rviz2 -d ~/f1tenth_ws/src/fast-when-certain/fwc_pf/rviz/pf.rviz
```

Start a recording first (step 4) if you want to replay it later, then click **2D Pose Estimate**
on the car's real spot, and drive slowly. Checks:

- `ros2 topic hz /pf/pose/odom`: about 30 Hz or more
- `python3 scripts/monitor.py`: inlier ratio steady and high, confidence near 1 when localized

The filter publishes TF `map → pf_laser` (its own frame, so the car's TF tree is untouched) and the scan in that frame on `/pf/viz/scan`: in RViz the scan should sit on the map's walls.

**4. Record, convert, plot**

```bash
./scripts/record.sh slow_test                      # Ctrl+C to stop; bag lands in ~/bags/
python3 scripts/bag_to_csv.py ~/bags/<bag name>    # writes ~/bags/<bag name>_csv/
python3 analysis/plot_run.py ~/bags/<bag name>_csv fwc_pf/maps/track.yaml
```

**5. Run an experiment**

```bash
ros2 launch f1tenth_stack bringup_launch.py
ros2 launch fwc_controller experiment_launch.py config:=baseline speed_scale:=0.4
```

`config` is `baseline`, `noise` (speed-scaled motion noise in the filter), `speed`
(confidence-aware speed and lookahead) or `both`. Set the pose in RViz, then hold RB.
For the course demos add `demo:=1` (pure pursuit only), `demo:=2` (+ gap follow around cones)
or `demo:=3` (+ gap follow + overtaking); `demo` wins over `avoid:=`. Without `demo`,
obstacle avoidance is on (`experiment.yaml`); turn it off with `avoid:=false`.
The current mode is on `/controller/mode` (0 TRACK, 1 AVOID, 2 FOLLOW, 3 PASS) and in the launch log.
In the sim, add `sim:=true` (levine map and raceline, `/ego_racecar/odom`).
`particles:=1000` overrides the particle count for every config.

Name each recording after its config and speed, e.g. `./scripts/record.sh baseline_s0.4`, then:

```bash
python3 analysis/summarize.py fwc_controller/waypoints/track.csv ~/bags/*_csv            # results
python3 analysis/summarize.py --signals fwc_controller/waypoints/track.csv ~/bags/*_csv  # conf_low/high
```

**6. Tune the noise gain by replay** (VM, no car): run a recorded bag through the filter again with
a different `noise_speed_gain` k. The bag must contain the `/initialpose` (start recording before the
2D Pose Estimate).

```bash
for k in 0 0.25 0.5 1.0; do ./scripts/replay.sh ~/bags/<bag name> $k; done
python3 analysis/summarize.py fwc_controller/waypoints/track.csv ~/bags/*_replay_k*_csv   # grouped by k
```

Fewer pose jumps (and, on a tie, lower mean spread) is better.

## Confidence (`/pf/stats`, `/pf/confidence`)

| Index | Name | Meaning |
| --- | --- | --- |
| 0 | inlier | Fraction of lidar beams within `inlier_threshold` (0.2 m) of the range ray cast from the map at the filter's pose. Low when the scan doesn't fit the map there. |
| 1 | spread | Weighted std of particle positions (m). |
| 2 | ess | Effective sample size ÷ number of particles (0–1). |

`/pf/confidence` (0–1) is the inlier ratio mapped linearly between `conf_low` and `conf_high`
in `fwc_controller/config/experiment.yaml`, then smoothed. It uses the inlier ratio because
it looks only at the pose, not at the particle cloud: the adaptive motion noise widens the
cloud (and the spread) by itself, which would make a spread-based confidence slow the car
down for no reason. Spread and ESS are recorded for comparison.
