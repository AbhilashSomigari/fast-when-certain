<div align="center">

# Fast When Certain

**Uncertainty-aware speed control for an F1TENTH race car**

*The particle filter reports how sure it is of the car's pose, and the car slows down only when it isn't sure.*

![ROS 2 Foxy](https://img.shields.io/badge/ROS_2-Foxy-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![Tests](https://img.shields.io/badge/tests-88_pytest,_no_ROS-2ea44f)
![F1TENTH](https://img.shields.io/badge/F1TENTH-1%2F10_scale-orange)

<table>
<tr>
<td align="center"><a href="https://github.com/user-attachments/assets/5e9838ff-acc4-41a8-bf1b-f9fd98f02248"><img width="240" height="426" alt="Demo 1: path tracking" src="https://github.com/user-attachments/assets/55bafe36-08c3-432c-a3d9-e2328e5b6bee"></a><br><b>Demo 1 · Path tracking</b><br><sub>pure pursuit only</sub></td>
<td align="center"><a href="https://github.com/user-attachments/assets/a4e72512-fc64-458d-a333-8ee11181b838"><img width="240" height="426" alt="Demo 2: static obstacles" src="https://github.com/user-attachments/assets/eea23682-d0ba-4613-b4e2-1b3758a83541"></a><br><b>Demo 2 · Static obstacles</b><br><sub>pure pursuit + follow-the-gap</sub></td>
</tr>
</table>

<sub>The real car on the class track at <code>speed_scale</code> 0.85. The GIFs run at 1.5× speed; click one for the full video.</sub>

[How it works](#how-it-works) · [Results](#results) · [Quick start](#quick-start) · [On the car](#on-the-car) · [Docs](#documentation)

</div>

---

## The idea

A fast car needs a good pose estimate, and a particle filter's estimate is not equally good everywhere on the track. Fast When Certain turns how well the lidar scan fits the map into a **confidence value from 0 to 1**. The controller drives the full racing line when confidence is high and backs off toward a safe speed when it drops.

Around that core sit three course demos, each run for 10 laps at a top speed of at least 2 m/s. Each demo adds one layer to the controller:

| | Demo | Stack | Real car | Simulation (10 laps) |
|:-:|---|---|---|---|
| 1 | **Path tracking** | pure pursuit | ✅ 10 laps, no contact | 3/3 clean, top 2.04 m/s |
| 2 | **Static obstacles** | + follow-the-gap | ✅ 10 laps, no contact | 9/12 random cone layouts clean |
| 3 | **Overtaking** a slower car | + passing lanes | not run on the car | 8/8 runs, 0 contacts, 2–4 passes |

## How it works

```mermaid
flowchart LR
    L([Lidar scan]) --> PF
    O([Wheel odometry]) --> PF
    PF["<b>Particle filter</b><br/>2000 particles · CDDT ray casting"] -->|pose| C
    PF -->|confidence 0–1| C
    subgraph C [Controller]
        direction TB
        PP["<b>Pure pursuit</b><br/>speed profile × confidence"]
        GF["<b>Follow-the-gap</b><br/>static obstacles"]
        OT["<b>Overtaker</b><br/>passing lanes"]
    end
    C -->|/drive| V([VESC])
```

**Confidence.** The filter casts rays from its pose estimate and counts the share of lidar beams that land within 0.2 m of where the map says they should (the *inlier ratio*). Short beams that hit cones or people are left out. The ratio is mapped linearly between `conf_low` and `conf_high`, then smoothed. It reads only the pose, never the width of the particle cloud, so widening the cloud on purpose doesn't make the car slow down.

**Speed.** The raceline carries a speed profile limited by lateral acceleration and braking. Confidence $c$ scales it toward a floor:

$$v = v_{\min} + c\,(v_{\text{profile}} - v_{\min}), \qquad v_{\min} = 0.8\ \text{m/s}$$

Confidence may rise only 0.5 per second, and the lookahead grows by up to 0.3 m when confidence is low.

**Static obstacles.** Scan points that aren't on a map wall and fall inside a corridor along the raceline ahead switch the car to AVOID. A guided follow-the-gap then picks, from 31 short drivable arcs, the clear one closest to where pure pursuit wants to go. The car returns to the line once the corridor is clear, and backs up by itself if it gets stuck.

**Overtaking.** The other car is tracked by its distance along the raceline. The car waits in FOLLOW on a passing lane and starts a PASS only when a 4-second forward simulation of both cars says the pass and the merge after it are safe. Then pure pursuit follows the lane back to the raceline.

## Results

**Real car, final session** (re-mapped track, `speed_scale` 0.85): demos 1 and 2 each ran **10 laps without contact**. In demo 2 the car switched to gap follow at every cone and came back to the raceline. Both runs were observed and filmed.

**Simulation** (car-like 2D sim: 0.1 s latency, limited steering rate and grip, solid walls and cones):

| `speed_scale` | Top speed | Lap time | Demo 1 | Demo 2, random cones | Demo 3 vs a 1.0 m/s car |
|:-:|:-:|:-:|:-:|:-:|:-:|
| 0.6 | 1.44 m/s | 16.0 s | 3/3 | 5/6 | 8/8 clean, no passes |
| **0.85** | **2.04 m/s** | **11.4 s** | **3/3** | **9/12** | **8/8 clean, 2–4 passes** |
| 1.0 | 2.40 m/s | 9.9 s | 3/3 | 4/6 | 8/8 clean, 2–3 passes |
| 1.25 | 3.00 m/s | 8.3 s | 3/3 | 3/6 | 6/8 clean |

0.85 gives the best mix of speed, clean cone runs and passes. Full tables, the car session details and known limits are in [docs/DEMOS.md](docs/DEMOS.md).

> [!NOTE]
> **Known limits:** a cone sitting on the line right after one of the two tight loops can stop the car (the turn it needs is tighter than the car can make). A pass doesn't check its lane for cones. A car as fast as ours (≥ 1.5 m/s) is followed safely but not passed.

## Quick start

Everything except the ROS nodes runs on a laptop. `tests/sim2d.py` drives the real filter and controller code around the track in closed loop, and `tests/fake_ros.py` runs both nodes and the launch file against it.

```bash
python3 -m venv ~/fwc-venv && ~/fwc-venv/bin/pip install numpy scipy matplotlib pyyaml pytest
~/fwc-venv/bin/python -m pytest tests                              # 88 tests, ~15 min
~/fwc-venv/bin/python tests/demo_sim.py --speed 0.85 --laps 10     # the three demos
```

## On the car

ROS 2 Foxy on the F1TENTH stack. One script installs the dependencies (including a CPU build of range_libc) and builds both packages.

```bash
git clone https://github.com/AbhilashSomigari/fast-when-certain.git ~/f1tenth_ws/src/fast-when-certain
bash ~/f1tenth_ws/src/fast-when-certain/scripts/car_setup.sh
source ~/f1tenth_ws/install/setup.bash

ros2 launch f1tenth_stack bringup_launch.py
ros2 launch fwc_controller experiment_launch.py config:=both speed_scale:=0.85 demo:=1   # or demo:=2 / demo:=3
```

Set the pose with **2D Pose Estimate** in RViz, then hold **RB** on the joystick to let the code drive.

| Launch argument | Values |
|---|---|
| `demo` | `1` pure pursuit · `2` + follow-the-gap · `3` + follow-the-gap + overtaking |
| `config` | `baseline` · `noise` (speed-scaled motion noise) · `speed` (confidence-aware speed) · `both` |
| `speed_scale` | multiplies the speed profile (0.85 ≈ 2.0 m/s on the straights) |
| `sim` | `true` for the F1TENTH gym |

The current mode is published on `/controller/mode` (0 TRACK · 1 AVOID · 2 FOLLOW · 3 PASS) and logged with the reason for each switch.

<details>
<summary><b>Map the track and record a raceline</b></summary>

```bash
ros2 launch f1tenth_stack bringup_launch.py
ros2 launch slam_toolbox online_async_launch.py \
  params_file:=$HOME/f1tenth_ws/src/f1tenth_system/f1tenth_stack/config/f1tenth_online_async.yaml
# drive 2 slow laps with the joystick, end where you started, then:
ros2 run nav2_map_server map_saver_cli -f ~/f1tenth_ws/src/fast-when-certain/fwc_pf/maps/track
```

Rebuild `fwc_pf` so the map is installed. For the raceline, start the filter (`ros2 launch fwc_pf localize_launch.py`), set the pose, and drive one smooth lap with `python3 scripts/waypoint_logger.py ~/track.csv`. Copy the file to `fwc_controller/waypoints/track.csv` and rebuild `fwc_controller`; the controller cuts it to one lap and smooths it.

</details>

<details>
<summary><b>Record and analyse runs</b></summary>

```bash
./scripts/record.sh demo1_track_both_s0.85          # Ctrl+C to stop; the bag goes to ~/bags/
python3 scripts/bag_to_csv.py ~/bags/<bag>           # writes ~/bags/<bag>_csv/
python3 analysis/plot_run.py ~/bags/<bag>_csv fwc_pf/maps/track.yaml
python3 analysis/summarize.py fwc_controller/waypoints/track.csv ~/bags/*_csv
```

`summarize.py` reports laps, lap times, failures, the measured top speed and the confidence. With `--signals` it suggests `conf_low` and `conf_high` from clean laps. `python3 scripts/monitor.py` prints the filter's health once a second while driving.

</details>

<details>
<summary><b>What the filter publishes</b></summary>

| Topic | Content |
|---|---|
| `/pf/pose/odom` | the pose estimate (laser frame) |
| `/pf/confidence` | confidence, 0–1 |
| `/pf/stats` | `[inlier ratio, spread (m), effective sample size ÷ N]` |
| `/pf/viz/scan` | the scan in the filter's own `pf_laser` frame, to check the fit in RViz |

</details>

## Repository layout

```
fwc_pf/            particle filter: ROS-free MCL core (mcl.py) + a thin ROS 2 node
fwc_controller/    pure pursuit, follow-the-gap (avoid.py, gap_follow.py), overtaking
                   (overtake.py), demo 3's stack (layered.py), launch file, tuned yaml
scripts/           car setup, recording, health monitor, bag → CSV, replay
analysis/          lap and failure summaries, run plots
tests/             2D simulator, fake ROS, 88 pytest tests, demo harness
sim/               maps for the F1TENTH gym
docs/              demos, architecture, decisions, roadmap, changelog
```

## Documentation

| | |
|---|---|
| [DEMOS](docs/DEMOS.md) | every demo: how the code meets it, commands, evidence, known limits |
| [ARCHITECTURE](docs/ARCHITECTURE.md) | nodes, topics, the controller's modes |
| [DECISIONS](docs/DECISIONS.md) | why things are the way they are (D-001 … D-025) |
| [ROADMAP](docs/ROADMAP.md) · [CHANGELOG](docs/CHANGELOG.md) | status and history |
| [TECH_STACK](docs/TECH_STACK.md) · [run log](docs/run_log.md) | tools, versions, the run log |

## Acknowledgments

The particle filter builds on [f1tenth/particle_filter](https://github.com/f1tenth/particle_filter) (MIT) and its range_libc ray caster. Pure pursuit and follow-the-gap started from my F1TENTH course labs.
