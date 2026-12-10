# Technology stack

| Technology | Version | Role | Why chosen | Alternatives considered |
|---|---|---|---|---|
| ROS 2 | Foxy | Middleware on the car and in the sim VM | What the course car runs | — |
| Python | 3 (Foxy's, 3.8 on Ubuntu 20.04) | Both nodes and all tooling | Reuses the course labs' code. Fast enough at the update rates measured in the VM (67–82 filter updates/s) | C++ controller (dropped, D-002) |
| f1tenth/particle_filter | `foxy-devel`, MIT | Source of the MCL math (vendored and refactored into `fwc_pf`) | Known-good filter for this car | Writing MCL from scratch |
| range_libc | CPU build, `cddt` method | Ray casting in the filter | No CUDA build needed on the car (D-005) | `rmgpu` (faster, needs CUDA) |
| numpy / scipy | system / venv | Array math, EDT ray caster in the test sim | Standard | — |
| nav2_map_server | Foxy | Serves the map to the filter and the controller | Standard in the f1tenth stack | — |
| f1tenth_gym_ros | — | Simulator in the VM (levine map) | Course simulator | — |
| SQLite (`sqlite3` module) | stdlib | Reads ROS 2 bags in `bag_to_csv.py` | Foxy has no `rosbag2_py` | `rosbag2_py` (not on Foxy) |
| matplotlib | venv | `plot_run.py` | Standard | — |

## Dev tooling

| Tool | Purpose | Config file |
|---|---|---|
| pytest | Unit + closed-loop tests without ROS (87 tests; ~15 min alone, ~40 min next to a demo_sim run) | `tests/conftest.py` |
| `tests/demo_sim.py` | The three demos as 3- or 10-lap sim runs in parallel (`--speed`, `--laps`, `--kinds`, `--set key=value`, `--json`) | — |
| `tests/sim2d.py` | 2D world: map, EDT sphere-tracing ray caster, bicycle model, drifting odometry, boxes, opponent car | — |
| `tests/fake_ros.py` | Runs both nodes and `experiment_launch.launch_setup` on a fake message bus | — |
| flake8 / ament lint | Style (`fwc_pf/test/`) | `setup.cfg` |
| colcon | Build on the car and in the VM | `package.xml`, `setup.py` |

TODO(verify): exact Python, numpy and scipy versions on the car.
