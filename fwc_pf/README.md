# fwc_pf

Particle filter localization, copied from [f1tenth/particle_filter](https://github.com/f1tenth/particle_filter) (branch `foxy-devel`, MIT license, see `LICENSE`).

Changes from upstream:

- Package renamed `particle_filter` → `fwc_pf`, so it can sit next to an upstream copy in the same workspace. The node and executable are still named `particle_filter`.
- Publishes `/pf/stats` (`std_msgs/Float32MultiArray`, `[inlier, spread, ess]`) and `/pf/confidence` (`std_msgs/Float32`, 0–1 from the inlier ratio) after every update. See `mcl.ParticleFilter.compute_stats()` and `mcl.Confidence`.
- `config/localize.yaml` loads `maps/track`, with CPU ray casting (`cddt`, 2000 particles).
- The math lives in a ROS-free core (`fwc_pf/mcl.py`), and `particle_filter.py` is a thin node around it. The node does no global init at start-up (nothing is published before a 2D Pose Estimate). It publishes TF `map → pf_laser` and the scan in that frame on `/pf/viz/scan`.
- Speed-scaled motion noise: dispersion × (1 + `noise_speed_gain` · |v|).
