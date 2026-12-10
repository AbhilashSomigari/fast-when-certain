# Sim assets (f1tenth_gym, VM only)

`maps/track.{png,pgm,yaml}`: the class track (same map as `fwc_pf/maps/track`; the PNG has the
same pixels as the PGM, for gyms that load `.png`). To run the gym on it, copy `track.png` and
`track.yaml` into `f1tenth_gym_ros/maps/`, set `map_path` to that `track` and `map_img_ext: '.png'`
in `sim.yaml`, spawn at the start mark (`sx: -4.92`, `sy: -2.21`, `stheta: 0.91`; the track was re-mapped on 2026-12-09, D-022), and launch with
`sim:=true waypoints:=track.csv`.

`maps/levine_obs.{png,yaml}`: the levine map with boxes and an ellipse drawn in. It has the same
size, resolution and origin as `fwc_pf/maps/levine`. It comes from the course's gap-follow lab.

## Intended use: obstacle avoidance (demo 2) in the gym

The gym should draw the obstacles (`levine_obs`), while the filter and the controller use the
clean `levine` map. The obstacles then show up in the scan but not in the map, the same way a cone
does on the car.

**Not supported by the launch file yet.** With `sim:=true`, `experiment_launch.py` starts no map
server of its own. The filter and the controller both read the gym's `/map_server/map`. If the gym
runs `levine_obs`, they get the obstacles as walls: AVOID never triggers, and pure pursuit drives
into them (only the TTC brake stops the car). Making this work needs a launch option that starts a
second map server for `levine` (under another name) and points both nodes at it.

## Gym setup (once that option exists)

1. Copy `maps/levine_obs.*` into `f1tenth_gym_ros/maps/`.
2. In `f1tenth_gym_ros/config/sim.yaml`, set `map_path` to that `levine_obs` (no extension) and
   rebuild `f1tenth_gym_ros`.
3. The default spawn `(0, 0)` overlaps a small box (x ∈ [-0.47, 0.33], y ∈ [0.03, 0.38]): set
   `sy: -0.3`.

Expect hard spots: the lab notes say a box narrows the bottom-right corner exit to about 0.8 m,
and the lanes beside the ellipse are 0.45 m wide for a 0.31 m car.
