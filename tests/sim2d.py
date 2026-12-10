"""
Small 2D simulator for testing on the Mac, without ROS.

  World      - a map from fwc_pf/maps, with a numpy ray caster (sphere tracing on a distance
               transform), standing in for range_libc
  run_laps   - closed loop: kinematic car with drifting odometry and a noisy lidar ->
               mcl.ParticleFilter -> mcl.Confidence -> pure_pursuit.PurePursuit -> car,
               wired the way the ROS nodes are. Returns a log of every filter update.

The lidar, the filter and the map share one ray caster, so this checks the logic, not
real-world effects (wheel slip, reflections, a map that doesn't match the room).
"""

import os
import sys

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _pkg in ('fwc_pf', 'fwc_controller', 'analysis'):
    sys.path.insert(0, os.path.join(REPO, _pkg))

from fwc_pf import mcl  # noqa: E402
from fwc_controller import avoid  # noqa: E402
from fwc_controller import gap_follow  # noqa: E402
from fwc_controller import layered  # noqa: E402
from fwc_controller import overtake  # noqa: E402
from fwc_controller import pure_pursuit as pp  # noqa: E402
from plot_run import read_pgm  # noqa: E402

MAPS = os.path.join(REPO, 'fwc_pf', 'maps')
WAYPOINTS = os.path.join(REPO, 'fwc_controller', 'waypoints')
# gym / Hokuyo: 1080 beams over 270 deg; the filter keeps every 18th (angle_step)
FULL_ANGLES = np.linspace(-2.35, 2.35, 1080)
ANGLES = FULL_ANGLES[::18]
INC = FULL_ANGLES[1] - FULL_ANGLES[0]
CAR_LENGTH, CAR_WIDTH = 0.5, 0.3
CAR_BACK = 0.35          # m from the pose (laser) to the rear of the car
# a car closer to the real one: latency, servo speed and grip (calibrated against the car
# sessions: the Nov 30 profile hits a wall at speed_scale 1.0 and does demo 2 well at 0.3)
CAR_LIKE = {'latency': 0.1, 'steer_rate': 6.0, 'grip': 3.0}
# the sim's map is perfect (inlier ~0.95 when localized); experiment.yaml has the car's values
SIM_CONFIDENCE = {'conf_low': 0.7, 'conf_high': 0.95}


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def experiment_params():
    """Tuned values from config/experiment.yaml and fwc_pf/config/localize.yaml."""
    pf = load_yaml(os.path.join(REPO, 'fwc_pf', 'config', 'localize.yaml'))
    ex = load_yaml(os.path.join(REPO, 'fwc_controller', 'config', 'experiment.yaml'))
    pf_params = dict(pf['particle_filter']['ros__parameters'])
    pf_params.update(ex['particle_filter']['ros__parameters'])
    return pf_params, dict(ex['controller']['ros__parameters'])


class World:
    """Occupancy map + ray caster. Unknown cells count as free, as in range_libc."""

    def __init__(self, name, max_range=10.0):
        info = load_yaml(os.path.join(MAPS, name + '.yaml'))
        img = read_pgm(os.path.join(MAPS, info['image']))[::-1].astype(float)  # row 0 = origin
        occ = (255.0 - img) / 255.0
        if info.get('negate', 0):
            occ = 1.0 - occ
        self.occupied = occ > info['occupied_thresh']
        self.free = occ < info['free_thresh']
        self.resolution = float(info['resolution'])
        self.origin = np.array(info['origin'][:3], dtype=float)
        self.grid = mcl.GridMap(self.free, self.resolution, self.origin)
        self.dist = distance_transform_edt(~self.occupied)  # cells to the nearest wall
        self.max_px = max_range / self.resolution

    def to_cell(self, x, y):
        return (x - self.origin[0]) / self.resolution, (y - self.origin[1]) / self.resolution

    def clearance(self, x, y):
        """Distance (m) from (x, y) to the nearest wall; 0 outside the map."""
        cx, cy = self.to_cell(x, y)
        h, w = self.dist.shape
        if not (0 <= cx < w and 0 <= cy < h):
            return 0.0
        return float(self.dist[int(cy), int(cx)]) * self.resolution

    def clearances(self, points):
        """clearance() for many points at once."""
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        cx, cy = self.to_cell(points[:, 0], points[:, 1])
        h, w = self.dist.shape
        ok = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
        out = np.zeros(len(points))
        out[ok] = self.dist[cy[ok].astype(np.intp), cx[ok].astype(np.intp)] * self.resolution
        return out

    def raycast(self, poses, angles):
        """Ranges (m), shape (len(poses), len(angles))."""
        poses = np.asarray(poses, dtype=float)
        cx, cy = self.to_cell(poses[:, 0:1], poses[:, 1:2])
        theta = poses[:, 2:3] + np.asarray(angles)[None, :]
        dx, dy = np.cos(theta), np.sin(theta)
        cx = np.broadcast_to(cx, theta.shape)
        cy = np.broadcast_to(cy, theta.shape)
        h, w = self.dist.shape
        t = np.zeros(theta.shape)
        for _ in range(60):
            ix = np.floor(cx + t * dx).astype(np.intp)
            iy = np.floor(cy + t * dy).astype(np.intp)
            inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
            d = np.where(inside, self.dist[np.clip(iy, 0, h - 1), np.clip(ix, 0, w - 1)], 0.0)
            step = np.where(d >= 1.0, d - 0.5, 0.0)
            if not step.any():
                break
            t = np.minimum(t + step, self.max_px)
        return t * self.resolution


def load_path(name, controller_params):
    path = pp.prepare_path(pp.load_waypoints(os.path.join(WAYPOINTS, name + '.csv')),
                           controller_params['waypoint_spacing'],
                           controller_params['smoothing_window'])
    speeds = pp.speed_profile(path, controller_params['max_speed'],
                              controller_params['min_speed'],
                              controller_params['max_lateral_accel'],
                              controller_params['max_decel'])
    return path, speeds


def rect_ranges(origin, angles, rects, max_range=10.0):
    """Ranges (m) from origin (x, y, yaw) to the nearest of the rectangles (x, y, yaw, length,
    width) along each beam; max_range where none is hit."""
    out = np.full(len(angles), max_range)
    theta = origin[2] + np.asarray(angles)
    for cx, cy, yaw, length, width in rects:
        c, s = np.cos(yaw), np.sin(yaw)
        ox, oy = origin[0] - cx, origin[1] - cy
        o = np.array([c * ox + s * oy, -s * ox + c * oy])
        d = np.stack([np.cos(theta - yaw), np.sin(theta - yaw)])
        half = np.array([length / 2.0, width / 2.0])[:, None]
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (-half - o[:, None]) / d
            t2 = (half - o[:, None]) / d
        lo = np.nanmax(np.where(np.isnan(t1), -np.inf, np.minimum(t1, t2)), axis=0)
        hi = np.nanmin(np.where(np.isnan(t1), np.inf, np.maximum(t1, t2)), axis=0)
        hit = (hi >= np.maximum(lo, 0.0))
        out = np.where(hit, np.minimum(out, np.maximum(lo, 0.0)), out)
    return out


def inside(points, rect, margin=0.0):
    cx, cy, yaw, length, width = rect
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = points[:, 0] - cx, points[:, 1] - cy
    u, w = c * dx + s * dy, -s * dx + c * dy
    return (np.abs(u) <= length / 2 + margin) & (np.abs(w) <= width / 2 + margin)


def car_rect(pose):
    """The car's footprint as a rectangle; pose = laser pose."""
    mid = CAR_LENGTH / 2 - CAR_BACK
    return (pose[0] + mid * np.cos(pose[2]), pose[1] + mid * np.sin(pose[2]), pose[2],
            CAR_LENGTH, CAR_WIDTH)


def outline(rect, n=6):
    cx, cy, yaw, length, width = rect
    u = np.concatenate([np.linspace(-1, 1, n), np.ones(3), np.linspace(1, -1, n), -np.ones(3)])
    w = np.concatenate([np.full(n, -1.0), np.linspace(-1, 1, 3), np.ones(n), np.linspace(1, -1, 3)])
    u, w = u * length / 2, w * width / 2
    c, s = np.cos(yaw), np.sin(yaw)
    return np.column_stack([cx + c * u - s * w, cy + s * u + c * w])


def circle_ranges(origin, angles, circles, max_range=10.0):
    """Ranges (m) from origin (x, y, yaw) to the nearest of the circles (x, y, radius) along
    each beam; max_range where none is hit."""
    out = np.full(len(angles), max_range)
    theta = origin[2] + np.asarray(angles)
    dx, dy = np.cos(theta), np.sin(theta)
    for cx, cy, r in circles:
        fx, fy = origin[0] - cx, origin[1] - cy
        b = fx * dx + fy * dy
        disc = b * b - (fx * fx + fy * fy - r * r)
        t = -b - np.sqrt(np.maximum(disc, 0.0))
        hit = (disc >= 0.0) & (t >= 0.0)
        out = np.where(hit, np.minimum(out, t), out)
    return out


def rect_distance(point, rect):
    """Distance from a point to a rectangle (0 inside it)."""
    cx, cy, yaw, length, width = rect
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = point[0] - cx, point[1] - cy
    u, w = abs(c * dx + s * dy) - length / 2, abs(-s * dx + c * dy) - width / 2
    return float(np.hypot(max(u, 0.0), max(w, 0.0)))


def contact(world, pose, rects, circles=()):
    """True if the car touches a wall, one of the rectangles or one of the circles."""
    me = car_rect(pose)
    pts = outline(me)
    if world.clearances(pts).min() < world.resolution:
        return True
    if any(rect_distance(c[:2], me) < c[2] for c in circles):
        return True
    return any(inside(pts, r).any() or inside(outline(r), me).any() for r in rects)


def depth(world, pose, rects, circles=()):
    """How far the car is into walls / rectangles / circles (m, 0 = not touching): used to let
    a car that touches something move only so that it doesn't go further in."""
    me = car_rect(pose)
    pts = outline(me)
    d = float(np.maximum(world.resolution - world.clearances(pts), 0.0).sum())
    for c in circles:
        d += max(c[2] - rect_distance(c[:2], me), 0.0)
    for r in rects:
        d += float(inside(pts, r).sum() + inside(outline(r), me).sum()) * 0.01
    return d


def path_pose(path, s):
    """x, y, yaw at arc length s (m) along the closed path."""
    spacing = float(np.mean(np.hypot(*np.diff(path, axis=0).T)))
    i = int(round(s / spacing)) % len(path)
    d = path[(i + 2) % len(path)] - path[i - 2]
    return path[i, 0], path[i, 1], float(np.arctan2(d[1], d[0]))


def random_boxes(path, n=3, seed=0, min_gap=3.0, size=0.3, start=3.0):
    """n square boxes centred on the raceline at random places, at least min_gap m apart along
    it and not within `start` m after its start, each turned by up to +-0.5 rad."""
    rng = np.random.default_rng(seed)
    length = len(path) * float(np.mean(np.hypot(*np.diff(path, axis=0).T)))
    while True:
        s = np.sort(rng.uniform(start, length - 1.0, n))
        if np.all(np.diff(np.append(s, s[0] + length)) > min_gap):
            break
    boxes = []
    for si in s:
        x, y, yaw = path_pose(path, si)
        boxes.append((x, y, yaw + rng.uniform(-0.5, 0.5), size, size))
    return boxes


def offset_point(path, s, lateral):
    """The point `lateral` m to the left of the raceline at arc length s."""
    x, y, yaw = path_pose(path, s)
    return x - lateral * np.sin(yaw), y + lateral * np.cos(yaw)


def chicane(path, s, gap=1.0, lateral=0.3, first=1, diameter=0.28):
    """Two cones `gap` m apart along the raceline, the first `lateral` m to its left
    (first=1) or right (first=-1), the second as far to the other side."""
    r = diameter / 2
    return [offset_point(path, s, first * lateral) + (r,),
            offset_point(path, s + gap, -first * lateral) + (r,)]


def wall_strips(world, path, places, inset=0.2, length=1.2, thickness=0.05):
    """Thin boxes along the wall nearest the raceline at each arc length in `places`, sticking
    `inset` m out of the mapped wall into the track: a wall that is not where the map has it."""
    out = []
    for s in places:
        x, y, yaw = path_pose(path, s)
        nx, ny = -np.sin(yaw), np.cos(yaw)
        steps = np.arange(0.05, 2.0, 0.01)
        best = None
        for sign in (1.0, -1.0):
            c = world.clearances(np.column_stack([x + sign * steps * nx, y + sign * steps * ny]))
            hit = np.flatnonzero(c < world.resolution)
            if len(hit) and (best is None or steps[hit[0]] < best[1]):
                best = (sign, steps[hit[0]])
        if best is None:
            continue
        sign, d = best
        m = d - inset + thickness / 2
        out.append((x + sign * m * nx, y + sign * m * ny, yaw, length, thickness))
    return out


def random_cones(path, n=4, seed=0, min_gap=1.5, diameter=0.28, start=3.0):
    """n round cones (x, y, radius) centred on the raceline at random places, at least min_gap
    m apart along it and not within `start` m after its start."""
    rng = np.random.default_rng(seed)
    length = len(path) * float(np.mean(np.hypot(*np.diff(path, axis=0).T)))
    while True:
        s = np.sort(rng.uniform(start, length - 1.0, n))
        if np.all(np.diff(np.append(s, s[0] + length)) > min_gap):
            break
    return [path_pose(path, si)[:2] + (diameter / 2,) for si in s]


def run_laps(world, path_name, laps=3, speed_scale=0.6, adaptive_speed=False,
             noise_speed_gain=0.0, particles=500, init_error=(0.3, -0.2, 0.2),
             events=(), max_time=None, seed=0, sim_dt=0.005, pf_dt=0.025,
             avoid_on=False, boxes=(), cones=(), opponent=None, solid=False, params=None,
             latency=0.0, steer_rate=None, grip=None, overtake_on=False):
    """Drive `laps` laps from the raceline start. Returns a dict of per-update arrays.

    events: (time s, kind, value) - 'kidnap' (dx, dy, dyaw) moves the real car; 'reset'
    gives the filter a new 2D Pose Estimate at the real car's pose + value (dx, dy, dyaw);
    'occlude' (duration s) blocks the lidar's left half (ranges 0.3 m).
    avoid_on: run avoid.Driver (TRACK / AVOID) on the full scan, as the controller node does.
    boxes: static rectangles (x, y, yaw, length, width) that the map doesn't have.
    cones: static circles (x, y, radius) that the map doesn't have.
    opponent: {'speed': m/s, 'ahead': m, 'wobble': m, 'offset': m} - a car driving the
    raceline (shifted `offset` m to its left), starting `ahead` m in front of us, swaying up to
    `wobble` m sideways (6 s period), at a steady speed, bends included; it doesn't react to us.
    overtake_on: run overtake.Overtaker (TRACK / FOLLOW / PASS on passing lanes). With avoid_on
    too (demo 3) both run, layered as in the controller node (layered.Layered): gap follow for
    still objects, the passing lanes for the other car.
    solid: walls, boxes and cones stop the car (a step further into one is undone and the speed
    set to 0, the odometry reads 0 too; moving off or scraping along it without turning is
    allowed), as on the real car;
    else the car drives through them.
    params: controller parameters to change (on top of experiment.yaml).
    latency: s from a command to the car acting on it (ROS, VESC, servo).
    steer_rate: rad/s the steering servo can turn at most (None = at once).
    grip: m/s^2 lateral acceleration the tyres hold; faster than that in a bend the car
    understeers (its path curvature is capped at grip / v^2). None = no limit.
    The defaults are the ideal car; tests/demo_sim.py uses CAR_LIKE.
    """
    rng = np.random.default_rng(seed)
    pf_params, ctl = experiment_params()
    ctl.update(params or {})
    pf_keep = {k: v for k, v in pf_params.items() if k in mcl.DEFAULTS}
    pf_keep.update(max_particles=particles, noise_speed_gain=noise_speed_gain)
    pf = mcl.ParticleFilter(world.grid, world.raycast, rng=rng, **pf_keep)
    conf = mcl.Confidence(SIM_CONFIDENCE['conf_low'], SIM_CONFIDENCE['conf_high'],
                          pf_params['conf_alpha'])
    path, speeds = load_path(path_name, ctl)
    pursuit = pp.PurePursuit(
        path, speeds, ctl['lookahead_distance'], ctl['lookahead_speed_gain'],
        ctl['wheelbase'], ctl['max_steering'], speed_scale, ctl['search_window'],
        adaptive_speed, ctl['conf_min_speed'], ctl['conf_rise_rate'],
        ctl['lookahead_conf_gain'], ctl.get('speed_preview', 0.0))
    driver = None
    overtaker = None
    if overtake_on:
        _, gap_params = avoid.split_params(ctl)
        mask = avoid.WallMask(world.occupied, world.resolution, world.origin,
                              ctl.get('ot_wall_margin', overtake.DEFAULTS['wall_margin']))
        overtaker = overtake.Overtaker(
            path, speed_scale * speeds, mask,
            overtake.lane_speed_fn(ctl['max_speed'], ctl['min_speed'], ctl['max_lateral_accel'],
                                   ctl['max_decel'], speed_scale),
            gap_follow.GapFollow(**gap_params), **overtake.split_params(ctl))
        # one pure pursuit for the line the overtaker hands out (a lane, partly moved out)
        lane_pursuit = pp.PurePursuit(
            path, speeds, ctl['lookahead_distance'], ctl['lookahead_speed_gain'],
            ctl['wheelbase'], ctl['max_steering'], speed_scale, ctl['search_window'],
            adaptive_speed, ctl['conf_min_speed'], ctl['conf_rise_rate'],
            ctl['lookahead_conf_gain'], ctl.get('speed_preview', 0.0))
    if avoid_on:
        avoid_params, gap_params = avoid.split_params(ctl)
        mask = avoid.WallMask(world.occupied, world.resolution, world.origin,
                              avoid_params.get('wall_margin', avoid.DEFAULTS['wall_margin']))
        driver = avoid.Driver(path, mask, gap_follow.GapFollow(**gap_params), **avoid_params)
    stack = layered.Layered(driver, overtaker) if driver is not None and overtaker else None
    spacing = float(np.mean(np.hypot(*np.diff(path, axis=0).T)))

    # real car at the raceline start, facing along it
    heading = np.arctan2(*(path[5] - path[0])[::-1])
    car = np.array([path[0, 0], path[0, 1], heading])
    v = 0.0
    odom = car.copy()        # drifting odometry pose (gym/VESC style)
    odom_anchor = None
    pf.init_pose(car[0] + init_error[0], car[1] + init_error[1], car[2] + init_error[2])
    steer = command = 0.0
    queue = []               # (time, steering, speed) commands still on their way
    act_steer = act_cmd = 0.0   # what the car is acting on now
    wheel = 0.0              # the steering angle the wheels are at
    blocked = False          # a step was blocked by a wall/cone since the last log entry
    events = sorted(events)
    occluded_until = -1.0

    log = {k: [] for k in ('t', 'true', 'pose', 'inlier', 'spread', 'ess', 'confidence',
                           'command', 'speed', 'offset', 'clearance', 'lap', 'mode',
                           'contact', 'progress', 'opp_progress')}
    lap, last_idx = 0, 0
    t, next_pf = 0.0, 0.0
    max_time = max_time or laps * len(path) * 0.05 / (0.25 * speed_scale * ctl['max_speed']) + 20
    while lap < laps and t < max_time:
        while events and events[0][0] <= t:
            _, kind, value = events.pop(0)
            if kind == 'kidnap':
                c, s = np.cos(car[2]), np.sin(car[2])
                car = car + [c * value[0] - s * value[1], s * value[0] + c * value[1], value[2]]
            elif kind == 'reset':
                pf.init_pose(car[0] + value[0], car[1] + value[1], car[2] + value[2])
                odom_anchor = None
                conf.reset()
            elif kind == 'occlude':
                occluded_until = t + value

        # car physics: speed follows the command with an acceleration limit
        while queue and queue[0][0] <= t:
            _, act_steer, act_cmd = queue.pop(0)
        if not latency:
            act_steer, act_cmd = steer, command
        step_max = np.inf if steer_rate is None else steer_rate * sim_dt
        wheel += float(np.clip(act_steer - wheel, -step_max, step_max))
        v += np.clip(act_cmd - v, -9.5 * sim_dt, 7.0 * sim_dt)
        kappa = np.tan(wheel) / ctl['wheelbase']
        if grip is not None and v * v * abs(kappa) > grip:
            kappa = np.sign(kappa) * grip / (v * v)        # understeer
        yaw_rate = v * kappa
        step = np.array([v * np.cos(car[2]) * sim_dt, v * np.sin(car[2]) * sim_dt,
                         yaw_rate * sim_dt])
        moved = car + step
        if solid and contact(world, moved, list(boxes), cones):
            now = depth(world, car, list(boxes), cones)
            if depth(world, moved, list(boxes), cones) > now:
                # a corner against a wall: the car scrapes along it without turning
                moved = car + step * [1.0, 1.0, 0.0]
                if depth(world, moved, list(boxes), cones) > now:
                    moved = None
            blocked = True
            if moved is None:
                v, yaw_rate = 0.0, 0.0       # blocked: the car can't go further in
            else:
                car = moved
        else:
            car = moved
        # odometry: 2 % speed error, 3 % yaw rate error, a little noise
        v_o = v * 1.02 + rng.normal(0, 0.02)
        w_o = yaw_rate * 0.97 + rng.normal(0, 0.02)
        odom = odom + [v_o * np.cos(odom[2]) * sim_dt, v_o * np.sin(odom[2]) * sim_dt, w_o * sim_dt]
        t += sim_dt

        if t < next_pf:
            continue
        next_pf += pf_dt
        rects = list(boxes)
        opp_s = None
        if opponent is not None:
            opp_s = opponent['ahead'] + opponent['speed'] * t
            ox, oy, oyaw = path_pose(path, opp_s)
            sway = (opponent.get('offset', 0.0)
                    + opponent.get('wobble', 0.0) * np.sin(2 * np.pi * t / 6.0))
            ox, oy = ox - sway * np.sin(oyaw), oy + sway * np.cos(oyaw)
            rects.append(car_rect((ox, oy, oyaw)))
        angles = FULL_ANGLES if (driver is not None or overtaker is not None or rects or cones) \
            else ANGLES
        truth = world.raycast(car[None, :], angles)[0]
        if rects:
            truth = np.minimum(truth, rect_ranges(car, angles, rects))
        if cones:
            truth = np.minimum(truth, circle_ranges(car, angles, cones))
        full = truth + rng.normal(0, 0.01, len(angles))
        obs = full[::18] if len(angles) == len(FULL_ANGLES) else full
        if t < occluded_until:
            obs[ANGLES > 0] = 0.3
        if odom_anchor is None:      # the filter's first odometry after a (re)set
            odom_anchor = odom.copy()
            continue
        action = mcl.odom_delta(odom_anchor, odom)
        odom_anchor = odom.copy()
        pose = pf.update(action, v_o, obs, ANGLES)
        c = conf.update(pf.stats[0])
        steer_pp, command, goal = pursuit.step(pose[0], pose[1], pose[2], v_o, c, pf_dt)
        mode = avoid.TRACK
        cmd = None
        if stack is not None:
            mode, cmd, _ = stack.step(t, pose, pursuit.index, v_o, full, FULL_ANGLES[0], INC,
                                      steer, goal, command)
        if overtaker is not None:
            if stack is None:
                mode, _, cap = overtaker.step(t, pose, pursuit.index, v_o, full,
                                              FULL_ANGLES[0], INC, steer)
            cap = overtaker.cap
            if overtaker.target is not None:
                points, line_speeds = overtaker.target
                lane_pursuit.path = points
                lane_pursuit.speeds = line_speeds / speed_scale
                lane_pursuit.index = pursuit.index        # same waypoint numbering
                lane_pursuit.confidence = pursuit.confidence
                steer_pp, command, _ = lane_pursuit.step(pose[0], pose[1], pose[2], v_o, c,
                                                         pf_dt)
            if cap is not None:
                command = min(command, cap)
            if overtaker.braking:
                command = 0.0
            if overtaker.reverse is not None:          # stuck: backing up
                steer_pp, command = overtaker.reverse
        if stack is not None:
            if cmd is not None:                         # AVOID: gap follow drives
                steer_pp, command = cmd
            if stack.braking:
                command = 0.0
        elif driver is not None:
            mode, cmd, _ = driver.step(t, pose, pursuit.index, v_o, full, FULL_ANGLES[0], INC,
                                       steer, goal, command)
            if cmd is not None:
                if cmd[0] is None:                  # FOLLOW: pure pursuit, slower
                    command = min(command, cmd[1])
                else:
                    steer_pp, command = cmd
            if driver.braking:
                command = 0.0
        steer = steer_pp
        if latency:
            queue.append((t + latency, steer, command))

        idx = pp.nearest_index(path, car[0], car[1])
        if last_idx > 0.8 * len(path) and idx < 0.2 * len(path):
            lap += 1
        last_idx = idx
        log['t'].append(t)
        log['true'].append(car.copy())
        log['pose'].append(pose.copy())
        log['inlier'].append(pf.stats[0])
        log['spread'].append(pf.stats[1])
        log['ess'].append(pf.stats[2])
        log['confidence'].append(c)
        log['command'].append(command)
        log['speed'].append(v)
        log['offset'].append(float(np.hypot(*(path[idx] - car[:2]))))
        log['clearance'].append(world.clearance(car[0], car[1]))
        log['lap'].append(lap)
        log['mode'].append(mode)
        log['contact'].append(blocked or contact(world, car, rects, cones))
        blocked = False
        log['progress'].append((lap * len(path) + idx) * spacing)
        log['opp_progress'].append(np.nan if opp_s is None else opp_s)
    out = {k: np.array(val) for k, val in log.items()}
    out['laps'] = lap
    out['err'] = np.hypot(*(out['pose'][:, :2] - out['true'][:, :2]).T)
    out['yaw_err'] = np.abs(mcl.wrap(out['pose'][:, 2] - out['true'][:, 2]))
    out['switches'] = (driver.switches if driver is not None
                       else overtaker.switches if overtaker is not None else 0)
    out['ot_switches'] = overtaker.switches if overtaker is not None else 0
    out['passes'] = overtaker.passes if overtaker is not None else 0
    out['recoveries'] = (driver.recoveries if driver is not None
                         else overtaker.recoveries if overtaker is not None else 0)
    return out


def summary(log):
    """One line per run, printed by the tests."""
    return ('laps %d  time %.1f s  pose err mean %.3f max %.3f m  offset max %.2f m  '
            'clearance min %.2f m  inlier mean %.2f  spread mean %.3f  conf mean %.2f'
            % (log['laps'], log['t'][-1], log['err'].mean(), log['err'].max(),
               log['offset'].max(), log['clearance'].min(), log['inlier'].mean(),
               log['spread'].mean(), log['confidence'].mean()))
