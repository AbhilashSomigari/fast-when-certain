"""
When to leave the raceline and which way round, kept free of ROS so it can be tested.

The controller has two modes:
  TRACK - pure pursuit on the raceline (pure_pursuit.PurePursuit), the default.
  AVOID - follow the gap on the full scan (gap_follow.GapFollow).

On every scan, Driver.step:
  1. scan_points      - every beam as a point in the map, from the filter's (laser) pose.
  2. WallMask         - drop points within wall_margin of a wall in the map: what is left is
                        something the map doesn't have (a box, another car, a person). Runs of
                        such points longer than max_obstacle are dropped too: a wall that is
                        not quite where the map has it, not an obstacle.
  3. corridor_mask    - of those, the points on the raceline ahead: within corridor_half_width
                        of the line, from the car's waypoint to trigger_dist + trigger_time x
                        speed along it.
  4. TRACK -> AVOID   - at least min_points of them in enter_scans scans in a row. The side to
                        pass on is picked for the nearest obstacle (a cluster of points, see
                        nearest_cluster) from the map: the outside if the raceline bends just
                        before it and the outside has room, else the side with more room to the
                        walls (track_widths).
     AVOID           - gap follow picks the clear arc closest to pure pursuit's steering
                        towards its goal point, on the chosen side of the nearest obstacle still
                        in front of the car. Once the car is beside it, the next obstacle (the
                        second cone of a chicane) gets its own side.
     AVOID -> TRACK   - fewer than min_points from exit_behind behind the car to the same
                        distance ahead, for exit_time, counting the obstacle points seen in the
                        last memory_time too (a box beside or behind the car is out of the
                        lidar's view). Pure pursuit then steers back onto the line. After
                        max_avoid_time, a clear narrow corridor (watch_half_width either side
                        of the line, up to watch_ahead) is enough.

A slower car (the other car; only with track_moving on, i.e. demo 3): the off-map points are
grouped into clusters (cluster_dist) and each cluster is followed from scan to scan; one that
moves faster than moving_speed is the other car. Its points are not remembered (no trail
behind it); instead they are predicted along its velocity for predict_time and treated as
obstacles too.
  TRACK -> FOLLOW    - the other car blocks the raceline ahead and the room beside it on the
                        passing side is under pass_room: pure pursuit keeps steering, the speed
                        holds follow_gap behind it (FOLLOW -> AVOID once there is room, ->
                        TRACK once it is gone from the corridor).
  TRACK -> AVOID     - with room: overtake, keeping moving_margin (not gap follow's
                        path_margin) from it, and back to TRACK only once it is
                        exit_behind_moving behind.
In every mode, a time-to-collision brake: speed 0 while the car's body would reach a scan
point along the arc it is steering in under ttc_brake s at the current speed (Driver.braking).

The side for a static obstacle is remembered by where it is on the raceline (side_memory): the
same cone is passed on the same side every time, also on the next lap, unless that side has
less than min_room. When the two sides are within close_call of each other, the side the car is
already on wins.

Stuck (the pose moved less than stuck_move in stuck_time, and something touches the car's body
or, in AVOID, gap follow finds no arc to drive), in TRACK or AVOID: switch to AVOID, stop for
reverse_pause, back up at reverse_speed for reverse_dist by the pose (at most reverse_time,
stopping early if something is behind the rear of the car), the nose turning towards the
passing side (straight if something is beside the car), then gap follow for at least
recover_hold; after two tries at the same obstacle, pass it on the other side. The pose, not the
odometry speed, says whether the car moves: jammed against a wall its wheels may still turn.

While avoiding, the speed is at most pure pursuit's (the speed profile x speed_scale, slowed by
low confidence), so avoiding is never faster than tracking.

If the pose is wrong, walls look like obstacles and the car switches to AVOID; gap follow
steers on the scan, so that is safe.
"""

import math

import numpy as np

from fwc_controller.pure_pursuit import path_curvature, steering_angle, to_vehicle_frame

TRACK, AVOID, FOLLOW = 0, 1, 2

DEFAULTS = {
    'wall_margin': 0.25,          # m: points this close to a map wall are the wall
    'corridor_half_width': 0.3,   # m: half width of the raceline corridor
    'trigger_dist': 1.8,          # m ahead along the raceline ...
    'trigger_time': 0.3,          # ... + this many seconds at the current speed
    'exit_behind': 0.5,           # m behind the car that must be clear too, to go back
    'exit_time': 0.3,             # s it must stay clear
    'memory_time': 1.5,           # s: obstacle points are kept this long after they were last
                                  # seen (a box beside or behind the car is out of the lidar's view)
    'new_obstacle': 0.4,          # m: the nearest obstacle ahead starting this far beyond the one
                                  # the side was chosen for is a new one: choose the side again
    'max_obstacle': 0.7,          # m: an off-map cluster longer than this is a wall that isn't
                                  # where the map has it, not an obstacle
    'track_moving': True,         # look for the other car (demo 3 only)
    'max_avoid_time': 4.0,        # s in AVOID, after which the narrow corridor is enough to exit:
    'watch_half_width': 0.2,      # m either side of the raceline ...
    'watch_ahead': 1.5,           # ... from exit_behind behind the car to this far ahead
    'curve_radius': 2.0,          # m: an obstacle within curve_before after a bend tighter
    'curve_before': 1.5,          # than this is passed on the outside if there is outside_room
    'engage_dist': 1.3,           # m along the raceline: while the line to the obstacle still
                                  # bends tighter than curve_radius and it is further than this,
                                  # pure pursuit keeps steering (at the AVOID speed)
    'outside_room': 0.25,         # m beside the obstacle to the walls grown by wall_margin
    'min_points': 8,
    'enter_scans': 2,
    'avoid_max_speed': 2.0,       # m/s: speed cap while avoiding
    'overtake_max_speed': 2.0,    # m/s: ... while the other car is in view (passing it slowly
                                  # keeps the two side by side for longer)
    # the other car
    'cluster_dist': 0.3,          # m: off-map points closer than this (beam to beam) are one object
    'moving_speed': 0.4,          # m/s: an object faster than this is the other car ...
    'moving_dist': 0.5,           # m: ... once it is this far from where it was first seen
    'predict_time': 0.75,         # s: its points are also placed where it will be this soon
    'pass_room': 0.4,             # m beside it on the passing side (to the grown walls) to overtake
    'moving_margin': 0.2,         # m kept from it while passing (each side of our car)
    'exit_behind_moving': 1.5,    # m behind us it has to be before going back to TRACK
    'room_scans': 10,             # scans in a row with / without room before AVOID <-> FOLLOW
    'follow_gap': 1.0,            # m kept behind it in FOLLOW ...
    'follow_gain': 1.0,           # ... speed = its speed + gain x (gap - follow_gap)
    'moving_sway': 0.15,          # m: its predicted points are also shifted this much to each side
    'ttc_brake': 0.35,            # s: brake when something straight ahead is closer than this
    # side choice
    'side_memory': 0.6,           # m along the raceline: the same obstacle, keep its side
    'close_call': 0.1,            # m: rooms closer than this - keep the side the car is on
    'min_room': 0.15,             # m beside the obstacle (to the grown walls) for a kept side
    'obstacle_margin': 0.12,      # m kept from a static obstacle while passing it (each side)
    'window_ahead': 0.3,          # m: obstacle points this far in front of the laser set the side
    'max_offset': 0.65,           # m: arcs ending further than this from the raceline are dropped
    # stuck recovery
    'stuck_time': 1.0,            # s without moving stuck_move (pose), touching something or with
    'stuck_move': 0.05,           # m  no arc to drive in AVOID
    'stuck_near': 0.1,            # m beside the car's body that counts as touching
    'reverse_pause': 0.2,         # s at speed 0 before backing up (ESC brake -> reverse)
    'reverse_speed': 0.4,         # m/s backwards
    'reverse_dist': 0.4,          # m backed up per try (pose)
    'reverse_time': 2.0,          # s at most per try
    'rear_clearance': 0.1,        # m: stop backing up when something is this close beside the rear
    'recover_hold': 1.0,          # s of gap follow after backing up before going back to TRACK
}


class WallMask:
    """Map walls, and cells within `margin` of them. occupied[row, col], row 0 at the map origin
    (ROS order); origin = x, y, yaw of cell (0, 0)."""

    def __init__(self, occupied, resolution, origin, margin):
        self.resolution = float(resolution)
        self.origin = np.asarray(origin, dtype=float)
        self.occupied = np.asarray(occupied, dtype=bool)
        k = int(math.ceil(margin / self.resolution))
        near = self.occupied
        for axis in (0, 1):                     # square dilation, one axis at a time
            grown = near.copy()
            for shift in range(1, k + 1):
                for s in (shift, -shift):
                    rolled = np.roll(near, s, axis=axis)
                    edge = [slice(None)] * 2
                    edge[axis] = slice(0, s) if s > 0 else slice(s, None)
                    rolled[tuple(edge)] = False     # no wrap-around
                    grown |= rolled
            near = grown
        self.near = near

    def cells(self, points):
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        dx, dy = points[:, 0] - self.origin[0], points[:, 1] - self.origin[1]
        col = np.floor((c * dx + s * dy) / self.resolution).astype(np.intp)
        row = np.floor((-s * dx + c * dy) / self.resolution).astype(np.intp)
        h, w = self.near.shape
        inside = (row >= 0) & (row < h) & (col >= 0) & (col < w)
        return row, col, inside

    def near_wall(self, points):
        """True for points near a wall or outside the map."""
        row, col, inside = self.cells(points)
        out = np.ones(len(row), dtype=bool)
        out[inside] = self.near[row[inside], col[inside]]
        return out

    def wall(self, points):
        """True for points on a wall or outside the map."""
        row, col, inside = self.cells(points)
        out = np.ones(len(row), dtype=bool)
        out[inside] = self.occupied[row[inside], col[inside]]
        return out


def occupied_from_grid(data, width, height, threshold=65):
    """Occupied cells of a nav_msgs/OccupancyGrid's data (row-major, -1 = unknown)."""
    return np.asarray(data).reshape(height, width) >= threshold


def path_normals(path):
    """Unit normals pointing to the left of the closed path's direction."""
    d = np.roll(path, -1, axis=0) - np.roll(path, 1, axis=0)
    d /= np.hypot(d[:, 0], d[:, 1])[:, None]
    return np.column_stack([-d[:, 1], d[:, 0]])


def track_widths(path, mask, max_width=3.0, behind=0.6, ahead=1.5):
    """Room (m) from each waypoint to the walls on its left and on its right: the distance to
    the first cell within wall_margin of a wall, the smallest from `behind` m before the
    waypoint to `ahead` m after it (the car stays on that side for a while after passing, and
    a row of pillars has gaps a single ray would slip through)."""
    normals = path_normals(path)
    steps = np.arange(1, int(max_width / mask.resolution) + 1) * mask.resolution
    spacing = float(np.mean(np.hypot(*np.diff(path, axis=0).T)))
    shifts = range(-int(round(ahead / spacing)), int(round(behind / spacing)) + 1)
    widths = []
    for sign in (1.0, -1.0):
        pts = path[:, None, :] + sign * steps[None, :, None] * normals[:, None, :]
        hit = mask.near_wall(pts.reshape(-1, 2)).reshape(len(path), len(steps))
        first = steps[np.where(hit.any(axis=1), hit.argmax(axis=1), len(steps) - 1)]
        # np.roll(first, i)[j] = first[j - i]: i < 0 looks ahead, i > 0 behind
        widths.append(np.min([np.roll(first, i) for i in shifts], axis=0))
    return widths[0], widths[1]


def scan_points(ranges, angle_min, inc, pose, max_range=10.0, min_range=0.05):
    """Map-frame points of the valid beams of a scan taken at `pose` (x, y, yaw of the laser)."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(r.size) * inc + pose[2]
    ok = np.isfinite(r) & (r > min_range) & (r < max_range)
    return np.column_stack([pose[0] + r[ok] * np.cos(a[ok]), pose[1] + r[ok] * np.sin(a[ok])])


def corridor_mask(points, path, index, s_from, s_to, half_width):
    """Which points lie within half_width of the closed path between arc lengths s_from and
    s_to (m, may be negative) from waypoint `index`. Also returns each point's waypoint."""
    n = len(path)
    if len(points) == 0:
        return np.zeros(0, dtype=bool), np.zeros(0, dtype=np.intp)
    spacing = float(np.mean(np.hypot(*np.diff(path, axis=0).T)))
    pad = half_width + spacing
    ks = np.arange(int(math.floor((s_from - pad) / spacing)),
                   int(math.ceil((s_to + pad) / spacing)) + 1)
    window = path[(index + ks) % n]
    d2 = ((points[:, None, :] - window[None, :, :]) ** 2).sum(axis=2)
    j = np.argmin(d2, axis=1)
    lateral = np.sqrt(d2[np.arange(len(points)), j])
    s = ks[j] * spacing
    inside = (lateral <= half_width) & (s >= s_from) & (s <= s_to)
    return inside, (index + ks[j]) % n


def laser_points(ranges, angle_min, inc):
    """(x, y) of the valid beams in the laser frame (x forward)."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(r.size) * inc
    ok = np.isfinite(r) & (r > 0.02)
    return r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])


def rear_blocked(g, x, y, dist, clearance):
    """Something in the way of backing up straight (g = gap follow params, x / y = laser-frame
    points): behind the car's rear, within dist still to go + clearance, and within clearance
    of the car's width. (The lidar sees +-135 degrees, so not straight behind; that is where
    the car just came from.)"""
    rear = g['rear_offset'] + 0.08
    back = rear + dist + clearance
    return bool(np.any((x < -rear) & (x > -back) & (np.abs(y) < g['car_width'] / 2.0 + clearance)))


def beside_body(g, x, y):
    """Something right beside the car's body (backing up with the wheels turned would swing
    the body into it)."""
    return bool(np.any((x <= 0.1) & (x >= -(g['rear_offset'] + 0.08))
                       & (np.abs(y) < g['car_width'] / 2.0 + 0.1)))


def near_body(g, x, y, near):
    """Something within `near` of the car's body (a capsule around its centre line, from the
    rear to just ahead of the laser)."""
    cx = np.clip(x, -(g['rear_offset'] + 0.08), 0.1)
    return bool(np.any(np.hypot(x - cx, y) < g['car_width'] / 2.0 + near))


class Driver:
    """The TRACK / AVOID mode switch. Parameters: DEFAULTS."""

    def __init__(self, path, wall_mask, gap, **params):
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise ValueError('unknown avoid parameters: ' + ', '.join(sorted(unknown)))
        self.p = dict(DEFAULTS, **params)
        self.path = path
        self.normals = path_normals(path)
        self.spacing = float(np.mean(np.hypot(*np.diff(path, axis=0).T)))
        self.mask = wall_mask
        self.left_width, self.right_width = track_widths(path, wall_mask)
        self.curvature = path_curvature(path)
        self.gap = gap
        self.mode = TRACK
        self.side = 1                 # +1 / -1: pass the obstacle on the raceline's left / right
        self.side_wp = 0              # waypoint of the obstacle the side was chosen for
        self.streak = 0
        self.clear_since = None
        self.switches = 0
        self.memory = {}              # 2 cm cell -> (x, y, time last seen)
        self.tracks = []              # objects seen last scan: centroid, velocity, age
        self.last_t = None
        self.moving = np.zeros((0, 2))    # the other car's points now
        self.predicted = np.zeros((0, 2))  # ... and where they will be
        self.moving_velocity = np.zeros(2)
        self.braking = False
        self.follow_speed = None
        self.room_streak = 0              # scans in a row with (> 0) or without (< 0) room
        self.decisions = []               # [waypoint, side, tries] per static obstacle passed
        self.stuck_since = None
        self.reversing = None             # {'start', 't', 'dist'} while backing up
        self.recoveries = 0
        self.static_near = np.zeros((0, 2))
        self.trail = []                   # (t, x, y) of the last stuck_time + 0.5 s
        self.travelled = 0.0              # m driven (stuck only counts once the car has moved)
        self.touching = False             # something within stuck_near of the car's body
        self.avoid_since = None
        self.hold_until = -math.inf       # no exit from AVOID before (after backing up)
        self.reason = ''                  # why the mode last changed (logged by the node)

    def obstacles(self, ranges, angle_min, inc, pose):
        """Off-map points of the scan, without clusters longer than max_obstacle."""
        points = scan_points(ranges, angle_min, inc, pose)
        points = points[~self.mask.near_wall(points)]
        if len(points) == 0:
            return points
        cuts = np.flatnonzero(np.hypot(*np.diff(points, axis=0).T) > self.p['cluster_dist']) + 1
        keep = [g for g in np.split(points, cuts)
                if np.hypot(*(g.max(axis=0) - g.min(axis=0))) <= self.p['max_obstacle']]
        return np.vstack(keep) if keep else np.zeros((0, 2))

    def nearest_cluster(self, points, waypoints, index):
        """The obstacle nearest ahead along the raceline: the point first along it and every
        point linked to it in steps shorter than cluster_dist (a second cone further on is
        another obstacle)."""
        if len(points) == 0:
            return points, waypoints
        n = len(self.path)
        along = (waypoints - index) % n
        along = np.where(along > n // 2, along - n, along)
        member = np.zeros(len(points), dtype=bool)
        member[int(np.argmin(along))] = True
        frontier = member.copy()
        while frontier.any():
            rest = np.flatnonzero(~member)
            if len(rest) == 0:
                break
            d = np.hypot(points[rest, None, 0] - points[None, frontier, 0],
                         points[rest, None, 1] - points[None, frontier, 1]).min(axis=1)
            new = rest[d < self.p['cluster_dist']]
            frontier = np.zeros(len(points), dtype=bool)
            frontier[new] = True
            member[new] = True
        return points[member], waypoints[member]

    def first_waypoint(self, waypoints, index):
        n = len(self.path)
        return int(waypoints[np.argmin((waypoints - index) % n)])

    def switch(self, mode, t, reason):
        self.mode, self.reason = mode, reason
        self.switches += 1
        if mode == AVOID:
            self.avoid_since, self.clear_since = t, None
        if mode == TRACK:
            self.streak, self.stuck_since = 0, None

    def remember(self, t, points):
        """Add the points seen now, forget the ones not seen for memory_time; return all."""
        for x, y in points:     # 2 cm cells: a 0.3 m box face still gives 15 of them
            self.memory[(int(math.floor(x / 0.02)), int(math.floor(y / 0.02)))] = (x, y, t)
        old = t - self.p['memory_time']
        self.memory = {k: v for k, v in self.memory.items() if v[2] >= old}
        if not self.memory:
            return np.zeros((0, 2))
        return np.array([v[:2] for v in self.memory.values()])

    def split_moving(self, t, points):
        """(static points, moving points, velocity of the moving ones) from this scan's off-map
        points, which are in beam order: an object = a run of points closer than cluster_dist
        to the previous one; each is matched to the nearest object of the last scan (within
        0.5 m) and its velocity smoothed over scans. Moving = faster than moving_speed for
        8 scans in a row AND more than moving_dist from where it was first seen: the centroid of
        a cone the car drives past wanders (its visible face changes) but doesn't travel."""
        p = self.p
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        if len(points) == 0:
            self.tracks = []
            return points, np.zeros((0, 2)), np.zeros(2)
        cuts = np.flatnonzero(np.hypot(*np.diff(points, axis=0).T) > p['cluster_dist']) + 1
        groups = np.split(points, cuts)
        tracks, static, moving, velocity = [], [], [], np.zeros(2)
        for g in groups:
            c = g.mean(axis=0)
            v, age, origin, fast = np.zeros(2), 0, c, 0
            if self.tracks and dt > 0.0:
                prev = min(self.tracks, key=lambda tr: np.hypot(*(tr[0] - c)))
                if np.hypot(*(prev[0] - c)) < 0.5:
                    v = 0.8 * prev[1] + 0.2 * (c - prev[0]) / dt
                    age, origin = prev[2] + 1, prev[3]
                    fast = prev[4] + 1 if np.hypot(*v) > p['moving_speed'] else 0
            tracks.append((c, v, age, origin, fast))
            if (age >= 8 and fast >= 8 and np.hypot(*(c - origin)) > p['moving_dist']
                    and len(g) >= 5):
                moving.append(g)
                velocity = v
            else:
                static.append(g)
        self.tracks = tracks
        static = np.vstack(static) if static else np.zeros((0, 2))
        moving = np.vstack(moving) if moving else np.zeros((0, 2))
        return static, moving, velocity

    def ttc(self, ranges, angle_min, inc, speed, steering):
        """Time (s) until the car's body reaches a scan point along the arc it is steering now,
        at the current speed (the emergency-brake lab's time to collision, along the arc so a
        wall straight ahead in a corner doesn't count)."""
        if speed < 0.1:
            return math.inf
        return self.gap.clear_along(ranges, angle_min, inc, steering) / speed

    def room_on_side(self, points, waypoints, side):
        """Room (m, to the grown walls) beside the points on the given side of the raceline."""
        lateral = np.einsum('ij,ij->i', points - self.path[waypoints], self.normals[waypoints])
        if side > 0:
            return float(np.min(self.left_width[waypoints] - lateral))
        return float(np.min(self.right_width[waypoints] + lateral))

    def choose_side(self, points, waypoints, index, prefer=0):
        """(+1 to pass on the raceline's left or -1 on its right, the obstacle's first waypoint
        after `index`): the side of the obstacle points with more room to the walls; `prefer`
        (+1 / -1, 0 = none) wins when the two are within close_call."""
        lateral = np.einsum('ij,ij->i', points - self.path[waypoints], self.normals[waypoints])
        left = np.min(self.left_width[waypoints] - lateral)
        right = np.min(self.right_width[waypoints] + lateral)
        n = len(self.path)
        first = int(waypoints[np.argmin((waypoints - index) % n)])
        # right after a bend, the inside needs a tighter turn than the car can make while it
        # is still turning: take the outside if it has room
        bend = self.curvature[(first - np.arange(int(self.p['curve_before'] / self.spacing)))
                              % n].mean()
        if abs(bend) > 1.0 / self.p['curve_radius']:
            outside = -1 if bend > 0 else 1          # left bend: the outside is the right
            if (right if outside < 0 else left) >= self.p['outside_room']:
                return outside, first
        if prefer and abs(left - right) < self.p['close_call']:
            return prefer, first
        return (1 if left >= right else -1), first

    def decision_for(self, wp):
        """The remembered [waypoint, side, tries] of a static obstacle near waypoint wp."""
        n, near = len(self.path), self.p['side_memory'] / self.spacing
        for d in self.decisions:
            if min((d[0] - wp) % n, (wp - d[0]) % n) <= near:
                return d
        return None

    def decide_side(self, points, waypoints, index, pose):
        """choose_side for a static obstacle, kept per obstacle (see the module docstring)."""
        offset = float(np.dot(np.asarray(pose[:2]) - self.path[index], self.normals[index]))
        prefer = (1 if offset > 0 else -1) if abs(offset) > 0.05 else 0
        side, first = self.choose_side(points, waypoints, index, prefer)
        d = self.decision_for(first)
        if d is None:
            self.decisions.append([first, side, 0])
            return side, first
        if self.room_on_side(points, waypoints, d[1]) >= self.p['min_room']:
            return d[1], first
        d[1], d[2] = side, 0
        return side, first

    def laser_points(self, ranges, angle_min, inc):
        return laser_points(ranges, angle_min, inc)

    def rear_blocked(self, ranges, angle_min, inc):
        """See rear_blocked (module)."""
        x, y = laser_points(ranges, angle_min, inc)
        return rear_blocked(self.gap.p, x, y, self.p['reverse_dist'], self.p['rear_clearance'])

    def reverse_steering(self, ranges, angle_min, inc):
        """Straight back if something is right beside the car (turning would swing the body
        into it), else turning the nose towards the passing side."""
        x, y = laser_points(ranges, angle_min, inc)
        g = self.gap.p
        return 0.0 if beside_body(g, x, y) else -self.side * 0.5 * g['max_steering']

    def near_body(self, ranges, angle_min, inc):
        """See near_body (module)."""
        x, y = laser_points(ranges, angle_min, inc)
        return near_body(self.gap.p, x, y, self.p['stuck_near'])

    def track(self, t, pose):
        """Keep the pose trail for the stuck check."""
        if self.trail:
            self.travelled += float(np.hypot(pose[0] - self.trail[-1][1],
                                             pose[1] - self.trail[-1][2]))
        self.trail.append((t, pose[0], pose[1]))
        old = t - self.p['stuck_time'] - 0.5
        while self.trail and self.trail[0][0] < old:
            self.trail.pop(0)

    def stuck(self, t, pose, command):
        """Not moved stuck_move in stuck_time (pose, so a jammed car with its wheels turning
        counts too) while touching something, or in AVOID with no arc to drive. Only once the
        car has driven (standing at the start, or with the deadman released in the open, is
        not stuck)."""
        p = self.p
        start = t - p['stuck_time']
        if self.travelled < 0.3 or not self.trail or self.trail[0][0] > start:
            return False
        recent = np.array([e[1:] for e in self.trail if e[0] >= start])
        if np.hypot(*(recent - np.asarray(pose[:2])).T).max() >= p['stuck_move']:
            return False
        return self.touching or (self.mode == AVOID and command[1] <= 0.05)

    def recover(self, t, pose, command, ranges, angle_min, inc):
        """Back up when stuck (see the module docstring); else `command`."""
        p = self.p
        steer = self.reverse_steering(ranges, angle_min, inc)
        if self.reversing is not None:
            r = self.reversing
            if t - r['start'] < p['reverse_pause']:
                return steer, 0.0
            backed = float(np.hypot(pose[0] - r['x'], pose[1] - r['y']))
            limit = p['reverse_pause'] + p['reverse_time']
            if (backed < p['reverse_dist'] and t - r['start'] < limit
                    and not self.rear_blocked(ranges, angle_min, inc)):
                return steer, -p['reverse_speed']
            self.reversing, self.stuck_since = None, None
            self.trail = []
            self.hold_until = t + p['recover_hold']
            self.gap.reset(0.0)
            d = self.decision_for(self.side_wp)
            if d is not None:
                d[2] += 1
                if d[2] >= 2:                 # two tries on this side: the other side
                    d[1], d[2] = -d[1], 0
                    self.side = d[1]
            return command
        if self.stuck(t, pose, command):
            self.reversing = {'start': t, 'x': pose[0], 'y': pose[1]}
            self.recoveries += 1
            self.reason = 'stuck: backing up'
            return steer, 0.0
        return command

    def step(self, t, pose, index, speed, ranges, angle_min, inc, steering=0.0, goal=None,
             cap=None, car_beams=None):
        """One scan. pose = laser pose (x, y, yaw), index = pure pursuit's current waypoint,
        speed = current speed, steering = the last steering command, goal = pure pursuit's
        goal point (map frame), cap = pure pursuit's speed command (the AVOID speed limit),
        car_beams = beam indices of the other car, tracked by overtake.Overtaker (demo 3,
        layered.Layered): left out of the obstacle search and the time-to-collision brake, so
        only the overtaker reacts to it. Gap follow still sees them while avoiding.

        Returns (mode, command, obstacle points): command = None in TRACK, (steering, speed)
        in AVOID, (None, speed) in FOLLOW (pure pursuit steers, at most this speed). Sets
        self.braking (time-to-collision brake, every mode).
        """
        p = self.p
        n = len(self.path)
        seen = ranges
        if car_beams is not None and len(car_beams):
            seen = np.array(ranges, dtype=float)
            seen[np.asarray(car_beams, dtype=int)] = np.inf
        obs = self.obstacles(seen, angle_min, inc, pose)
        if p['track_moving']:
            static, moving, velocity = self.split_moving(t, obs)
        else:
            static, moving, velocity = obs, np.zeros((0, 2)), np.zeros(2)
        self.moving, self.moving_velocity = moving, velocity
        steps = np.arange(1, 4) * p['predict_time'] / 3.0
        self.predicted = (np.vstack([moving + k * velocity for k in steps])
                          if len(moving) else np.zeros((0, 2)))
        v_norm = float(np.hypot(*velocity))
        if len(self.predicted) and v_norm > 1e-3 and p['moving_sway'] > 0.0:
            side = np.array([-velocity[1], velocity[0]]) / v_norm * p['moving_sway']
            self.predicted = np.vstack([self.predicted, self.predicted + side,
                                        self.predicted - side])
        dynamic = np.vstack([moving, self.predicted])
        known = self.remember(t, static)
        # remembered static obstacle points near the car: kept obstacle_margin away in AVOID
        self.static_near = (known[np.hypot(*(known - np.asarray(pose[:2])).T) < 2.0]
                            if len(known) else np.zeros((0, 2)))
        self.braking = self.ttc(seen, angle_min, inc, speed, steering) < p['ttc_brake']
        self.touching = self.near_body(ranges, angle_min, inc)
        self.track(t, pose)
        ahead = p['trigger_dist'] + p['trigger_time'] * abs(speed)
        half = p['corridor_half_width']
        s_here = index * self.spacing

        # the other car on the raceline ahead: can we pass it here?
        car_in, car_wp = corridor_mask(moving, self.path, index, 0.0, ahead + 1.0, half)
        car_ahead = car_in.sum() >= p['min_points']
        passable = False
        if car_ahead:
            side, _ = self.choose_side(moving[car_in], car_wp[car_in], index)
            passable = self.room_on_side(moving[car_in], car_wp[car_in], side) >= p['pass_room']
            gap = float(((car_wp[car_in] - index) % n).min() * self.spacing)
        # FOLLOW <-> AVOID only after the room has been there (or not) for room_scans in a row
        self.room_streak = (max(self.room_streak, 0) + 1 if passable
                            else min(self.room_streak, 0) - 1)
        room_now = self.room_streak >= p['room_scans']
        no_room_now = self.room_streak <= -p['room_scans']

        if self.mode == TRACK:
            inside, wp = corridor_mask(np.vstack([static, moving]), self.path, index, 0.0,
                                       ahead, half)
            self.streak = self.streak + 1 if inside.sum() >= p['min_points'] else 0
            if self.reversing is None and self.stuck(t, pose, (None, 1.0)):
                # pinned against something while tracking (e.g. the brake holds it at a wall)
                self.switch(AVOID, t, 'stuck in TRACK at s=%.1f' % s_here)
                self.gap.reset(steering)
            elif self.streak >= p['enter_scans']:
                self.clear_since = None
                if car_ahead and not passable:
                    self.switch(FOLLOW, t, 'car ahead at %.1f m, no room to pass' % gap)
                else:
                    pts, wps = self.nearest_cluster(np.vstack([static, moving])[inside],
                                                    wp[inside], index)
                    if car_ahead:
                        self.side, self.side_wp = self.choose_side(pts, wps, index)
                    else:
                        self.side, self.side_wp = self.decide_side(pts, wps, index, pose)
                    size = float(np.hypot(*(pts.max(axis=0) - pts.min(axis=0))))
                    self.switch(AVOID, t, '%s: %d pts, %.2f m across, at s=%.1f (car s=%.1f), '
                                'pass on the %s' % ('the other car' if car_ahead else 'obstacle',
                                                    inside.sum(), size,
                                                    self.first_waypoint(wps, index)
                                                    * self.spacing, s_here,
                                                    'left' if self.side > 0 else 'right'))
                    self.gap.reset(steering)
        elif self.mode == FOLLOW:
            if car_ahead and room_now:
                self.side, self.side_wp = self.choose_side(moving[car_in], car_wp[car_in],
                                                           index)
                self.switch(AVOID, t, 'room to pass the other car')
                self.gap.reset(steering)
            elif not car_ahead:
                self.clear_since = t if self.clear_since is None else self.clear_since
                if t - self.clear_since >= p['exit_time']:
                    self.switch(TRACK, t, 'the other car is gone')
            else:
                self.clear_since = None
        else:
            # AVOID: back to TRACK once the corridor is clear, from exit_behind behind us for
            # what stands still and from exit_behind_moving for the other car
            still, _ = corridor_mask(known, self.path, index, -p['exit_behind'], ahead, half)
            other, _ = corridor_mask(dynamic, self.path, index, -p['exit_behind_moving'], ahead,
                                     half)
            if still.sum() + other.sum() >= p['min_points']:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = t
            free = self.reversing is None and t >= self.hold_until
            if free and self.clear_since is not None and t - self.clear_since >= p['exit_time']:
                self.switch(TRACK, t, 'corridor clear at s=%.1f' % s_here)
            elif free and self.avoid_since is not None and \
                    t - self.avoid_since >= p['max_avoid_time'] and \
                    self.narrow_clear(index, np.vstack([obs, known]), dynamic):
                self.switch(TRACK, t, 'watchdog: %.0f s in AVOID, the line is clear at s=%.1f'
                            % (t - self.avoid_since, s_here))
            elif car_ahead and no_room_now and gap > 0.5:
                # not alongside it yet and no room any more (e.g. a narrow part): wait behind
                self.switch(FOLLOW, t, 'no room to pass the other car any more')

        self.follow_speed = None
        if self.mode == TRACK:
            return TRACK, None, obs
        if self.mode == FOLLOW:
            if car_ahead:
                tangent = self.path[(car_wp[car_in][0] + 1) % n] - self.path[car_wp[car_in][0]]
                tangent = tangent / max(np.hypot(*tangent), 1e-9)
                along = float(max(velocity @ tangent, 0.0))
                self.follow_speed = max(0.0, along + p['follow_gain'] * (gap - p['follow_gap']))
            else:
                self.follow_speed = abs(speed)
            return FOLLOW, (None, self.follow_speed), obs
        # the passing side is set by the nearest obstacle still in front of the car; once the
        # car is beside it, the next one (e.g. the second cone of a chicane) gets its own side
        everything = np.vstack([known, dynamic])
        inside, wps = corridor_mask(everything, self.path, index, -p['exit_behind'], ahead, half)
        blocking, bwp = everything[inside], wps[inside]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        front = (c * (blocking[:, 0] - pose[0]) + s * (blocking[:, 1] - pose[1])
                 > p['window_ahead'])
        target, twp = self.nearest_cluster(blocking[front], bwp[front], index)
        # (not while the other car is in view: its points move ahead every scan, so it would
        # look like a new obstacle again and again; its side stays as chosen for the pass)
        if len(target) and not len(self.moving):
            first = self.first_waypoint(twp, index)
            if (p['new_obstacle'] / self.spacing < (first - self.side_wp) % n < n / 2):
                self.side, self.side_wp = self.decide_side(target, twp, index, pose)
                self.reason = 'next obstacle at s=%.1f, pass on the %s' % (
                    first * self.spacing, 'left' if self.side > 0 else 'right')
        command = self.avoid_command(pose, speed, ranges, angle_min, inc, target, goal, dynamic)
        if len(target) and goal is not None and self.around_bend(index, target, twp):
            # the obstacle is round a bend: gap follow's side window and straight-line checks
            # would cut the bend wide (s 8.5-9.2 on the class track: it drifted onto the outside
            # wall); hold the line with pure pursuit until it is close
            command = (self.pursuit_steering(pose, goal), command[1])
        if cap is not None:
            command = (command[0], min(command[1], max(float(cap), 0.0)))
        return AVOID, self.recover(t, pose, command, ranges, angle_min, inc), obs

    def around_bend(self, index, target, twp):
        """The nearest obstacle ahead is further than engage_dist along the raceline and the line
        up to it bends tighter than curve_radius on average."""
        n = len(self.path)
        first = self.first_waypoint(twp, index)
        along = (first - index) % n
        if along > n // 2 or along * self.spacing <= self.p['engage_dist']:
            return False
        bend = float(np.abs(self.curvature[(index + np.arange(along)) % n]).mean())
        return bend > 1.0 / self.p['curve_radius']

    def pursuit_steering(self, pose, goal):
        """Pure pursuit's own steering towards its goal point (pure_pursuit.steering_angle, from
        the laser pose, as in TRACK)."""
        g = self.gap.p
        local_x, local_y = to_vehicle_frame(goal, pose[0], pose[1], pose[2])
        return float(steering_angle(local_x, local_y, g['wheelbase'], g['max_steering']))

    def narrow_clear(self, index, still, dynamic):
        """Nothing on the raceline itself (watch_half_width) from exit_behind behind the car to
        watch_ahead ahead, nor the other car from exit_behind_moving behind."""
        p = self.p
        a, _ = corridor_mask(still, self.path, index, -p['exit_behind'], p['watch_ahead'],
                             p['watch_half_width'])
        b, _ = corridor_mask(dynamic, self.path, index, -p['exit_behind_moving'],
                             p['watch_ahead'], p['watch_half_width'])
        return a.sum() + b.sum() < p['min_points']

    def near_line(self, pose):
        """Which of gap follow's arcs end within max_offset of the raceline (an obstacle on
        the line needs ~0.4-0.5 m; further out the car only finds walls)."""
        ends = self.gap.arcs[1][:, len(self.gap.s) - 1, :]          # laser frame
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pts = np.column_stack([pose[0] + c * ends[:, 0] - s * ends[:, 1],
                               pose[1] + s * ends[:, 0] + c * ends[:, 1]])
        n = len(self.path)
        index = int(np.argmin(np.hypot(*(self.path - np.asarray(pose[:2])).T)))
        window = self.path[(index + np.arange(-10, 60)) % n]
        d = np.sqrt(((pts[:, None, :] - window[None, :, :]) ** 2).sum(axis=2)).min(axis=1)
        return d <= self.p['max_offset']

    def avoid_command(self, pose, speed, ranges, angle_min, inc, blocking, goal,
                      dynamic=np.zeros((0, 2))):
        """Gap follow, aimed at the goal point, on the chosen side of the blocking points; the
        other car's predicted points count as obstacles, with moving_margin around them."""
        def laser_angle(x, y):
            a = np.arctan2(y - pose[1], x - pose[0]) - pose[2]
            return np.arctan2(np.sin(a), np.cos(a))

        target = None
        if goal is not None:
            # pure pursuit's steering towards the goal, from the rear axle
            g = self.gap.p
            dx, dy = goal[0] - pose[0], goal[1] - pose[1]
            c, s = math.cos(pose[2]), math.sin(pose[2])
            gx, gy = c * dx + s * dy + g['rear_offset'], -s * dx + c * dy
            target = math.atan(2.0 * g['wheelbase'] * gy / max(gx * gx + gy * gy, 1e-6))
        allowed = pinch = None
        if len(blocking):
            angles = laser_angle(blocking[:, 0], blocking[:, 1])
            # only what is still in front of the car sets the passing side's window: alongside
            # it, a window from points at ~90 degrees would force a hard turn away (the
            # obstacle margin keeps the car clear there)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            forward = c * (blocking[:, 0] - pose[0]) + s * (blocking[:, 1] - pose[1])
            ahead = forward > self.p['window_ahead']
            if ahead.any():
                front, pts = angles[ahead], blocking[ahead]
                # the obstacle's edge on the passing side (the raceline's left is the car's
                # left while it drives along the line): pass it at its own distance
                edge = int(np.argmax(front)) if self.side > 0 else int(np.argmin(front))
                allowed = ((front[edge], math.pi) if self.side > 0
                           else (-math.pi, front[edge]))
                pinch = float(np.hypot(pts[edge, 0] - pose[0], pts[edge, 1] - pose[1]))
        extra, margin = None, None
        if len(dynamic):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            d = dynamic - np.asarray(pose[:2])
            extra = np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]])
            margin = self.p['moving_margin']
        obstacles = None
        if len(self.static_near):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            d = self.static_near - np.asarray(pose[:2])
            obstacles = np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]])
        steer, command = self.gap.step(ranges, angle_min, inc, speed, target, allowed, pinch,
                                       extra, margin, obstacles, self.p['obstacle_margin'],
                                       self.near_line(pose))
        cap = self.p['overtake_max_speed'] if len(self.moving) else self.p['avoid_max_speed']
        return steer, min(command, cap)


def split_params(params):
    """(Driver params, GapFollow params) out of the controller's parameters: the avoid keys by
    their own names, the gap follow keys with a gap_ prefix."""
    from fwc_controller import gap_follow
    avoid = {k: v for k, v in params.items() if k in DEFAULTS}
    gap = {k[4:]: v for k, v in params.items()
           if k.startswith('gap_') and k[4:] in gap_follow.DEFAULTS}
    return avoid, gap
