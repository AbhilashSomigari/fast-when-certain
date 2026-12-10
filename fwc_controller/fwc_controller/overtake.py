"""
Overtaking the other car (demo 3), kept free of ROS so it can be tested.

Pure pursuit drives everything here; what changes is which line it follows and how fast:
  TRACK  - the raceline at the profile speed.
  FOLLOW - slowed to keep a gap behind the other car (gap_min + gap_time x its speed; gap_side
           once we are clear of its line), on the lane with more room ahead (follow_side), so a
           pass only has to speed up (moving over takes ~2.5 m by itself).
  PASS   - a passing lane beside the raceline (left or right), at the lane's profile speed.
The followed line moves out to a lane, and back, by lane_offset per lane_change_dist driven
(at least lane_change_time long: fast, a flatter move that doesn't overshoot the lane): never a
sideways step (Overtaker.step, Overtaker.target). A lane's own (faster) speeds only count
where the followed line has reached it; while it moves out, or back in, the speed is also kept
under the raceline's (coming in mid-bend at the outside lane's speed runs the car wide).
Out on one side of the raceline (follow_switch_d or more), FOLLOW waits on that side and a
pass only starts on that side: a change of side would sweep the car across the track at speed.

Stuck (the pose moved less than stuck_move in stuck_time after the car has driven, with
something within stuck_near of its body - pinned on a wall): stop for reverse_pause, back up at
reverse_speed for reverse_dist by the pose (at most reverse_time, stopping early if something
is behind the rear), straight if something is right beside the car, else turning the nose
towards the raceline; then at most recover_speed for recover_hold. While backing up, `reverse`
is the (steering, speed) to drive; the same stuck_* / reverse_* / recover_hold settings as
avoid.py.

Lanes (built once): the raceline shifted sideways by d(s) = up to lane_offset, less where the
walls (grown by wall_margin, avoid.track_widths) leave less room (lane_wall more), on the inside
of a bend no tighter than lane_min_radius, smoothed along the line. They keep the raceline's
waypoint numbering and drive their own speed profile (lane_own_speed): round a bend the
outside lane is gentler, so faster, than the raceline.

The other car, in raceline coordinates (s along the line, d to its left): on every scan the
points that aren't on a map wall are cut into objects (beam order, cluster_dist). An object
whose middle is within acquire_half_width of the raceline, from opp_behind behind us to
opp_ahead ahead, no bigger than acquire_max_size, is taken as the other car once it has been
seen confirm_scans in a row; after that it is followed (wider, up to
track_half_width, so it is still seen beside us). Its rear (or front, when it is behind us) is
measured relative to our laser (smoothed, alpha); its speed is the least-squares slope of its
place along the line over speed_window (until then it counts as standing still). A still
object (a cone, a foot) is just an object with speed ~0. Out of view (beside / behind the
lidar's 270 deg) it is predicted at its last speed for lost_time.

Every scan, a few options are simulated forward (horizon, sim_dt): our speed follows the
line's profile with accel / decel limits; our d follows the moving-out line with a lag of
track_dist (pure pursuit's lookahead); along the raceline we progress at v / (1 - curvature x
d) (the outside of a bend is the long way round); the other car keeps its speed and its d,
widened by opp_sway when it moves. An option collides when the two bodies overlap along s
(+ margin_s) while their sideways gap is under margin_d:
  raceline - TRACK when it doesn't collide (exit_scans in a row to leave FOLLOW).
  lane L/R - a pass: it must not collide, must get our rear merge_gap past its front within
             the horizon, and then, merged back onto the raceline at the raceline's speeds, must
             not collide for merge_horizon (we must not be caught in the next bend: it never
             brakes for us). It has to hold for decide_scans in a row, with its speed known and
             it ahead of us, before PASS starts. This check is stricter (start_slack,
             start_extra_speed) than the one that keeps a pass going.
In PASS the lane is kept while it doesn't collide. Once our rear is past its front: back to
TRACK as soon as the raceline option is clear, else stay in the lane at full speed (never brake
with it behind us: it doesn't brake for us). If the pass stops working before we are
alongside -> FOLLOW (back behind it; no new try for retry_time). Alongside and the lane starts
colliding -> drop back in the lane (its speed - drop_speed) if that is clear, else brake.

Brakes, in every mode: time to collision with the other car on our line (gap / closing speed)
under ttc_brake, or the steering arc running into anything else (walls) in under ttc_brake
(gap_follow.clear_along on the scan with the other car's beams taken out).

On the class track (re-mapped 2026-12-09: 1.55-3 m wide, lap 19.5 m) the lanes leave room for
two cars side by side on the left along both straights (s 2.5-5.0 and 9.1-14.8) and on the
right from the end loop's outside onto the first straight (s 15.5 -> 3.1, across the start)
and round the first loop (s 5.7-7.6); there is no inside lane through either loop. Round the
loops the outside lane, on its own speed profile, is faster than the raceline.

Demo 3 runs this with avoid.Driver on top (layered.Layered, hand_off): an object that stands
still is left to gap follow.
"""

import math

import numpy as np

from fwc_controller import avoid
from fwc_controller import pure_pursuit as pp

TRACK, FOLLOW, PASS = avoid.TRACK, avoid.FOLLOW, 3

DEFAULTS = {
    'wall_margin': 0.25,          # m: points this close to a map wall are the wall
    'lane_offset': 0.55,          # m: passing lanes this far either side of the raceline ...
    'lane_wall': 0.05,            # m: ... at most up to this close to the grown walls
    'lane_min_radius': 1.0,       # m: an inside lane's radius in a bend (the car turns ~0.74 m)
    'lane_smooth': 0.5,           # m along the line over which the lane's offset is smoothed
    'lane_own_speed': True,       # lanes drive their own profile (the outside of a bend is
                                  # gentler, so faster); False = never faster than the raceline
    'cluster_dist': 0.3,          # m between neighbouring points of one object
    'max_size': 1.0,              # m: bigger off-map objects are misplaced walls
    'min_points': 5,              # points for an object
    'acquire_half_width': 0.3,    # m: a new object must be this close to the raceline ...
    'track_half_width': 0.9,      # m: ... and is followed this far out
    'opp_ahead': 4.0,             # m ahead along the line it is looked for (further out, pieces
                                  # of wall not quite where the map has them look like objects)
    'acquire_max_size': 0.7,      # m: a new object no bigger than this (a car from behind)
    'confirm_scans': 3,           # scans in a row it must be seen before anything reacts to it
    'opp_behind': 1.5,            # m behind (beside us)
    'match_dist': 0.8,            # m from its predicted place to still be the same object
    'lost_time': 1.5,             # s it is predicted for once out of view
    'opp_length': 0.55,           # m: the other car's length (only part of it is seen)
    'opp_width': 0.3,             # m
    'alpha': 0.5,                 # share of a new measurement in its distance
    'speed_window': 0.6,          # s: its speed = slope of its place along the line over this
    'car_front': 0.15,            # m from our laser to our front ...
    'car_back': 0.35,             # ... and to our rear
    'car_width': 0.31,            # m
    'follow_gain': 1.0,           # FOLLOW speed = its speed + gain x (gap - wanted gap)
    'gap_min': 0.4,               # m: wanted gap = gap_min + gap_time x its speed
    'gap_time': 0.3,              # s
    'gap_side': 0.3,              # m: the gap in FOLLOW while we are clear of it sideways
    'horizon': 4.0,               # s simulated for a pass
    'follow_look': 5.0,           # m ahead: FOLLOW waits on the lane with more room there
    'merge_horizon': 2.0,         # s simulated after merging back
    'sim_dt': 0.05,               # s
    'accel': 3.0,                 # m/s^2 we speed up at (simulation)
    'decel': 4.0,                 # m/s^2 we brake at (simulation)
    'lane_change_dist': 1.5,      # m driven while the followed line moves out to a lane ...
    'lane_change_time': 0.8,      # s: ... at least this long (fast: a longer, flatter move)
    'track_dist': 1.0,            # m: the car follows a moved line with this lag (lookahead)
    'retry_time': 1.0,            # s after giving up a pass before trying again
    'exit_scans': 8,              # scans in a row the raceline must be clear to leave FOLLOW
    'margin_s': 0.3,              # m kept along the line when side by side
    'margin_d': 0.05,             # m kept sideways between the two bodies (on top of opp_sway)
    'opp_sway': 0.05,             # m it may drift sideways (when moving)
    'merge_gap': 0.2,             # m between its front and our rear for a pass to count as done
    'decide_scans': 3,            # scans in a row a pass must work before it starts
    'drop_speed': 0.5,            # m/s under its speed to drop back alongside it
    'start_slack': 0.3,           # starting a pass: we move over and speed up this much slower
    'start_extra_speed': 0.1,     # m/s ... and it drives this much faster than measured
    'ttc_brake': 0.35,            # s: time-to-collision brake
    'follow_switch_d': 0.15,      # m: FOLLOW changes side only with us this close to the line
    'follow_cross_speed': 1.5,    # m/s: ... or this slow, if its side has no room for a pass
    'pass_room_length': 1.5,      # m of lane with room past the car that count as room
    'follow_hysteresis': 0.02,    # m of room the other lane must be better by to change to it
    'recover_speed': 1.0,         # m/s at most for recover_hold after backing up
    # hand-off to gap follow (only with hand_off on: demo 3, layered.Layered)
    'static_speed': 0.3,          # m/s: an object ahead, never seen this fast once its speed is
                                  # known, is not the car (a cone): left to gap follow
    'static_radius': 0.5,         # m: objects this close to one handed off are not taken again
    # stuck recovery: the controller's own keys, shared with avoid.py (see SHARED)
    'stuck_time': 1.0,            # s without moving stuck_move (pose) ...
    'stuck_move': 0.05,           # m
    'stuck_near': 0.1,            # m ... with something this close beside the body
    'reverse_pause': 0.2,         # s at speed 0 before backing up (ESC brake -> reverse)
    'reverse_speed': 0.4,         # m/s backwards
    'reverse_dist': 0.4,          # m backed up per try (pose)
    'reverse_time': 2.0,          # s at most per try
    'rear_clearance': 0.1,        # m: stop backing up when something is this close to the rear
    'recover_hold': 1.0,          # s at most recover_speed after backing up
}

# set by the controller's avoid keys (one setting for both demos), not by ot_ keys
SHARED = ('stuck_time', 'stuck_move', 'stuck_near', 'reverse_pause', 'reverse_speed',
          'reverse_dist', 'reverse_time', 'rear_clearance', 'recover_hold')


def lane_offsets(path, mask, offset, wall, smooth, min_radius):
    """(left d, right d) >= 0 per waypoint: how far each lane is from the raceline. On the
    inside of a bend the lane's radius (bend radius - d) must stay >= min_radius."""
    left, right = avoid.track_widths(path, mask, behind=0.3, ahead=0.3)
    spacing = float(np.mean(np.hypot(*np.diff(path, axis=0).T)))
    k = max(int(round(smooth / spacing)), 1)
    kappa = pp.path_curvature(path)
    radius = 1.0 / np.maximum(np.abs(kappa), 1e-6)
    out = []
    for sign, room in ((1.0, left), (-1.0, right)):
        d = np.clip(room - wall, 0.0, offset)
        inside = sign * kappa > 0.0
        d[inside] = np.minimum(d[inside], np.maximum(radius[inside] - min_radius, 0.0))
        # the smallest room within the window, then a moving average: the lane only moves out
        # where it can stay out, and moves smoothly
        d = np.min([np.roll(d, i) for i in range(-k, k + 1)], axis=0)
        padded = np.concatenate([d[-k:], d, d[:k]])
        d = np.convolve(padded, np.ones(2 * k + 1) / (2 * k + 1), mode='same')[k:-k]
        out.append(d)
    return out[0], out[1]


class Overtaker:
    """TRACK / FOLLOW / PASS for demo 3. Parameters: DEFAULTS.

    path, speeds: the raceline and its profile speeds (already x speed_scale);
    lane_speeds(points) -> profile speeds (x speed_scale) of a lane's points.
    """

    def __init__(self, path, speeds, wall_mask, lane_speeds, gap=None, **params):
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise ValueError('unknown overtake parameters: ' + ', '.join(sorted(unknown)))
        self.p = dict(DEFAULTS, **params)
        p = self.p
        self.path = np.asarray(path, dtype=float)
        self.n = len(self.path)
        self.spacing = float(np.mean(np.hypot(*np.diff(self.path, axis=0).T)))
        self.length = self.n * self.spacing
        self.normals = avoid.path_normals(self.path)
        self.tangents = np.column_stack([self.normals[:, 1], -self.normals[:, 0]])
        self.kappa = pp.path_curvature(self.path)       # signed, > 0 = bending left
        self.mask = wall_mask
        self.gap = gap
        d_left, d_right = lane_offsets(self.path, wall_mask, p['lane_offset'], p['lane_wall'],
                                       p['lane_smooth'], p['lane_min_radius'])
        # line -> (d per waypoint, points, speeds); 0 = the raceline
        self.lines = {0: (np.zeros(self.n), self.path, np.asarray(speeds, dtype=float))}
        for side, d in ((1, d_left), (-1, -d_right)):
            pts = self.path + d[:, None] * self.normals
            # a lane's own profile: the same grip budget on its own curvature (on the outside of
            # a bend that is faster than the raceline, which is what makes a pass round the
            # right-hand end possible); never above the raceline's top speed
            v = np.minimum(np.asarray(lane_speeds(pts), dtype=float), self.lines[0][2].max())
            if not p['lane_own_speed']:
                v = np.minimum(v, self.lines[0][2])
            self.lines[side] = (d, pts, v)
        self.ramp = 0.0               # m: how far out the followed line is now (<= the lane)
        self.ramp_side = 0
        self.last_t = None
        self.target = None            # (points, speeds) pure pursuit follows; None = raceline
        self.gave_up = -math.inf      # when the last pass was given up
        self.clear_streak = 0         # scans in a row the raceline option was clear
        self.mode = TRACK
        self.line = 0
        self.streak = {1: 0, -1: 0}
        self.opp = None               # dict: rel (m, its rear - our laser), v, d_lo, d_hi, t
        self.cap = None               # speed limit for pure pursuit (None = none)
        self.braking = False
        self.reason = ''
        self.switches = 0
        self.passes = 0
        self.opp_points = np.zeros((0, 2))
        self.predicted = np.zeros((0, 2))
        self.car_beams = np.zeros(0, dtype=int)   # beams of the tracked object this scan
        self.hand_off = False         # still objects go to gap follow (set by layered.Layered)
        self.statics = []             # (x, y) of the objects handed off
        # stuck recovery
        self.trail = []               # (t, x, y) of the last stuck_time + 0.5 s
        self.travelled = 0.0          # m driven (stuck only counts once the car has moved)
        self.reversing = None         # {'start', 'x', 'y'} while backing up
        self.reverse = None           # (steering, speed) to drive while backing up, else None
        self.hold_until = -math.inf   # at most recover_speed until then
        self.recoveries = 0

    # -- raceline coordinates -------------------------------------------------------------

    def frenet(self, points, index):
        """(s relative to waypoint index, d) of map points near the line ahead of / behind
        waypoint index (within opp_behind + 1 m behind to opp_ahead + 1 m ahead)."""
        ks = np.arange(-int((self.p['opp_behind'] + 1.0) / self.spacing),
                       int((self.p['opp_ahead'] + 1.0) / self.spacing) + 1)
        wps = (index + ks) % self.n
        window = self.path[wps]
        d2 = ((points[:, None, :] - window[None, :, :]) ** 2).sum(axis=2)
        j = np.argmin(d2, axis=1)
        rel = points - window[j]
        s = ks[j] * self.spacing + np.einsum('ij,ij->i', rel, self.tangents[wps[j]])
        d = np.einsum('ij,ij->i', rel, self.normals[wps[j]])
        return s, d

    def ego(self, pose, index):
        """Our laser's (s offset from waypoint index, d)."""
        rel = np.asarray(pose[:2], dtype=float) - self.path[index]
        return float(rel @ self.tangents[index]), float(rel @ self.normals[index])

    # -- the other car --------------------------------------------------------------------

    def objects(self, ranges, angle_min, inc, pose):
        """Off-map objects of the scan: list of (points, beam indices)."""
        r = np.asarray(ranges, dtype=float)
        beams = np.flatnonzero(np.isfinite(r) & (r > 0.05) & (r < 10.0))
        a = angle_min + beams * inc + pose[2]
        pts = np.column_stack([pose[0] + r[beams] * np.cos(a), pose[1] + r[beams] * np.sin(a)])
        off = ~self.mask.near_wall(pts)
        pts, beams = pts[off], beams[off]
        if len(pts) == 0:
            return []
        cuts = np.flatnonzero(np.hypot(*np.diff(pts, axis=0).T) > self.p['cluster_dist']) + 1
        out = []
        for g, b in zip(np.split(pts, cuts), np.split(beams, cuts)):
            if len(g) >= self.p['min_points'] and \
                    np.hypot(*(g.max(axis=0) - g.min(axis=0))) <= self.p['max_size']:
                out.append((g, b))
        return out

    def measure(self, obj, index, s_ego, d_ego):
        """(rear relative to our laser along s, d_lo, d_hi, middle d) of an object's points.
        Sideways it is opp_width wide from its edge nearest to us (from behind we see its
        rear, from beside only its near side)."""
        s, d = self.frenet(obj[0], index)
        s = s - s_ego
        lo, hi = float(s.min()), float(s.max())
        if 0.5 * (lo + hi) >= 0.0:     # ahead: we see its rear
            rear = lo
        else:                           # behind: we see its front
            rear = min(lo, hi - self.p['opp_length'])
        w = max(self.p['opp_width'], float(d.max() - d.min()))
        if d_ego > float(np.median(d)):        # we are on its left: its left edge is nearest
            hi = float(d.max())
            return rear, hi - w, hi, hi - 0.5 * w
        lo = float(d.min())
        return rear, lo, lo + w, lo + 0.5 * w

    def update_opponent(self, t, objs, index, s_ego, d_ego, speed, s_abs):
        p = self.p
        o = self.opp
        if o is not None:               # predict
            dt = max(t - o['t'], 0.0)
            o['rel'] += (o['v'] - speed) * dt
            o['t'] = t
        best, best_err = None, math.inf
        for obj in objs:
            if o is None and self.hand_off and self.statics:
                c = obj[0].mean(axis=0)
                if min(math.hypot(c[0] - x, c[1] - y) for x, y in self.statics) \
                        < p['static_radius']:
                    continue            # a cone already left to gap follow
            rear, lo, hi, mid = self.measure(obj, index, s_ego, d_ego)
            if not (-p['opp_behind'] - p['opp_length'] <= rear <= p['opp_ahead']):
                continue
            if o is not None:
                err = math.hypot(rear - o['rel'], 0.5 * (lo + hi) - 0.5 * (o['lo'] + o['hi']))
                if err < p['match_dist'] and abs(mid) <= p['track_half_width'] and err < best_err:
                    best, best_err = (obj, rear, lo, hi), err
            elif abs(mid) <= p['acquire_half_width'] and rear > 0.0 and \
                    np.hypot(*(obj[0].max(axis=0) - obj[0].min(axis=0))) \
                    <= p['acquire_max_size'] and (best is None or rear < best[1]):
                best = (obj, rear, lo, hi)
        if best is None and o is not None and t - o['seen'] > p['lost_time']:
            self.opp = o = None
        if best is None:
            self.opp_points = np.zeros((0, 2))
            self.car_beams = np.zeros(0, dtype=int)
            return None
        obj, rear, lo, hi = best
        self.opp_points = obj[0]
        self.car_beams = obj[1]
        if o is None:
            # first seen: taken as standing still (the careful guess) until its speed is known
            self.opp = o = {'rel': rear, 'v': 0.0, 'lo': lo, 'hi': hi, 't': t, 'seen': t,
                            'history': [], 'known': False, 'hits': 1, 'v_max': 0.0}
        else:
            o['hits'] = o.get('hits', 0) + 1
            o['rel'] += p['alpha'] * (rear - o['rel'])
            o['lo'], o['hi'], o['seen'] = lo, hi, t
        # its speed: least-squares slope of where its rear is along the line (absolute s)
        h = o['history']
        here = s_abs + rear
        if h:                           # unwrapped across the start line
            here += self.length * round((h[-1][1] - here) / self.length)
        h.append((t, here))
        while h and h[0][0] < t - p['speed_window']:
            h.pop(0)
        if len(h) >= 5 and h[-1][0] - h[0][0] > 0.5 * p['speed_window']:
            ts = np.array([e[0] for e in h])
            ss = np.array([e[1] for e in h])
            ts = ts - ts.mean()
            o['v'] = max(float(ts @ (ss - ss.mean()) / (ts @ ts)), 0.0)
            o['known'] = True
            o['v_max'] = max(o.get('v_max', 0.0), o['v'])
            if self.hand_off and o['v_max'] < p['static_speed'] and o['rel'] > p['car_front']:
                # still ahead of us and never seen moving: a cone, gap follow's job (once seen
                # moving it stays ours, also if it stops: a hand-off mid-pass would lose it)
                self.statics = (self.statics + [tuple(obj[0].mean(axis=0))])[-50:]
                self.opp = None
                self.opp_points = np.zeros((0, 2))
                self.car_beams = np.zeros(0, dtype=int)
                return None
        return obj

    # -- forward simulation ---------------------------------------------------------------

    def simulate(self, s0, v0, d0, line, horizon, opp_rear0, cap=None, merge_after=False,
                 strict=False):
        """Drive `line` from (s0 absolute, v0, d0) for horizon s; the other car's rear starts at
        opp_rear0 (absolute s). Returns (collides, time when our rear passed its front +
        merge_gap or None). With merge_after, from that moment on drive the raceline for
        merge_horizon and count a collision there too. strict (deciding to start a pass): we
        move over and speed up slower than expected and it drives a little faster, so a pass
        that starts still works a moment later."""
        p = self.p
        o = self.opp
        d_line, _, speeds = self.lines[line]
        race = self.lines[0][2]
        sway = p['opp_sway'] if o['v'] > 0.3 else 0.0
        lo, hi = o['lo'] - sway, o['hi'] + sway
        half = 0.5 * p['car_width']
        slack = p['start_slack'] if strict else 0.0
        accel = p['accel'] / (1.0 + slack)
        v_opp = o['v'] + (p['start_extra_speed'] if strict else 0.0)
        s, v, d = s0, v0, d0
        # the followed line's offset now (see step): it grows / shrinks by rate per m driven,
        # and the car follows it with a lag of about track_dist (pure pursuit's lookahead)
        c = self.ramp if (line != 0 and self.ramp_side == line) else 0.0
        if line == 0:
            c = self.ramp
        side = line if line != 0 else self.ramp_side
        d_side = self.lines[side][0] if side != 0 else np.zeros(self.n)
        steps = int(round(horizon / p['sim_dt']))
        for k in range(steps + 1):
            t = k * p['sim_dt']
            rear = opp_rear0 + v_opp * t
            front = rear + p['opp_length']
            if s + p['car_front'] + p['margin_s'] > rear and \
                    s - p['car_back'] - p['margin_s'] < front:
                if max(lo - (d + half), (d - half) - hi) < p['margin_d']:
                    return True, None
            if s - p['car_back'] >= front + p['merge_gap'] and line != 0:
                if merge_after:
                    hit, _ = self.simulate(s, v, d, 0, p['merge_horizon'], rear, strict=strict)
                    return hit, t
                return False, t
            i = int(round(s / self.spacing)) % self.n
            target = speeds[i]
            if line != 0 and c < abs(d_line[i]) - 1e-9:     # not out on the lane yet
                target = min(target, race[i])
            if cap is not None:
                target = min(target, cap)
            v = min(v + accel * p['sim_dt'], target) if v < target else \
                max(v - p['decel'] * p['sim_dt'], target)
            step = v * p['sim_dt']
            rate = p['lane_offset'] / (self.change_dist(v) * (1.0 + slack))  # sideways m per m
            c = min(c + rate * step, p['lane_offset']) if line != 0 else max(c - rate * step, 0.0)
            want = float(np.sign(d_side[i]) * min(abs(d_side[i]), c))
            d += (want - d) * min(step / p['track_dist'], 1.0)
            # along the raceline: slower on the outside of a bend, faster on the inside
            s += step / max(1.0 - self.kappa[i] * d, 0.3)
        return False, None

    def pass_works(self, s0, v0, d0, line):
        """A pass on `line` doesn't collide, finishes within the horizon, and the merge after
        it doesn't collide either. Returns the time it finishes, or None."""
        hit, passed = self.simulate(s0, v0, d0, line, self.p['horizon'], s0 + self.opp['rel'],
                                    merge_after=True, strict=True)
        return None if hit else passed

    # -- one scan -------------------------------------------------------------------------

    def follow_side(self, index, d0=0.0, v0=math.inf):
        """The lane with the most room beside the other car over the next follow_look m: FOLLOW
        waits on it, so a pass only has to speed up (moving over takes ~2.5 m by itself). The
        room is measured from its actual sideways place (a car off the raceline leaves less on
        its own side). The lane FOLLOW is on is kept unless the other is clearly better
        (follow_hysteresis), so it doesn't flip with each measurement.
        Out on a lane (or off the line, d0) by follow_switch_d or more: that side, never a sweep
        across the track at speed (D-021) - unless that side has no pass_room_length of room
        past the car ahead while the other side has, and we follow slowly (v0 <=
        follow_cross_speed) or the car itself drives on our side: then cross behind it."""
        p = self.p
        ahead = (index + np.arange(int(p['follow_look'] / self.spacing))) % self.n
        o = self.opp
        if o is None:
            lo, hi = -0.5 * p['opp_width'], 0.5 * p['opp_width']
        else:
            lo, hi = o['lo'], o['hi']
        clear = 0.5 * p['car_width'] + p['margin_d'] + p['opp_sway']
        room, fits = {}, {}
        for side in (1, -1):
            d = self.lines[side][0][ahead]
            # sideways room left between our body on this lane and its body (< 0: overlap)
            free = (d - hi - clear) if side > 0 else (lo - d - clear)
            room[side] = float(np.minimum(free, 0.0).mean())
            fits[side] = (free >= 0.0).sum() * self.spacing >= p['pass_room_length']
        best = max(room, key=room.get)
        if abs(d0) >= p['follow_switch_d']:          # the side we are on, not the planned one
            here = 1 if d0 > 0.0 else -1
            blocked = here * 0.5 * (lo + hi) >= 0.1 or v0 <= p['follow_cross_speed']
            if blocked and not fits[here] and fits[-here]:
                return -here
            return here
        if self.mode == FOLLOW and self.line in (1, -1) and \
                room[self.line] >= room[best] - p['follow_hysteresis']:
            return self.line
        return best

    def switch(self, mode, line, reason):
        if mode != self.mode or line != self.line:
            self.switches += 1
            if mode == PASS and self.mode != PASS:
                self.passes += 1
        self.mode, self.line, self.reason = mode, line, reason

    def step(self, t, pose, index, speed, ranges, angle_min, inc, steering=0.0):
        """One scan. pose = laser pose (x, y, yaw), index = the raceline pursuit's waypoint,
        speed = our speed. Returns (mode, line: 0 raceline / +1 left lane / -1 right lane,
        speed cap or None). Sets self.braking and self.target: the line pure pursuit follows
        now, (points, speeds) with the raceline's waypoint numbering, or None for the raceline.
        The followed line moves out to the lane (and back) by lane_offset per lane_change_dist
        driven, as the simulation assumes: a lane is never a sideways step."""
        out = self.decide(t, pose, index, speed, ranges, angle_min, inc, steering)
        p = self.p
        self.recover(t, pose, index, ranges, angle_min, inc)
        if self.reverse is not None:
            self.braking = False
        elif t < self.hold_until:
            self.cap = p['recover_speed'] if self.cap is None else \
                min(self.cap, p['recover_speed'])
        out = (out[0], out[1], self.cap)
        dt = 0.0 if self.last_t is None else max(t - self.last_t, 0.0)
        self.last_t = t
        v = max(float(speed), 0.0)
        step = (p['lane_offset'] / self.change_dist(v)) * v * dt
        if self.line != 0 and self.line != self.ramp_side and self.ramp > 0.0:
            self.ramp = max(self.ramp - step, 0.0)      # other side: come back in first
        elif self.line != 0:
            self.ramp_side = self.line
            self.ramp = min(self.ramp + step, p['lane_offset'])
        else:
            self.ramp = max(self.ramp - step, 0.0)
        if self.ramp <= 0.0:
            self.ramp_side = self.line if self.line != 0 else 0
            self.target = None
        else:
            lane, _, speeds = self.lines[self.ramp_side]
            d = np.sign(lane) * np.minimum(np.abs(lane), self.ramp)
            self.target = (self.path + d[:, None] * self.normals,
                           self.line_speeds(lane, speeds, self.ramp,
                                            self.line == self.ramp_side))
        return out

    def change_dist(self, v):
        """m driven while the followed line moves lane_offset sideways, at speed v."""
        return max(self.p['lane_change_dist'], self.p['lane_change_time'] * v)

    def line_speeds(self, lane, speeds, ramp, out):
        """Speeds of the followed line: the lane's own where the line has reached the lane and
        we stay out there (`out`), else no faster than the raceline either (moving over adds
        to the bend; coming in mid-bend at the outside lane's speed runs wide)."""
        race = self.lines[0][2]
        own = (np.abs(lane) <= ramp + 1e-9) & (lane != 0.0) if out else False
        return np.where(own, speeds, np.minimum(speeds, race))

    # -- stuck recovery -------------------------------------------------------------------

    def recover(self, t, pose, index, ranges, angle_min, inc):
        """Sets self.reverse while backing up (see the module docstring)."""
        p = self.p
        if self.trail:
            self.travelled += float(np.hypot(pose[0] - self.trail[-1][1],
                                             pose[1] - self.trail[-1][2]))
        self.trail.append((t, pose[0], pose[1]))
        while self.trail and self.trail[0][0] < t - p['stuck_time'] - 0.5:
            self.trail.pop(0)
        self.reverse = None
        if self.gap is None:
            return
        g = self.gap.p
        x, y = avoid.laser_points(ranges, angle_min, inc)
        if self.reversing is None:
            if not self.stuck(t, pose) or not avoid.near_body(g, x, y, p['stuck_near']):
                return
            _, d0 = self.ego(pose, index)
            self.reversing = {'start': t, 'x': pose[0], 'y': pose[1],
                              'side': 1.0 if d0 >= 0.0 else -1.0}
            self.recoveries += 1
            self.reason = 'stuck: backing up'
        r = self.reversing
        # backing up with the wheels turned towards the wall side swings the nose to the line
        steer = 0.0 if avoid.beside_body(g, x, y) else r['side'] * 0.5 * g['max_steering']
        if t - r['start'] < p['reverse_pause']:
            self.reverse = (steer, 0.0)
            return
        backed = float(np.hypot(pose[0] - r['x'], pose[1] - r['y']))
        if (backed < p['reverse_dist'] and t - r['start'] < p['reverse_pause'] + p['reverse_time']
                and not avoid.rear_blocked(g, x, y, p['reverse_dist'] - backed,
                                           p['rear_clearance'])):
            self.reverse = (steer, -p['reverse_speed'])
            return
        self.reversing = None
        self.trail = []
        self.hold_until = t + p['recover_hold']
        self.reason = 'backed up %.2f m, on again' % backed

    def stuck(self, t, pose):
        """Not moved stuck_move in stuck_time (pose), once the car has driven 0.3 m."""
        p = self.p
        start = t - p['stuck_time']
        if self.travelled < 0.3 or not self.trail or self.trail[0][0] > start:
            return False
        recent = np.array([e[1:] for e in self.trail if e[0] >= start])
        return float(np.hypot(*(recent - np.asarray(pose[:2])).T).max()) < p['stuck_move']

    def decide(self, t, pose, index, speed, ranges, angle_min, inc, steering=0.0):
        """The mode, line and speed cap for this scan (see step)."""
        p = self.p
        s_off, d0 = self.ego(pose, index)
        s0 = index * self.spacing + s_off
        v0 = max(float(speed), 0.0)
        objs = self.objects(ranges, angle_min, inc, pose)
        seen = self.update_opponent(t, objs, index, s_off, d0, v0, s0)
        self.cap = None
        o = self.opp
        if o is not None and o.get('hits', 0) < p['confirm_scans']:
            o = None                    # not confirmed yet: nothing reacts to it
        if o is None:
            self.streak = {1: 0, -1: 0}
            if self.mode != TRACK:
                self.switch(TRACK, 0, 'no car in view')
            self.braking = self.wall_brake(ranges, angle_min, inc, v0, steering, None)
            self.predicted = np.zeros((0, 2))
            return self.mode, self.line, self.cap

        opp_rear = s0 + o['rel']
        clear = not self.simulate(s0, v0, d0, 0, p['horizon'], opp_rear)[0]
        self.clear_streak = self.clear_streak + 1 if clear else 0
        works = {}
        for side in (1, -1):
            done = self.pass_works(s0, v0, d0, side) if o['known'] else None
            self.streak[side] = self.streak[side] + 1 if done is not None else 0
            works[side] = done
        alongside = o['rel'] < p['car_front']          # its rear is no longer ahead of us
        # our rear past its front: from here on, never brake or drop back for it (it is behind
        # us and doesn't brake)
        passed = o['rel'] + p['opp_length'] <= -p['car_back']
        info = 'gap %.2f m, its speed %.1f m/s' % (o['rel'] - p['car_front'], o['v'])

        if self.mode == PASS:
            lane_ok = not self.simulate(s0, v0, d0, self.line, p['horizon'], opp_rear)[0]
            if passed and clear:
                self.switch(TRACK, 0, 'passed: back on the raceline (%s)' % info)
            elif passed or works[self.line] is not None or lane_ok:
                pass                                    # keep passing
            elif not alongside:
                self.switch(FOLLOW, self.follow_side(index, d0, v0),
                            'pass no longer works, back behind it (%s)' % info)
                self.gave_up = t
            else:
                drop = max(o['v'] - p['drop_speed'], 0.0)
                hit = self.simulate(s0, v0, d0, self.line, p['horizon'], opp_rear, cap=drop)[0]
                self.cap = drop if not hit else 0.0
                self.reason = ('alongside, lane blocked: drop back' if not hit
                               else 'alongside, lane blocked: brake')
        if self.mode != PASS:
            ready = [s for s in (1, -1) if self.streak[s] >= p['decide_scans']
                     and o['rel'] > 0.0                   # only a car ahead of us
                     and t - self.gave_up >= p['retry_time']
                     # out on one side: a pass on the other would sweep across the track
                     and (abs(d0) < p['follow_switch_d'] or s * d0 > 0.0)]
            if ready:
                side = min(ready, key=lambda s: works[s])
                self.switch(PASS, side, 'pass on the %s, done in %.1f s (%s)' % (
                    'left' if side > 0 else 'right', works[side], info))
            elif clear and (self.mode == TRACK or self.clear_streak >= p['exit_scans']):
                if self.mode != TRACK:
                    self.switch(TRACK, 0, 'raceline clear (%s)' % info)
            elif o['rel'] > -p['car_back']:
                side = self.follow_side(index, d0, v0)
                if self.mode != FOLLOW:
                    self.switch(FOLLOW, side, 'car ahead, no pass yet (%s)' % info)
                else:
                    self.line = side
        if self.mode == FOLLOW:
            gap = o['rel'] - p['car_front']
            want = p['gap_min'] + p['gap_time'] * o['v']
            sway = p['opp_sway'] if o['v'] > 0.3 else 0.0
            half = 0.5 * p['car_width']
            if max(o['lo'] - sway - (d0 + half), (d0 - half) - o['hi'] - sway) >= p['margin_d']:
                want = p['gap_side']        # out in the lane, clear of its line: wait closer
            self.cap = max(0.0, o['v'] + p['follow_gain'] * (gap - want))

        # predicted footprint for RViz: its rear edge now and in horizon / 2
        mid = 0.5 * (o['lo'] + o['hi'])
        pts = []
        for k in np.linspace(0.0, 0.5 * p['horizon'], 6):
            s = s0 + o['rel'] + o['v'] * k
            i = int(round(s / self.spacing)) % self.n
            pts.append(self.path[i] + mid * self.normals[i])
        self.predicted = np.array(pts)
        self.braking = self.wall_brake(ranges, angle_min, inc, v0, steering,
                                       None if seen is None else seen[1]) \
            or self.car_brake(v0, d0)
        return self.mode, self.line, self.cap

    def car_brake(self, v0, d0):
        """Time to collision with the other car, if it is on our line ahead of us."""
        o = self.opp
        half = 0.5 * self.p['car_width']
        if o['rel'] < self.p['car_front'] or max(o['lo'] - (d0 + half),
                                                 (d0 - half) - o['hi']) > 0.02:
            return False
        closing = v0 - o['v']
        gap = o['rel'] - self.p['car_front']
        return closing > 0.05 and gap / closing < self.p['ttc_brake']

    def wall_brake(self, ranges, angle_min, inc, v0, steering, car_beams):
        """The steering arc runs into something other than the other car in under ttc_brake."""
        if self.gap is None or v0 < 0.1:
            return False
        r = np.array(ranges, dtype=float)
        if car_beams is not None and len(car_beams):
            r[car_beams] = np.inf
        return self.gap.clear_along(r, angle_min, inc, steering) / v0 < self.p['ttc_brake']


def split_params(params):
    """The overtake keys of the controller's parameters ('ot_' + name, and the stuck recovery
    keys shared with avoid by their own names), as Overtaker kwargs."""
    out = {k[3:]: v for k, v in params.items()
           if k.startswith('ot_') and k[3:] in DEFAULTS and k[3:] not in SHARED}
    out.update({k: v for k, v in params.items() if k in SHARED})
    return out


def lane_speed_fn(max_speed, min_speed, lateral, decel, scale):
    """Speeds of a lane's points from the same profile settings as the raceline."""
    def fn(points):
        return scale * pp.speed_profile(points, max_speed, min_speed, lateral, decel)
    return fn
