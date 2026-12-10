"""overtake.py: passing lanes, the other car's place and speed, the pass checks, closed loop.

Closed-loop tests use the car-like sim (sim2d.CAR_LIKE); about 2 minutes in all.
"""

import numpy as np
import pytest

import sim2d
from fwc_controller import avoid
from fwc_controller import overtake


@pytest.fixture(scope='module')
def world():
    return sim2d.World('track')


def make(world, scale=1.0, **params):
    _, ctl = sim2d.experiment_params()
    path, speeds = sim2d.load_path('track', ctl)
    mask = avoid.WallMask(world.occupied, world.resolution, world.origin, 0.25)
    fn = overtake.lane_speed_fn(ctl['max_speed'], ctl['min_speed'], ctl['max_lateral_accel'],
                                ctl['max_decel'], scale)
    return overtake.Overtaker(path, scale * speeds, mask, fn, None, **params)


def test_lanes_stay_off_the_walls_and_out_of_tight_insides(world):
    ot = make(world)
    half = 0.5 * ot.p['car_width']
    for side in (1, -1):
        d, pts, speeds = ot.lines[side]
        assert (side * d >= 0).all() and np.abs(d).max() <= ot.p['lane_offset'] + 1e-9
        assert (world.clearances(pts) - half).min() > 0.1          # body >= 10 cm from walls
        inside = side * ot.kappa > 1.0 / (ot.p['lane_min_radius'] + 0.05)
        if inside.any():                                            # no lane inside a hairpin
            assert np.abs(d[inside]).max() < 0.05
        assert (speeds <= ot.lines[0][2].max() + 1e-9).all()        # never above its top speed
    # round the end loop before the start (s 15.6-18.3) the outside (right) lane is gentler,
    # so faster
    bend = slice(int(15.6 / ot.spacing), int(18.3 / ot.spacing))
    faster = ot.lines[-1][2][bend] - ot.lines[0][2][bend]
    assert faster.min() > 0.0 and faster.mean() > 0.2
    capped = make(world, lane_own_speed=False)
    assert (capped.lines[-1][2] <= capped.lines[0][2] + 1e-9).all()
    # there is room to pass somewhere: >= 5 m of each lane wide enough for two cars side by side
    need = 0.5 * (ot.p['opp_width'] + ot.p['car_width']) + ot.p['margin_d'] + ot.p['opp_sway']
    for side in (1, -1):
        assert (np.abs(ot.lines[side][0]) >= need).sum() * ot.spacing > 5.0


def scan_with(world, car, rects):
    ranges = world.raycast(car[None, :], sim2d.FULL_ANGLES)[0]
    if rects:
        ranges = np.minimum(ranges, sim2d.rect_ranges(car, sim2d.FULL_ANGLES, rects))
    return ranges


@pytest.mark.parametrize('speed', [0.0, 1.0, 2.0])
def test_other_car_speed_from_the_scans(world, speed):
    """Standing at the start, the other car drives the raceline 1.5 m ahead: its speed comes
    out right (a still one ~0, so a cone is just a car at speed 0)."""
    ot = make(world)
    car = np.array([*ot.path[0], np.arctan2(*(ot.path[5] - ot.path[0])[::-1])])
    for k in range(40):                                   # 1 s of scans at 40 Hz
        t = k / 40.0
        rect = sim2d.car_rect(sim2d.path_pose(ot.path, 1.5 + speed * t))
        ot.step(t, car, 0, 0.0, scan_with(world, car, [rect]), sim2d.FULL_ANGLES[0], sim2d.INC)
    assert ot.opp is not None and ot.opp['known']
    assert ot.opp['v'] == pytest.approx(speed, abs=0.15)
    assert ot.opp['rel'] == pytest.approx(1.5 + speed * 39 / 40.0 - sim2d.CAR_BACK, abs=0.2)


def opp_state(ot, rel, v):
    ot.opp = {'rel': rel, 'v': v, 'lo': -0.15, 'hi': 0.15, 't': 0.0, 'seen': 0.0,
              'history': [], 'known': True}


def test_pass_checks(world):
    ot = make(world, scale=1.0)
    s0 = 10.0                                  # second straight, the left lane is wide
    i = int(s0 / ot.spacing)
    ot.ramp, ot.ramp_side = abs(ot.lines[1][0][i]), 1
    d0 = ot.lines[1][0][i]
    opp_state(ot, 0.5, 1.0)
    assert ot.pass_works(s0, 1.0, d0, 1) is not None          # a 1 m/s car: passes
    opp_state(ot, 0.5, 2.3)
    assert ot.pass_works(s0, 2.3, d0, 1) is None              # faster than our straights: no
    # a lane too narrow for two cars: collides
    narrow = ot.lines[1]
    ot.lines[1] = (np.minimum(narrow[0], 0.2), narrow[1], narrow[2])
    opp_state(ot, 0.5, 1.0)
    assert ot.simulate(s0, 1.0, 0.2, 1, 3.0, s0 + 0.5)[0]
    ot.lines[1] = narrow
    # on the raceline right behind a slower car: collides (so TRACK is not "clear")
    ot.ramp = 0.0
    assert ot.simulate(s0, 2.0, 0.0, 0, 3.0, s0 + 0.5)[0]
    # merging right in front of it, then slower in the next bend (the end loop after the
    # second straight): the merge check sees it coming from behind
    opp_state(ot, -1.0, 2.0)
    assert ot.simulate(13.5, 2.0, 0.0, 0, 2.0, 13.5 - 1.0)[0]


def test_follow_keeps_its_side_out_on_a_lane(world):
    """FOLLOW only changes to the other lane near the raceline: out on a lane, a change of side
    would sweep the car across the track at speed (it hit walls at >= 3 m/s)."""
    ot = make(world)
    for i in range(0, ot.n, 10):
        best = ot.follow_side(i, 0.0)
        ot.line = -best
        assert ot.follow_side(i, -best * 0.4) == -best            # out on the other lane: stay
        assert ot.follow_side(i, -best * 0.05) == best            # near the line: best side
        ot.line, ot.ramp_side = 0, 0
        assert ot.follow_side(i, -best * 0.4) == -best            # off the line in TRACK too


def test_follow_crosses_behind_a_car_that_blocks_its_side(world):
    """Out on the right lane behind a car that drives 0.2 m right of the raceline: no room
    past it on the right anywhere ahead, so FOLLOW crosses to the left behind it (it used to
    wait on the right for good). Centred on the line, it keeps its side (D-021)."""
    ot = make(world)
    i = int(10.0 / ot.spacing)                                   # second straight
    ot.opp = {'rel': 1.0, 'v': 1.0, 'lo': -0.35, 'hi': -0.05, 't': 0.0, 'seen': 0.0,
              'history': [], 'known': True}
    assert ot.follow_side(i, 0.0) == 1                           # planned: the left
    assert ot.follow_side(i, -0.4) == 1                          # out on the right: cross
    ot.opp.update(lo=-0.15, hi=0.15)
    assert ot.follow_side(i, -0.4) == -1                         # centred car: keep the side


def test_follow_crosses_to_the_side_with_a_lane_ahead_when_slow(world):
    """Just out of the first loop on the right, behind a centred car: the right has no lane
    for the next 5 m, the left has the second straight's. Following slowly, cross behind it;
    fast (D-021's sweep at speed), keep the side."""
    ot = make(world)
    i = int(8.0 / ot.spacing)
    ot.opp = {'rel': 1.0, 'v': 1.0, 'lo': -0.15, 'hi': 0.15, 't': 0.0, 'seen': 0.0,
              'history': [], 'known': True}
    assert ot.follow_side(i, -0.4, 1.0) == 1
    assert ot.follow_side(i, -0.4, 2.5) == -1


def test_lane_speeds_only_once_out_on_the_lane(world):
    """Round the end loop (s 15.6-18.3) the outside (right) lane is faster than the raceline; that
    speed only counts where the followed line has reached the lane, and never on the way back
    in (coming in mid-bend at the outside lane's speed ran the car wide)."""
    ot = make(world)
    lane, _, speeds = ot.lines[-1]
    race = ot.lines[0][2]
    bend = slice(int(15.6 / ot.spacing), int(18.3 / ot.spacing))
    out = ot.line_speeds(lane, speeds, ot.p['lane_offset'], True)
    assert (out[bend] > race[bend] + 0.05).all()                 # out on the lane: its own
    back = ot.line_speeds(lane, speeds, ot.p['lane_offset'], False)
    assert (back <= race + 1e-9).all()                           # coming back: <= raceline
    half = ot.line_speeds(lane, speeds, 0.2, True)
    assert (half[np.abs(lane) > 0.2 + 1e-9] <= race[np.abs(lane) > 0.2 + 1e-9] + 1e-9).all()


def test_backs_up_when_pinned_on_a_wall(world):
    """Driven into the wall beside the second straight and stuck there (the overtaker alone,
    no avoid driver): it waits reverse_pause, backs up reverse_dist, then holds recover_speed."""
    from fwc_controller import gap_follow
    _, ctl = sim2d.experiment_params()
    _, gap_params = avoid.split_params(ctl)
    ot = make(world)
    ot.gap = gap_follow.GapFollow(**gap_params)
    i = int(11.0 / ot.spacing)                                   # second straight
    tangent, normal = ot.tangents[i], ot.normals[i]
    d = 0.0
    while world.clearance(*(ot.path[i] + d * normal)) > 0.2:   # 4-5 cm from the left wall
        d += 0.01
    wall = ot.path[i] + d * normal
    yaw = float(np.arctan2(tangent[1], tangent[0]))

    def scan_at(xy):
        car = np.array([xy[0], xy[1], yaw])
        return car, scan_with(world, car, [])
    t, k = 0.0, 0
    for k in range(10):                                          # drives 0.4 m along the wall
        car, r = scan_at(wall - (0.4 - 0.04 * k) * tangent)
        ot.step(t, car, i, 1.0, r, sim2d.FULL_ANGLES[0], sim2d.INC)
        t += 0.025
    car, r = scan_at(wall)
    while ot.reverse is None or ot.reverse[1] >= 0.0:            # pinned: no movement
        ot.step(t, car, i, 0.0, r, sim2d.FULL_ANGLES[0], sim2d.INC)
        t += 0.025
        assert t < 2.0
    assert t >= ot.p['stuck_time'] + ot.p['reverse_pause']
    assert ot.reverse[1] == -ot.p['reverse_speed'] and ot.recoveries == 1
    back = 0.0
    while ot.reverse is not None:                                # backing up along the wall
        back += 0.4 * 0.025
        car, r = scan_at(wall - back * tangent)
        _, _, cap = ot.step(t, car, i, -0.4, r, sim2d.FULL_ANGLES[0], sim2d.INC)
        t += 0.025
        assert back < 0.6
    assert back >= ot.p['reverse_dist'] - 0.02
    assert cap is not None and cap <= ot.p['recover_speed']     # then slowly on again


def run(world, opponent, scale, grip, laps, max_time):
    return sim2d.run_laps(world, 'track', laps=laps, speed_scale=scale, adaptive_speed=True,
                          solid=True, opponent=opponent, overtake_on=True, max_time=max_time,
                          **dict(sim2d.CAR_LIKE, grip=grip))


def test_passes_a_slower_car_and_comes_back(world):
    log = run(world, {'speed': 1.0, 'ahead': 3.0}, 1.0, 3.0, 1, 14.0)
    ahead = log['progress'] - log['opp_progress']
    print('\n', sim2d.summary(log), ' passes', log['passes'])
    assert not log['contact'].any()
    assert ahead[-1] > 0.5                                     # in front of it at the end
    assert log['mode'][-1] == overtake.TRACK
    assert log['offset'][-20:].max() < 0.15                    # back on the raceline
    assert log['clearance'].min() > 0.2


def test_never_touches_a_steady_2_m_s_car(world):
    """At speed_scale 1.25 (3 m/s straights, a sim grip that allows it) a steady 2 m/s car is
    about as fast as we are round a lap: no pass fits, so the car waits behind. No contact."""
    log = run(world, {'speed': 2.0, 'ahead': 3.0}, 1.25, 4.5, 2, 24.0)
    gap = log['opp_progress'] - log['progress']
    print('\n', sim2d.summary(log), ' passes', log['passes'], ' min gap %.2f' % gap.min())
    assert not log['contact'].any()
    assert log['clearance'].min() > 0.2


@pytest.mark.parametrize('speed', [0.0, 1.0])
def test_hand_off_leaves_still_objects_to_gap_follow(world, speed):
    """Demo 3 (layered): an object ahead that never moves (a cone, a parked car) is dropped and
    not taken again, so gap follow sees it; a moving one stays the overtaker's, with its beams
    reported so gap follow's obstacle search leaves it out."""
    ot = make(world)
    ot.hand_off = True
    car = np.array([*ot.path[0], np.arctan2(*(ot.path[5] - ot.path[0])[::-1])])
    beams_seen = []
    for k in range(40):
        t = k / 40.0
        rect = sim2d.car_rect(sim2d.path_pose(ot.path, 1.5 + speed * t))
        ot.step(t, car, 0, 0.0, scan_with(world, car, [rect]), sim2d.FULL_ANGLES[0], sim2d.INC)
        beams_seen.append(len(ot.car_beams))
    if speed == 0.0:
        assert ot.opp is None and len(ot.statics) == 1 and len(ot.car_beams) == 0
        assert ot.mode == overtake.TRACK
        assert beams_seen[0] > 0                 # masked from the first sighting until known
    else:
        assert ot.opp is not None and ot.opp['v'] == pytest.approx(1.0, abs=0.15)
        assert not ot.statics and min(beams_seen) > 0


def test_layered_passes_a_1_m_s_car_without_gap_follow(world):
    """Demo 3's stack at the demo setting (speed_scale 0.85): the overtaker passes the 1 m/s
    car on a lane; gap follow never takes it for an obstacle (no AVOID)."""
    log = sim2d.run_laps(world, 'track', laps=2, speed_scale=0.85, adaptive_speed=True,
                         solid=True, opponent={'speed': 1.0, 'ahead': 3.0}, avoid_on=True,
                         overtake_on=True, max_time=30.0, **sim2d.CAR_LIKE)
    ahead = log['progress'] - log['opp_progress']
    print('\n', sim2d.summary(log), ' passes', log['passes'])
    assert not log['contact'].any()
    assert (log['mode'] != avoid.AVOID).all()
    assert log['passes'] >= 1 and ahead[-1] > 0.5
    assert log['speed'].max() >= 2.0                           # demo top speed kept
    assert log['offset'][-20:].max() < 0.15


def test_layered_goes_round_a_cone_with_gap_follow(world):
    """A cone on the raceline in demo 3: handed off, gap follow (AVOID) goes round it."""
    _, ctl = sim2d.experiment_params()
    path, _ = sim2d.load_path('track', ctl)
    cone = [sim2d.offset_point(path, 11.0, 0.0) + (0.14,)]
    log = sim2d.run_laps(world, 'track', laps=1, speed_scale=0.85, adaptive_speed=True,
                         solid=True, cones=cone, avoid_on=True, overtake_on=True,
                         max_time=20.0, **sim2d.CAR_LIKE)
    print('\n', sim2d.summary(log))
    assert log['laps'] == 1 and not log['contact'].any()
    assert (log['mode'] == avoid.AVOID).any() and (log['mode'] != overtake.PASS).all()
