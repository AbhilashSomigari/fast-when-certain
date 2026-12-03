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
        assert (speeds <= ot.lines[0][2] + 1e-9).all()              # never faster than the line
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
    s0 = 9.0                                   # start of the top straight, left lane is wide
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
    # merging right in front of it, then slower in the next bend (the hairpin after the top
    # straight): the merge check sees it coming from behind
    opp_state(ot, -1.0, 2.0)
    assert ot.simulate(13.5, 2.0, 0.0, 0, 2.0, 13.5 - 1.0)[0]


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
