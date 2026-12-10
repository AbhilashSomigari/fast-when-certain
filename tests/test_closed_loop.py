"""Closed loop in the 2D simulator: filter + confidence + pure pursuit driving the car.

Each test prints a summary line (run pytest with -s to see them). About 4 minutes in all.
"""

import numpy as np
import pytest

import sim2d


@pytest.fixture(scope='module')
def track():
    return sim2d.World('track')


def after(log, t0):
    return log['t'] >= t0


def lap_times(log):
    ends = log['t'][np.flatnonzero(np.diff(log['lap']) > 0) + 1]
    return np.diff(np.concatenate([[0.0], ends]))


def sideways(log):
    h = log['true'][:, 2]
    d = log['pose'][:, :2] - log['true'][:, :2]
    return np.abs(-np.sin(h) * d[:, 0] + np.cos(h) * d[:, 1])


def test_baseline_laps_class_track(track):
    log = sim2d.run_laps(track, 'track', laps=3)
    print('\n', sim2d.summary(log))
    settled = after(log, 2.0)
    assert log['laps'] == 3
    assert log['err'][settled].mean() < 0.08
    assert log['err'][settled].max() < 0.3
    assert log['offset'].max() < 0.3
    assert log['clearance'].min() > 0.2


def test_baseline_lap_levine():
    # speed_scale 1.0 (top 2.4 m/s): levine's corridors are longer than the 10 m lidar range,
    # so the pose may slide along them, the more the longer the car is in them (at 0.6 of
    # the Dec 2 profile one seed in four loses it); what steering needs is the sideways error
    log = sim2d.run_laps(sim2d.World('levine'), 'levine', laps=1, speed_scale=1.0)
    print('\n', sim2d.summary(log))
    assert log['laps'] == 1
    assert sideways(log).max() < 0.2
    assert log['offset'].max() < 0.3
    assert log['clearance'].min() > 0.2


def test_pose_reset_mid_lap(track):
    # a new 2D Pose Estimate 0.4 m / 0.3 rad off, e.g. after a takeover
    log = sim2d.run_laps(track, 'track', laps=2, events=[(5.0, 'reset', (0.4, -0.3, 0.3))])
    print('\n', sim2d.summary(log))
    back = after(log, 7.0)
    assert log['laps'] == 2
    assert log['err'][back].max() < 0.2
    assert log['offset'].max() < 0.4
    assert log['clearance'].min() > 0.2


def test_noise_does_not_lower_confidence(track):
    logs = {k: sim2d.run_laps(track, 'track', laps=1, adaptive_speed=True, noise_speed_gain=k)
            for k in (0.0, 0.5)}
    for k, log in logs.items():
        print('\n k=%.1f' % k, sim2d.summary(log))
    settled = {k: after(log, 3.0) for k, log in logs.items()}
    inlier = {k: logs[k]['inlier'][settled[k]].mean() for k in logs}
    conf = {k: logs[k]['confidence'][settled[k]].mean() for k in logs}
    spread = {k: logs[k]['spread'][settled[k]].mean() for k in logs}
    assert abs(inlier[0.5] - inlier[0.0]) < 0.02
    assert conf[0.0] > 0.9 and conf[0.5] > 0.9
    # the old signal: the injected noise widens the cloud by itself
    assert spread[0.5] > 1.1 * spread[0.0]


def test_kidnap_slows_down_then_recovers(track):
    # the real car jumps 0.8 m and the filter isn't told; on this small track it finds the
    # car again by itself within about a second
    _, ctl = sim2d.experiment_params()
    log = sim2d.run_laps(track, 'track', laps=1, adaptive_speed=True, max_time=10.0,
                         events=[(5.0, 'kidnap', (0.8, 0.0, 0.0))])
    print('\n', sim2d.summary(log))
    t = log['t']
    lost = (t > 5.0) & (t < 5.5)
    assert log['confidence'][(t > 4.0) & (t < 5.0)].min() > 0.9
    assert log['confidence'][lost].min() < 0.3
    assert log['command'][lost].min() < ctl['conf_min_speed'] + 0.4
    assert log['confidence'][t > 8.0].min() > 0.9
    assert log['err'][t > 8.0].max() < 0.2


def test_lidar_occlusion_slows_down(track):
    _, ctl = sim2d.experiment_params()
    # t 2 s = the first straight (s ~2.5); on the Dec 9 track t 5 s is inside the first tight
    # loop, where 1.5 s blind loses the pose (no scan to correct the odometry in the bend)
    log = sim2d.run_laps(track, 'track', laps=1, adaptive_speed=True, max_time=12.0,
                         events=[(2.0, 'occlude', 1.5)])
    print('\n', sim2d.summary(log))
    t = log['t']
    assert log['confidence'][(t > 2.5) & (t < 3.5)].max() < 0.3
    assert log['command'][(t > 2.5) & (t < 3.5)].max() < ctl['conf_min_speed'] + 0.3
    assert log['confidence'][t > 5.0].min() > 0.9
    assert log['clearance'].min() > 0.2


def test_adaptive_speed_costs_nothing_when_sure(track):
    times = {}
    for adaptive in (False, True):
        log = sim2d.run_laps(track, 'track', laps=2, adaptive_speed=adaptive)
        print('\n adaptive=%s' % adaptive, sim2d.summary(log), ' laps', np.round(lap_times(log), 2))
        times[adaptive] = lap_times(log)[1]          # lap 2: past the start ramp
    assert times[True] < 1.02 * times[False]


def test_reaches_2_m_s_on_a_car_like_sim(track):
    """The course requirement: top speed >= 2 m/s, on a sim with the real car's latency,
    servo speed and grip (sim2d.CAR_LIKE, calibrated so the Nov 30 profile hits a wall at
    speed_scale 1.0 as on the car): speed_scale 1.0 reaches 2 m/s on both straights, clean."""
    log = sim2d.run_laps(track, 'track', laps=2, speed_scale=1.0, adaptive_speed=True,
                         avoid_on=True, solid=True, **sim2d.CAR_LIKE)
    s = log['progress'] % 20.2
    print('\n', sim2d.summary(log))
    assert log['laps'] == 2 and not log['contact'].any() and log['switches'] == 0
    assert log['speed'][(s > 0.0) & (s < 4.8)].max() >= 2.0        # bottom straight
    assert log['speed'][(s > 8.4) & (s < 14.6)].max() >= 2.0       # top straight
    assert log['offset'].max() < 0.3 and log['clearance'].min() > 0.2
