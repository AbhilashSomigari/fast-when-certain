#!/usr/bin/env python3
"""
The three course demos, 10 laps each, in the 2D sim on the class track (not a pytest file).

  demo 1  path tracking: no obstacles
  demo 2  random static obstacles: --layouts random layouts of 4 cones (0.28 m) on the raceline
  demo 3  overtaking: a slower car on the raceline that doesn't react (steady 0.5 and 0.8 m/s,
          and 0.8 m/s swaying +-0.1 m like a joystick driver)

Usage:
  ~/fwc-venv/bin/python tests/demo_sim.py --speed 0.3 --laps 10 --layouts 20 [--json out.json]

Per run: laps done, contact episodes (lap distance s, mode), stalls (standing still > 2 s after
the start), reverse recoveries, AVOID/FOLLOW switches, overtakes, and the worst distance from
the raceline within 2 s of going back to TRACK.
"""

import argparse
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim2d  # noqa: E402

OPPONENTS = [
    {'speed': 0.5, 'ahead': 3.0},
    {'speed': 0.8, 'ahead': 3.0},
    {'speed': 0.8, 'ahead': 3.0, 'wobble': 0.1},
]


def episodes(flags):
    """Indices where a run of True starts."""
    return np.flatnonzero(np.diff(np.r_[0, np.asarray(flags, dtype=int)]) == 1)


def returns(log, settle=2.0):
    t, m = log['t'], log['mode']
    out = []
    for i in np.flatnonzero(np.diff(m) == -1):
        w = (t > t[i]) & (t < t[i] + settle)
        if w.any():
            out.append(float(log['offset'][w].min()))
    return out


def stalls(log, still=2.0):
    """Lap distances where the car stood still for more than `still` s (after the start)."""
    t, v = log['t'], np.abs(log['speed'])
    out, since = [], None
    for k in range(len(t)):
        if v[k] < 0.01 and t[k] > 2.0:
            since = t[k] if since is None else since
            if t[k] - since > still and (not out or out[-1][1] != since):
                out.append((k, since))
        else:
            since = None
    return [k for k, _ in out]


def run(job):
    demo, arg, speed, laps = job
    track = sim2d.World('track')
    _, ctl = sim2d.experiment_params()
    path, _ = sim2d.load_path('track', ctl)
    lap_len = len(path) * float(np.mean(np.hypot(*np.diff(path, axis=0).T)))
    kw = dict(laps=laps, speed_scale=speed, avoid_on=True, adaptive_speed=True)
    if demo == 1:
        kw['seed'] = arg
    elif demo == 2:
        kw['cones'] = sim2d.random_cones(path, 4, arg)
    else:
        kw['opponent'] = OPPONENTS[arg]
    # time limit: twice the clean-lap time, so a stall shows up as missing laps
    kw['max_time'] = laps * lap_len / (0.25 * speed * ctl['max_speed']) + 30
    log = sim2d.run_laps(track, 'track', **kw)
    s = log['progress'] % lap_len
    out = {
        'demo': demo,
        'case': (arg if demo != 3 else
                 '%.1f m/s%s' % (OPPONENTS[arg]['speed'],
                                 ', sway %.1f m' % OPPONENTS[arg]['wobble']
                                 if 'wobble' in OPPONENTS[arg] else '')),
        'laps': int(log['laps']),
        'time': round(float(log['t'][-1]), 1),
        'contacts': [(round(float(s[i]), 1), int(log['mode'][i]))
                     for i in episodes(log['contact'])],
        'stalls': [round(float(s[i]), 1) for i in stalls(log)],
        'recoveries': int(log.get('recoveries', 0)),
        'switches': int(log['switches']),
        'back_on_line_max': round(max(returns(log), default=0.0), 2),
    }
    if demo == 2:
        out['cones_s'] = sorted(
            round(float(np.argmin(np.hypot(*(path - np.asarray(c[:2])).T))) * lap_len / len(path),
                  1) for c in kw['cones'])
    if demo == 3:
        lead = log['progress'] - log['opp_progress']
        out['overtakes'] = int(lead[-1] // lap_len) + 1 if lead[-1] > 0 else 0
    out['clean'] = out['laps'] == laps and not out['contacts'] and not out['stalls']
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--laps', type=int, default=10)
    ap.add_argument('--layouts', type=int, default=20)
    ap.add_argument('--demos', default='123')
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument('--json')
    a = ap.parse_args()
    jobs = []
    if '1' in a.demos:
        jobs += [(1, seed, a.speed, a.laps) for seed in range(3)]
    if '3' in a.demos:
        jobs += [(3, k, a.speed, a.laps) for k in range(len(OPPONENTS))]
    if '2' in a.demos:
        jobs += [(2, seed, a.speed, a.laps) for seed in range(a.layouts)]
    with Pool(a.jobs) as pool:
        results = pool.map(run, jobs)
    for demo in (1, 2, 3):
        rows = [r for r in results if r['demo'] == demo]
        if not rows:
            continue
        print('\nDemo %d: %d/%d clean (speed_scale %.2f, %d laps)'
              % (demo, sum(r['clean'] for r in rows), len(rows), a.speed, a.laps))
        for r in rows:
            extra = ''
            if demo == 2:
                extra = ' cones at %s' % r['cones_s']
            if demo == 3:
                extra = ' overtakes %d' % r['overtakes']
            print('  %-20s %s laps %2d  t %6.1f  contacts %-22s stalls %-12s recov %d  '
                  'switches %3d  back %.2f%s'
                  % (r['case'], 'OK ' if r['clean'] else 'BAD', r['laps'], r['time'],
                     r['contacts'][:3], r['stalls'][:3], r['recoveries'], r['switches'],
                     r['back_on_line_max'], extra))
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(results, f, indent=1)


if __name__ == '__main__':
    main()
