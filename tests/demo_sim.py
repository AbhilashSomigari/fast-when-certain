#!/usr/bin/env python3
"""
The three course demos, 10 laps each, in the 2D sim on the class track (not a pytest file).

  demo 1  path tracking, pure pursuit only (no avoid, no overtake): no obstacles
  demo 2  pure pursuit + gap follow (avoid): --layouts random layouts of 4 cones (0.28 m) on
          the raceline
  demo 3  pure pursuit + gap follow + overtaking (layered.py): another car on the raceline that
          doesn't react, at a steady ~1.0 m/s (the classmate's speed: started 2-14 m ahead,
          swaying +-0.1 m, on a line 0.2 m to either side), and 1.5 / 2.0 m/s (no contact is
          what counts there). opponent_cone: the 1.0 m/s car plus one cone (information only).

Layouts (--kinds): clean (demo 1), strips (demo 1 with wall strips the map doesn't have:
a wall not where the map has it), straights (one cone mid-straight after each bend), chicane
(two cones 0.8-1.6 m apart on opposite sides of the line, on both straights), random (demo 2),
opponent (demo 3). Walls and cones are solid (the car stops at them) unless --no-solid.

Usage:
  ~/fwc-venv/bin/python tests/demo_sim.py --speed 1.0 --laps 10 --layouts 20 [--json out.json]
      [--ideal]  (default: car-like sim, sim2d.CAR_LIKE)
      [--kinds chicane,straights] [--set max_offset=0.55]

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
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim2d  # noqa: E402

OPPONENTS = [
    {'speed': 1.0, 'ahead': 3.0},
    {'speed': 1.0, 'ahead': 2.0},
    {'speed': 1.0, 'ahead': 6.0},
    {'speed': 1.0, 'ahead': 10.0},
    {'speed': 1.0, 'ahead': 14.0},
    {'speed': 1.0, 'ahead': 3.0, 'wobble': 0.1},
    {'speed': 1.0, 'ahead': 3.0, 'offset': 0.2},
    {'speed': 1.0, 'ahead': 3.0, 'offset': -0.2},
    {'speed': 1.5, 'ahead': 3.0},
    {'speed': 2.0, 'ahead': 3.0},
]
# opponent_cone: the 1.0 m/s car and one cone beside the raceline (s, lateral): the sim's other
# car drives the raceline and doesn't avoid cones, so a cone on the line would be inside it
OPPONENT_CONES = [(11.0, 0.45), (1.5, -0.45)]


def episodes(flags):
    """Indices where a run of True starts."""
    return np.flatnonzero(np.diff(np.r_[0, np.asarray(flags, dtype=int)]) == 1)


def returns(log, settle=2.0):
    t, m = log['t'], log['mode']
    out = []
    for i in np.flatnonzero((m[1:] == 0) & (m[:-1] != 0)):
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


# demo 2 layouts besides random cones (lap distance s along the raceline, m)
STRAIGHTS = [(1.5, 0.0), (2.5, 0.0), (2.5, 0.15), (2.5, -0.15)]     # (s on bottom, lateral)
CHICANES = [(g, f) for g in (0.8, 1.0, 1.2, 1.6) for f in (1, -1)]       # (gap, first cone's side)
STRIP_INSETS = [0.15, 0.3, 0.4]        # the raceline runs >= 0.6 m from the walls
STRIP_PLACES = [1.3, 4.4, 8.4, 10.4, 12.6]     # where the raceline runs closest to a wall


def layout(kind, arg, path, track):
    """(cones, boxes) for a demo 2 layout."""
    if kind == 'random':
        return sim2d.random_cones(path, 4, arg), []
    if kind == 'straights':
        # one cone mid-straight after each bend, like session 1 (bottom + top straight)
        s, lateral = STRAIGHTS[arg]
        return [sim2d.offset_point(path, s, lateral) + (0.14,),
                sim2d.offset_point(path, s + 9.0, -lateral) + (0.14,)], []
    if kind == 'chicane':
        gap, first = CHICANES[arg]
        return sim2d.chicane(path, 1.5, gap, first=first) + \
            sim2d.chicane(path, 10.5, gap, first=-first), []
    if kind == 'strips':
        return [], sim2d.wall_strips(track, path, STRIP_PLACES, inset=STRIP_INSETS[arg])
    return [], []


def run(job):
    kind, arg, speed, laps, solid, params, car = job
    track = sim2d.World('track')
    _, ctl = sim2d.experiment_params()
    path, _ = sim2d.load_path('track', ctl)
    lap_len = len(path) * float(np.mean(np.hypot(*np.diff(path, axis=0).T)))
    demo = 1 if kind in ('clean', 'strips') else 3 if kind.startswith('opponent') else 2
    kw = dict(laps=laps, speed_scale=speed, avoid_on=demo != 1, overtake_on=demo == 3,
              adaptive_speed=True, solid=solid, params=dict(params), **dict(car))
    if kind == 'clean':
        kw['seed'] = arg
    elif kind == 'opponent':
        kw['opponent'] = OPPONENTS[arg]
    elif kind == 'opponent_cone':
        kw['opponent'] = OPPONENTS[0]
        kw['cones'] = [sim2d.offset_point(path, *OPPONENT_CONES[arg]) + (0.14,)]
    else:
        kw['cones'], kw['boxes'] = layout(kind, arg, path, track)
    # time limit: twice the clean-lap time, so a stall shows up as missing laps
    kw['max_time'] = laps * lap_len / (0.25 * speed * ctl['max_speed']) + 30
    log = sim2d.run_laps(track, 'track', **kw)
    s = log['progress'] % lap_len
    m = log['mode']
    dt = np.diff(log['t'], prepend=0.0)
    starts = episodes(m == 1)
    ends = np.r_[np.flatnonzero(np.diff((m == 1).astype(int)) == -1) + 1, len(m)]
    longest = max((float(log['t'][min(e, len(m) - 1)] - log['t'][b]) for b in starts
                   for e in ends[ends > b][:1]), default=0.0)
    out = {
        'demo': demo,
        'kind': kind,
        'case': (OPPONENT_NAMES[arg] if kind == 'opponent' else '%s %d' % (kind, arg)),
        'avoid_episodes': int(len(starts)),
        'laps': int(log['laps']),
        'time': round(float(log['t'][-1]), 1),
        'contacts': [(round(float(s[i]), 1), int(m[i])) for i in episodes(log['contact'])],
        'stalls': [round(float(s[i]), 1) for i in stalls(log)],
        'recoveries': int(log.get('recoveries', 0)),
        'switches': int(log['switches']),
        'avoid_time': round(float(dt[m != 0].sum()), 1),
        'longest_avoid': round(longest, 1),
        'back_on_line_max': round(max(returns(log), default=0.0), 2),
        'top_speed': round(float(log['speed'].max()), 2),
    }
    if kw.get('cones'):
        out['cones_s'] = sorted(
            round(float(np.argmin(np.hypot(*(path - np.asarray(c[:2])).T))) * lap_len / len(path),
                  1) for c in kw['cones'])
    if kind.startswith('opponent'):
        lead = log['progress'] - log['opp_progress']
        out['overtakes'] = int(lead[-1] // lap_len) + 1 if lead[-1] > 0 else 0
        out['pass_tries'] = int(log.get('passes', 0))
    out['clean'] = out['laps'] == laps and not out['contacts'] and not out['stalls']
    return out


OPPONENT_NAMES = ['%.1f m/s%s%s' % (o['speed'],
                                    ', sway %.1f m' % o['wobble'] if 'wobble' in o else '',
                                    ', line %+.1f m' % o['offset'] if 'offset' in o else '')
                  for o in OPPONENTS]
KINDS = {'clean': 3, 'strips': len(STRIP_INSETS), 'straights': len(STRAIGHTS),
         'chicane': len(CHICANES), 'random': None, 'opponent': len(OPPONENTS),
         'opponent_cone': len(OPPONENT_CONES)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=1.0)
    ap.add_argument('--laps', type=int, default=10)
    ap.add_argument('--layouts', type=int, default=20, help='random cone layouts')
    ap.add_argument('--kinds', default='clean,strips,straights,chicane,random,opponent')
    ap.add_argument('--no-solid', action='store_true',
                    help='let the car drive through walls and cones (contacts only logged)')
    ap.add_argument('--ideal', action='store_true',
                    help='no latency, instant steering, unlimited grip (else sim2d.CAR_LIKE)')
    ap.add_argument('--car', metavar='LATENCY,STEER_RATE,GRIP',
                    help='car model instead of sim2d.CAR_LIKE, e.g. 0.1,6,3')
    ap.add_argument('--set', action='append', default=[], metavar='KEY=VALUE',
                    help='controller parameter to change, e.g. --set max_offset=0.55')
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument('--json')
    a = ap.parse_args()
    params = []
    for kv in a.set:
        k, v = kv.split('=', 1)
        params.append((k, yaml.safe_load(v)))
    car = {} if a.ideal else dict(sim2d.CAR_LIKE)
    if a.car:
        car = dict(zip(('latency', 'steer_rate', 'grip'), map(float, a.car.split(','))))
    jobs = []
    for kind in a.kinds.split(','):
        n = KINDS[kind] if KINDS[kind] is not None else a.layouts
        jobs += [(kind, i, a.speed, a.laps, not a.no_solid, tuple(params), tuple(car.items()))
                 for i in range(n)]
    with Pool(a.jobs) as pool:
        results = pool.map(run, jobs)
    for kind in a.kinds.split(','):
        rows = [r for r in results if r['kind'] == kind]
        print('\n%s: %d/%d clean (speed_scale %.2f, %d laps%s%s)'
              % (kind, sum(r['clean'] for r in rows), len(rows), a.speed, a.laps,
                 '' if not a.no_solid else ', walls not solid',
                 ', car: %s' % (car or 'ideal')))
        for r in rows:
            extra = ''
            if 'cones_s' in r:
                extra = ' cones at %s' % r['cones_s']
            if 'overtakes' in r:
                extra = ' overtakes %d (tries %d), AVOID episodes %d' % (
                    r['overtakes'], r['pass_tries'], r['avoid_episodes'])
            print('  %-20s %s laps %2d  t %6.1f  contacts %-22s stalls %-12s recov %d  '
                  'switches %3d  avoid %5.1f s (longest %4.1f)  back %.2f  vmax %.2f%s'
                  % (r['case'], 'OK ' if r['clean'] else 'BAD', r['laps'], r['time'],
                     r['contacts'][:3], r['stalls'][:3], r['recoveries'], r['switches'],
                     r['avoid_time'], r['longest_avoid'], r['back_on_line_max'],
                     r['top_speed'], extra))
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(results, f, indent=1)


if __name__ == '__main__':
    main()
