"""
Demo 3's stack: pure pursuit + gap follow + overtaking, kept free of ROS so it can be tested.

The two scan-driven modules run on every scan, one on top of the other:
  overtake.Overtaker - the other car (a moving object on the raceline): TRACK / FOLLOW / PASS,
                       the line pure pursuit follows (a passing lane, moved out gradually) and
                       a speed cap.
  avoid.Driver       - everything else that isn't in the map (a cone, a box, a parked car):
                       TRACK / AVOID with gap follow, as in demo 2, and backing up when stuck.

Who reacts to what:
  - The object the overtaker is following (from its first sighting, before its speed is known)
    is left out of the Driver's obstacle search and brake (car_beams), so gap follow never grabs
    the other car; while avoiding, gap follow's arcs still see the whole scan.
  - An object ahead whose speed, once known, never reached static_speed (a cone) is handed off:
    the overtaker drops it and doesn't take it again (hand_off), so the Driver sees it.
  - Driver in AVOID: gap follow drives (capped by the overtaker's speed cap too). Otherwise the
    overtaker's mode, line and cap, with pure pursuit driving.
  - Brake: either module's. Stuck: only the Driver backs up (the overtaker's own back-up is
    turned off here, so the two never both act).

Mode out: avoid.AVOID (1) while gap follow drives, else the overtaker's TRACK 0 / FOLLOW 2 /
PASS 3. Known limit: a pass doesn't check its lane for cones (demo 3 has only the other car).
"""

import math

import numpy as np

from fwc_controller import avoid


class Layered:
    """Driver (gap follow) + Overtaker (passing lanes) on one scan. See the module docstring."""

    def __init__(self, driver, overtaker, beam_pad=2):
        self.driver = driver
        self.overtaker = overtaker
        self.beam_pad = beam_pad      # beams either side of the other car also left out
        overtaker.hand_off = True
        overtaker.p['stuck_time'] = math.inf      # the Driver backs up, not the overtaker
        self.mode = avoid.TRACK
        self.braking = False
        self.reason = ''

    @property
    def switches(self):
        return self.driver.switches + self.overtaker.switches

    @property
    def recoveries(self):
        return self.driver.recoveries

    def car_beams(self, n):
        beams = self.overtaker.car_beams
        if not len(beams):
            return beams
        pad = np.arange(-self.beam_pad, self.beam_pad + 1)
        out = (np.asarray(beams, dtype=int)[:, None] + pad[None, :]).ravel()
        return np.unique(out[(out >= 0) & (out < n)])

    def step(self, t, pose, index, speed, ranges, angle_min, inc, steering=0.0, goal=None,
             track_speed=None):
        """One scan. Same arguments as avoid.Driver.step (track_speed = pure pursuit's speed
        command). Returns (mode, command, obstacle points): command = gap follow's (steering,
        speed) in AVOID, else None (pure pursuit drives the overtaker's line, self.overtaker
        .target, at most self.overtaker.cap). Sets self.braking and self.reason."""
        ot, dr = self.overtaker, self.driver
        before = (dr.reason, ot.reason)
        ot_mode, _, cap = ot.step(t, pose, index, speed, ranges, angle_min, inc, steering)
        limit = track_speed
        if cap is not None:
            limit = cap if limit is None else min(limit, cap)
        mode, command, points = dr.step(t, pose, index, speed, ranges, angle_min, inc, steering,
                                        goal, limit, car_beams=self.car_beams(len(ranges)))
        if mode == avoid.AVOID:
            self.mode = avoid.AVOID
        else:
            self.mode, command = ot_mode, None
        self.braking = dr.braking or ot.braking
        if dr.reason != before[0]:
            self.reason = dr.reason
        elif ot.reason != before[1]:
            self.reason = ot.reason
        return self.mode, command, points
