# Course demos

Three demos, 10 laps each, on the class track:

| # | Requirement | How the code meets it | Launch |
|---|---|---|---|
| 1 | 10 laps without crashing, showing path tracking | Pure pursuit on the recorded raceline (`pure_pursuit.py`), confidence-aware speed (`config:=both`). With nothing off the map, avoidance stays in TRACK. | `experiment_launch.py config:=both speed_scale:=<s>` |
| 2 | 10 laps avoiding static objects placed randomly on the track | Scan points that aren't on a map wall, inside a corridor along the raceline ahead → AVOID: guided follow-the-gap passes on the side with room → TRACK once the corridor is clear (`avoid.py`, `gap_follow.py`) | same |
| 3 | 10 laps overtaking a slower car whenever it is caught (now: a steady ~2 m/s car), then back to stable path tracking | `overtake.py` (D-019): the other car is tracked along the raceline. FOLLOW keeps a gap while waiting on a passing lane. PASS starts only when a 4 s simulation says the pass and the merge after it are safe, then pure pursuit follows the lane and comes back to the raceline. TTC brakes (closing speed for the other car). | `... demo:=3` |

Recording names, the failure rule and the run table are in [run_log.md](run_log.md).

## Evidence

### Simulation (2D, `tests/sim2d.py`, class track = `Class_map` + `data.csv`, `config` both, avoid on)

Reproduce: `~/fwc-venv/bin/python tests/demo_sim.py --speed 0.3 --laps 10 --layouts 20`.

- Cones: 4 per layout, 0.28 m across, centred on the raceline at random places, ≥ 1.5 m apart (the worst case: on the line).
- The other car follows the raceline blindly and never reacts to ours.
- "Clean" means 10 laps with no contact and no stall (standing still for more than 2 s).

**Demo speed `speed_scale` 0.3 (0.45–1.5 m/s), 2026-11-30, before → after the fixes (D-011…D-013):**

| Demo | Before (original code) | After |
|---|---|---|
| 1 path tracking (3 seeds) | 3/3 clean | 3/3 clean, 0 mode switches, 20.2 s per lap |
| 2 random cones | 1/12 clean, 2/12 finished 10 laps | **8/20 clean, 13/20 finished 10 laps** |
| 3 steady 0.5 m/s car | clean, 5 overtakes | clean, 5 overtakes, back within 0.01 m of the line |
| 3 0.8 m/s car (steady / swaying) | contacts | contacts, 0 overtakes: at speed 0.3 ours is not faster than 0.8 m/s |

**After car session 1, 2026-12-01 (D-014…D-016), solid walls and cones** (the car stops at them instead of driving through; `demo_sim.py` default now), speed_scale 0.3, 3 laps per layout, same layouts for both columns:

| Layout | Before (Nov 30 code) | After |
|---|---|---|
| clean laps (3 seeds) | 3/3 clean | 3/3 clean, 0 switches |
| one cone mid-straight after each bend (4 layouts, like S1) | 4/4 clean | 4/4 clean |
| chicane: 2 cones ±0.3 m off the line, 0.8 / 1.0 / 1.2 / 1.6 m apart, both straights (8) | 3/8 clean (stuck at walls, 0 laps in 3) | **8/8 clean** |
| wall strips 0.15 / 0.25 / 0.3 m out of the mapped wall (3) | false switches 0 / 0 / 14 | 0 / 0 / 8 (no contacts) |
| random 4 cones on the line (10) | 4/10 clean, 24/30 laps | 5/10 clean, 24/30 laps |

Reproduce: `~/fwc-venv/bin/python tests/demo_sim.py --laps 3 --layouts 10 --kinds clean,straights,chicane,strips,random`.
Random-cone failures, before and after alike, are cones right on the line at the left hairpin exit (lap 17–19.8 m) or just after the right bend (lap ~8 m). The car now backs up there and tries again (D-014), but often can't get round. The wall strips that still trigger are at the hairpin, where only short pieces of a misplaced wall are off the map.

**Top speed ≥ 2 m/s, 2026-12-02 (D-017): car-like sim** (`sim2d.CAR_LIKE`: 0.1 s latency, servo 6 rad/s, grip 3 m/s²; walls and cones solid), 3 laps per layout. Same layouts, Nov 30 profile at speed_scale 0.3 vs the new profile at 1.0:

| Layout | Old profile @0.3 (top 1.5 m/s) | New profile @1.0 (top 2.4 m/s) |
|---|---|---|
| clean laps | — | 3/3 clean, 2.4 m/s on both straights, ≤ 0.07 m off the line, ~10.4 s per lap |
| chicane (8) | 7/8 clean | 7/8 clean |
| random 4 cones (6) | 4/6 clean | 4/6 clean |
| other car 0.5 m/s | clean | clean, 2 overtakes in 3 laps |
| other car 0.8 m/s (steady / swaying) | contacts | contacts |

The old profile at 1.0 hits walls in this sim (9–18 contacts in 2 laps), as on the car. The new profile at 1.0 stays clean with grip down to 2.2 m/s² or latency up to 0.25 s.
Reproduce: `~/fwc-venv/bin/python tests/demo_sim.py --laps 3 --layouts 6 --kinds clean,chicane,random,opponent`.

**Demo 3 against faster cars, 2026-12-03 (D-019, `overtake.py`, passing lanes):** car-like sim, 3 laps, the other car starts 3 m ahead, drives a steady speed along the raceline (bends included) and never reacts. "Overtakes" = how many times we got past it and stayed past.

| Other car | scale 1.0 (2.4 m/s straights, grip 3) | scale 1.5 (3.6 m/s straights, grip 6) |
|---|---|---|
| 1.0 m/s | clean, 1 overtake, back within 0.01 m of the line | clean, 2 overtakes |
| 1.5 m/s | clean, 0 (follows it: our bends aren't faster) | clean, 1 overtake |
| 2.0 m/s | clean, 0 (never catches it: our lap averages ~1.9 m/s) | clean, 0 (catches it, 1 try, no pass fits) |
| 2.0 m/s, sway ±0.1 m | clean, 0 | clean, 0 (3 tries given up safely) |
| 2.0 m/s on a line 0.2 m left | clean, 0 | clean, **1 overtake** |

All 10 runs: no contact with the other car or the walls. Offline, on the real session 2 scans:
- demo 1 (no car on the track): the overtaker never left TRACK, once acquisition was limited to 4 m ahead and objects ≤ 0.7 m seen 3 scans in a row (before that, pieces of wall 4–6 m ahead near the hairpin gave short FOLLOWs);
- demo 2: the cones are measured as standing still (median 0.00 m/s);
- `step()` takes 0.3–1.4 ms on the Mac (the gap-follow driver: 2–14 ms). Reproduce: `~/fwc-venv/bin/python tests/demo_sim.py --kinds opponent --laps 3 --speed 1.0` and `... --speed 1.5 --car 0.1,6,6`. Grip 6 is a guess: a car holding 2 m/s through the hairpin (R ≈ 0.75 m) needs ~5.3 m/s².

Where demo 2 still fails:

- 10 of the 12 failing layouts have a cone at lap distance 16.2–19.2 m. That's the left hairpin exit and the 1.4 m wide straight after it, where the raceline runs 0.55 m from the wall. A cone on the line just after a bend tighter than ~1 m radius leaves no comfortable pass: the inside needs a turn tighter than the car's ~0.74 m minimum radius, and the outside leaves ~5–10 cm each side.
- Of the 10 layouts with no cone in that zone, 8 are clean. The other two touched a wall at a cone just after the right-end bend (s 9.5) and on the top straight (s 12.3).

Unit and closed-loop tests (`pytest tests`, 2026-11-30, final code): 54 passed, 1 xfailed, flake8 clean. The overtake test passes now. `test_static_boxes[7]` is
marked as a known limit: a 0.3 m box turned ~0.4 rad at lap 19.1 m, in the 1.5 m straight before the start, leaves ~9 cm each side.

<details><summary>Earlier check at speed_scale 0.5, original code (2026-11-30 morning)</summary>

Demo 1 2/2 clean. Demo 2 2/12 clean (9 of 10 failures stuck for good in front of a cone in the
16–20 m zone). Demo 3: 0.5 m/s clean, 0.8 m/s 1 contact, ±0.1 m sway 13 contacts.
</details>

### Car

**Session 2 (Dec 2), `speed_scale` 0.3, Nov profile, `config:=both`** (bags reviewed Dec 3; wall touches are not in the bags):

| Bag | Laps in bag | Lap time | Off the line | Speed commanded | Mode switches |
|---|---|---|---|---|---|
| `demo1_track_both_s0.3` | 9 full (+ part) | 22.4–23.0 s | mean 0.09 m, max 0.35 m | median 0.80, max 0.96 m/s | none (no false AVOID) |
| `demo2_cones_both_s0.3` | 9 full | 30.5 s (one back-up), then 24.2–24.7 s | mean 0.22 m, max 0.75 m | median 0.80, max 0.93 m/s | 4 AVOID stretches per lap, at the same 4 places every lap (one per cone), 2.4–4.3 s each |

- The speed was held at `conf_min_speed` 0.8 m/s the whole time: confidence stayed 0, because the car's inlier ratio (~0.6) is below the sim threshold 0.7. Fixed with car thresholds and short beams left out (D-018).
- Two particle filters ran during demo 1 (an old launch left running). The controller got poses from both, up to 0.7 m apart on the top straight. It still drove the laps. The runbook now checks `ros2 node list` first.
- The filter ran at 21 Hz with cones (avoid on), and the controller handled ~26 of the 40 scans per second.

## Known limits

- **A cone on the raceline just after a tight bend** (left hairpin exit, lap 16.2–19.2 m; just
  after the right-end bend, lap ~7.5–9.5 m) can end in a wall touch or repeated back-ups. If the
  layout is up to you, keep cones out of those spots, or slightly off the line there.
- **Backing up needs reverse** through the joystick mux and VESC (check on the car first; the car
  guide has the command). With `stuck_time: 999`, the car never backs up.
- **A steady 2 m/s car can rarely be passed on this track** (demo 3, `overtake.py`, D-019). The lanes
  have room for two cars side by side on only ~7 m each side, and there is none round the hairpin.
  At `speed_scale` 1.0 our lap averages ~1.9 m/s, so we never catch it. A pass fits only when it
  starts at the beginning of the top straight with ~3.6 m/s straights (scale 1.5, ~5.5 m/s² of grip).
  Otherwise the car follows it without contact.
- The 2D sim is idealized: a perfect lidar, no wheel slip, a filter with 500 particles (the car uses 2000), and SLAM
  gaps in the map count as open space.
