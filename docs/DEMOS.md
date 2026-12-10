# Course demos

Three demos, 10 laps each, on the class track:

| # | Requirement | How the code meets it | Launch |
|---|---|---|---|
| 1 | 10 laps without crashing, showing path tracking | **Pure pursuit only** (D-023): the recorded raceline (`pure_pursuit.py`), confidence-aware speed (`config:=both`). No avoidance runs. | `experiment_launch.py config:=both speed_scale:=0.85 demo:=1` |
| 2 | 10 laps avoiding static objects placed randomly on the track | **Pure pursuit + gap follow:** scan points that aren't on a map wall, inside a corridor along the raceline ahead → AVOID: guided follow-the-gap passes on the side with room → TRACK once the corridor is clear (`avoid.py`, `gap_follow.py`) | `... demo:=2` |
| 3 | 10 laps overtaking a slower car (classmate, ~1.0 m/s) whenever it is caught, then back to stable path tracking | **Pure pursuit + gap follow + overtaking, layered** (`layered.py`, D-023): `overtake.py` (D-019) tracks the other car along the raceline; FOLLOW keeps a gap while waiting on a passing lane; PASS starts only when a 4 s simulation says the pass and the merge after it are safe, then pure pursuit follows the lane back to the raceline. Gap follow handles anything that stands still and backs up when stuck; it ignores the other car. TTC brakes. | `... demo:=3` |

Recording names, the failure rule and the run table are in [run_log.md](run_log.md).

## Evidence

### Simulation on the re-mapped track (Dec 9, D-022), `speed_scale` 0.85, 10 laps

`tests/demo_sim.py --speed 0.85 --laps 10 --layouts 12`, car-like sim (0.1 s latency, 6 rad/s steering, 3 m/s² grip), solid walls and cones, `config` both. Cones 0.28 m across on the raceline. The sim's other car drives the raceline at a steady speed and never reacts to ours.

| Demo | Case | Result | Notes |
|---|---|---|---|
| 1 | clean, 3 seeds | **3/3 clean** | top 2.04 m/s, 0 mode switches, ~11.4 s/lap |
| 1 | walls 0.15 / 0.3 / 0.4 m out from where the map has them | **3/3 clean** | |
| 2 | one cone mid-straight on each straight | **4/4 clean** | each AVOID ≤ 4.0 s, back within 0.02 m |
| 2 | chicanes (2 cones on opposite sides, on each straight) | **5/8 clean** | cones ≥ 1.2 m apart: 4/4 clean; 1.0 m: 1 of 2; 0.8 m: 0 of 2 |
| 2 | random, 4 cones | **9/12 clean** | failures: cone at s 8.7 / 8.8 (first loop exit, stuck at s 9.1–9.2), cone at s 18.2 (second loop exit) |
| 3 | 1.0 m/s car: start 2–14 m ahead, sway ±0.1 m, line ±0.2 m (8 runs) | **8/8: 0 contacts, 0 AVOID** | 2–4 overtakes per run; back within 0.05 m of the line after a pass (0.19–0.42 m within 2 s when the other car drives 0.2 m off the line) |
| 3 | 1.5 m/s car | 0 contacts | followed, 0 passes |
| 3 | 2.0 m/s car | 2 contacts, **both the sim car running into our back** | it is a lap ahead and 0.6 m behind us in the loop (it drives 2.0 m/s through the bend and never brakes); a real driver would brake |
| 3 + cone (information only) | 1.0 m/s car and a cone 0.45 m beside the line | 0/2 | the passing lane runs through the cone (no cone check during a pass, D-023); demo 3 has no cones |

**Speed-scale sweep on the re-mapped track (2026-12-10):** same car-like sim, 5 laps per run (0.85 = the 10-lap table above). Reproduce: `~/fwc-venv/bin/python tests/demo_sim.py --speed S --laps 5 --layouts 6 --kinds clean,straights,random,opponent`.

| `speed_scale` | top speed | lap | demo 1 clean | demo 2 straights | demo 2 random | demo 3, 1.0 m/s car: clean / passes | 1.5 and 2.0 m/s cars |
|---|---|---|---|---|---|---|---|
| 0.6 | 1.44 m/s | 16.0 s | 3/3 | 4/4 | 5/6 (cone at s 8.8) | 8/8 / 0 (we aren't faster through the bends) | contacts (they're faster than us and never brake) |
| 0.85 | 2.04 m/s | 11.4 s | 3/3 | 4/4 | 9/12 | 8/8 / 2–4 | 1.5: no contact, no pass; 2.0: runs into us |
| 1.0 | 2.40 m/s | 9.9 s | 3/3 | 4/4 | 4/6 (cones at s 8.8 / 18.2) | 8/8 / 2–3 | both followed, no contact, no pass |
| 1.25 | 3.00 m/s | 8.3 s | 3/3 | 4/4 | 3/6 (contacts at s 8.1 / 18.0 / 9.2) | 6/8 / 2–3 (contacts at s 8.0 / 17.8, in PASS) | contacts at s ~8 / ~17.7 |

All failures are at the two loop exits (s ~8–9.2 and ~17.6–18.5). 0.85 is the setting with the best mix: passes the 1.0 m/s car and keeps the most cone layouts clean.

Top speed 2.04 m/s in every demo. Demo 2 runs: 18 of 24 clean; random layouts 75 % (old track at 0.85, 3 laps: 4/6).

### Simulation, old track, Dec 8 and before

### Simulation (2D, `tests/sim2d.py`, old class track = `Class_map` + `data.csv`, `config` both, avoid on)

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

Updated the same day with lanes on their own speed profile (`ot_lane_own_speed`, D-020); the old numbers (lanes capped at the raceline's speed) are in brackets where they differ.

| Other car | scale 1.0 (2.4 m/s straights, grip 3) | scale 1.25 (3.0 m/s, grip 4.5) | scale 1.5 (3.6 m/s, grip 6) |
|---|---|---|---|
| 1.0 m/s | clean, 2 overtakes [1], back within 0.01 m | clean, 2 overtakes | clean, 2 overtakes |
| 1.5 m/s | clean, 0 (follows it: our bends aren't faster) | clean, **1 overtake** [0] | clean, 1 overtake |
| 2.0 m/s | clean, 0 (never catches it: our lap averages ~1.9 m/s) | clean, 0 | clean, **1 overtake** [0], round the right-hand end on the outside lane (s 2.3 → 11.2) |
| 2.0 m/s, sway ±0.1 m | clean, 0 | clean, 0 | clean, 0 (5 tries given up safely) |
| 2.0 m/s on a line 0.2 m left | clean, 0 | clean, 0 | clean, 1 overtake |

All 15 runs: no contact with the other car or the walls. Scale 1.25: `--speed 1.25 --car 0.1,6,4.5`. Offline, on the real session 2 scans:
- demo 1 (no car on the track): the overtaker never left TRACK, once acquisition was limited to 4 m ahead and objects ≤ 0.7 m seen 3 scans in a row (before that, pieces of wall 4–6 m ahead near the hairpin gave short FOLLOWs);
- demo 2: the cones are measured as standing still (median 0.00 m/s);
- `step()` takes 0.3–1.4 ms on the Mac (the gap-follow driver: 2–14 ms). Reproduce: `~/fwc-venv/bin/python tests/demo_sim.py --kinds opponent --laps 3 --speed 1.0` and `... --speed 1.5 --car 0.1,6,6`. Grip 6 is a guess: a car holding 2 m/s through the hairpin (R ≈ 0.75 m) needs ~5.3 m/s².

**At the final session's setting, `speed_scale` 0.85 (2.04 m/s straights), 2026-12-08:** car-like sim, 3 laps per case, all with the current code (`ot_lane_own_speed` on). Reproduce: `~/fwc-venv/bin/python tests/demo_sim.py --speed 0.85 --laps 3 --layouts 6 --kinds clean,straights,chicane,random,opponent`.

| Case | Result |
|---|---|
| clean (demo 1) | 3/3 clean, top 2.04 m/s, lap ~12.0 s, 0 switches |
| one cone per straight | 4/4 clean |
| chicane | 7/8 (failure: its two cones only 0.8 m apart at s 1.5 / 2.3) |
| 4 random cones | 4/6 (both failures: a cone at s 18.9–19.2, right after the hairpin) |
| other car 1.0 / 1.5 / 2.0 m/s (+ sway, + 0.2 m off the line) | 0 contacts in all 5; 1 overtake of the 1.0 m/s car; 2.0 m/s never caught |

Same as at scale 1.0 on Dec 3 (chicane 7/8, random 4/6).

**How often a steady 2 m/s car is passed, 2026-12-08:** car-like sim (0.1 s latency, servo 6 rad/s), 5 laps. 12 cases per scale: the other car starts 2, 4, …, 18 m ahead, or 3 m ahead with sway ±0.1 m, or with its line 0.2 m to either side. Grip is raised with the scale, so the profile's bends are drivable.

| scale (top speed) | grip | passed | no contact | contacts |
|---|---|---|---|---|
| 1.0 (2.4 m/s) | 3.0 | 0/12 | 11/12 | the sim car (never reacts) runs into our back in the bends, started 2 m behind us |
| 1.15 (2.76) | 3.8 | 0/12 | 12/12 | — |
| 1.25 (3.0) | 4.5 | 0/12 | 11/12 | wall at s 8.1 in FOLLOW, pinned |
| 1.35 (3.24) | 5.1 | 0/12 | 9/12 | walls in FOLLOW at s 8.4, 10.3, 14.9 |
| 1.5 (3.6) | 6.0 | **10/12** | 10/12 | walls in FOLLOW at s 14.8–14.9 |
| 1.5 (3.6) | 4.5 | 0/3 | 0/3 | walls in FOLLOW at s 7.1–7.4 / 17.6, pinned (alone: clean) |
| 1.5 (3.6) | 3.0 | 0/3 | 0/3 | walls even without the other car |

We never touched the other car. The wall touches all come while following it on a lane at ≥ 1.25. FOLLOW has no back-up, so a car pinned on a wall stays there. A pass of a 2 m/s car needs ~6 m/s² of grip, about twice what the sim's car model was calibrated to (3).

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

**Final session (re-mapped track), `speed_scale` 0.85, `config:=both`, car thresholds 0.35 / 0.55:**

| Demo | Result | Evidence |
|---|---|---|
| 1 (pure pursuit only) | 10 laps, no contact | [video](https://github.com/user-attachments/assets/9f185af0-9b5b-4c8a-9ea2-07490f884022); no bag recorded |
| 2 (pure pursuit + gap follow) | 10 laps, no contact; switched to gap follow at every cone and back to the raceline | [video](https://github.com/user-attachments/assets/a4e72512-fc64-458d-a333-8ee11181b838); no bag recorded |
| 3 | not run on the car; see the simulation table above | — |

No bags from this session, so lap times, offsets, the real top speed and the car's confidence on the new map are not measured.

**Session 2 (Dec 2), `speed_scale` 0.3, Nov profile, `config:=both`** (bags reviewed Dec 3; wall touches are not in the bags):

| Bag | Laps in bag | Lap time | Off the line | Speed commanded | Mode switches |
|---|---|---|---|---|---|
| `demo1_track_both_s0.3` | 9 full (+ part) | 22.4–23.0 s | mean 0.09 m, max 0.35 m | median 0.80, max 0.96 m/s | none (no false AVOID) |
| `demo2_cones_both_s0.3` | 9 full | 30.5 s (one back-up), then 24.2–24.7 s | mean 0.22 m, max 0.75 m | median 0.80, max 0.93 m/s | 4 AVOID stretches per lap, at the same 4 places every lap (one per cone), 2.4–4.3 s each |

- The speed was held near `conf_min_speed` 0.8 m/s: confidence stayed below 0.1 for 90 % of the driving time in demo 1 (max 0.44), because the car's inlier ratio (median 0.64) is mostly below the sim threshold 0.7. Fixed with car thresholds and short beams left out (D-018).
- Two particle filters ran during demo 1 (an old launch left running). The controller got poses from both, up to 0.7 m apart on the top straight. It still drove the laps. The runbook now checks `ros2 node list` first.
- The filter ran at 21 Hz with cones (avoid on), and the controller handled ~26 of the 40 scans per second.

## Known limits

- **Re-mapped track (Dec 9): a cone on the raceline at a loop exit**, s 8.5–9.1 (after the first
  loop) or ~s 18.2 (after the second), gets the car stuck in front of it (backs up, tries again).
  Keep cones out of those spots, or a little off the line there. Keep a chicane's two cones
  ≥ 1.2 m apart along the track.
- **Demo 3 doesn't look for cones on the passing lane** (D-023). Clear the cones for demo 3.
- Old track: **a cone on the raceline just after a tight bend** (left hairpin exit, lap 16.2–19.2 m; just
  after the right-end bend, lap ~7.5–9.5 m) can end in a wall touch or repeated back-ups.
- **Backing up needs reverse** through the joystick mux and VESC (check on the car first; the car
  guide has the command). With `stuck_time: 999`, the car never backs up.
- **A steady 2 m/s car can rarely be passed on this track** (demo 3, `overtake.py`, D-019). The lanes
  have room for two cars side by side on only ~7 m each side, and there is none round the hairpin.
  At `speed_scale` 1.0 our lap averages ~1.9 m/s, so we never catch it. With ~3.6 m/s straights
  (scale 1.5, ~5.5 m/s² of grip) a pass fits on the outside lane round the right-hand end, from the
  bottom straight to the top straight (D-020), or starting at the beginning of the top straight.
  Otherwise the car follows it without contact.
- The 2D sim is idealized: a perfect lidar, no wheel slip, a filter with 500 particles (the car uses 2000), and SLAM
  gaps in the map count as open space.
