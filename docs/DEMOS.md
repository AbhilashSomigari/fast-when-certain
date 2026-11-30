# Course demos

Three demos, 10 laps each, on the class track:

| # | Requirement | How the code meets it | Launch |
|---|---|---|---|
| 1 | 10 laps without crashing, showing path tracking | Pure pursuit on the recorded raceline (`pure_pursuit.py`), confidence-aware speed (`config:=both`). With nothing off the map, avoidance stays in TRACK. | `experiment_launch.py config:=both speed_scale:=<s>` |
| 2 | 10 laps avoiding static objects placed randomly on the track | Scan points that aren't on a map wall, inside a corridor along the raceline ahead → AVOID: guided follow-the-gap passes on the side with room → TRACK once the corridor is clear (`avoid.py`, `gap_follow.py`) | same |
| 3 | 10 laps overtaking a slower car whenever it is caught, then back to stable path tracking | Moving clusters are tracked and predicted 0.75 s ahead. With room beside the car → AVOID (overtake, `moving_margin`). Without room → FOLLOW (pure pursuit, gap 1 m). Back to TRACK once it is 1 m behind. TTC brake in every mode. | same |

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

TODO(verify): S1/S2 results (bags `demo1_*`, `demo2_*`, `demo3_*`, laps, failures and
takeovers per [run_log.md](run_log.md)).

## Known limits

- **A cone on the raceline just after a tight bend** (left hairpin exit, lap 16.2–19.2 m; just
  after the right-end bend, lap ~7.5–9.5 m) can end in a wall touch or repeated back-ups. If the
  layout is up to you, keep cones out of those spots, or slightly off the line there.
- **Backing up needs reverse** through the joystick mux and VESC (check on the car first; the car
  guide has the command). With `stuck_time: 999`, the car never backs up.
- **The slower car must be really slow** (≲ 0.5 m/s) to be caught at speed 0.3. A car that is
  about as fast as ours runs into us from behind in the sim, because the sim opponent can't react.
- The 2D sim is idealized: a perfect lidar, no wheel slip, a filter with 500 particles (the car uses 2000), and SLAM
  gaps in the map count as open space.
