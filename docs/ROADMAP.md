# Roadmap

Status definitions:
- **Planned**: agreed, not started.
- **In progress**: work started.
- **Implemented**: code exists, not yet verified.
- **Tested**: tests ran and passed (link the evidence).
- **Completed**: tested, documented, and accepted.
- **Blocked**: cannot proceed (give the reason).

Deadline: 2026-11-30 (course). Code is on `main` (`avoid` fast-forwarded into it on 2026-11-30, `a80ac54`).

| Feature | Status | Evidence / notes | Updated |
|---|---|---|---|
| Particle filter on a ROS-free core, inlier-ratio confidence | Tested | `tests/test_mcl.py`, `tests/test_closed_loop.py` pass. VM gates A + B passed 2026-11-16 (67–82 updates/s, inlier 0.89–0.98). | 2026-11-30 |
| Speed-scaled motion noise | Tested | `test_noise_does_not_lower_confidence` passes. k is not tuned on the car (default 0.5). | 2026-11-30 |
| Confidence-aware speed + lookahead | Tested (sim) | `test_kidnap_slows_down_then_recovers`, `test_lidar_occlusion_slows_down`, `test_adaptive_speed_costs_nothing_when_sure` pass. `conf_low`/`conf_high` still at sim defaults. | 2026-11-30 |
| Bag tools (record, bag_to_csv, summarize, plot, replay) | Tested | `tests/test_bag_to_csv.py`, `tests/test_summarize.py` pass. `bag_to_csv` sqlite path checked in the VM. | 2026-11-30 |
| Demo 1: path tracking, 10 laps (pure pursuit only, `demo:=1`) | Completed | Re-mapped track, speed 0.85, 10 laps: 3/3 clean, walls moved 0.15–0.4 m 3/3 clean, top 2.04 m/s ([DEMOS.md](DEMOS.md)). Car, final session @0.85: 10 laps, no contact (video, no bag). | 2026-12-10 |
| Demo 2: random static obstacles, 10 laps (pure pursuit + gap follow, `demo:=2`) | Completed, with known limits | Re-mapped track, 0.85, 10 laps: random 4-cone layouts 9/12 clean, straights 4/4, chicanes 5/8 (≥ 1.2 m apart: all clean). Failures: cone on the line at a loop exit (s 8.5–9.1, ~18.2). Car, final session @0.85: 10 laps, no contact, gap follow at every cone (video, no bag). | 2026-12-10 |
| Demo 3: overtake a slower car, return to tracking (layered, `demo:=3`) | Tested (sim), with known limits | Re-mapped track, 0.85, 10 laps vs a 1.0 m/s car: 8/8 variants 0 contacts, 2–4 overtakes each, 0 gap-follow takeovers. 1.5 m/s: followed, 0 contacts. No cone check on the passing lane. Not run on the car (simulation only). | 2026-12-10 |
| Re-mapped class track (D-022) | Tested (sim) | New map + raceline in `fwc_pf/maps`, `waypoints`, `sim/maps`; pytest on it ([DEMOS.md](DEMOS.md)). Car confidence thresholds not re-checked on the new map (no bags from the final session). | 2026-12-10 |
| VM gym check with 2 agents (gate C) | Planned | Not recorded as done | 2026-11-30 |
| Gym obstacle map (`sim/maps/levine_obs`) | Blocked | Needs a launch option for a second (clean) map server in sim, see `sim/README.md` | 2026-11-30 |
| Merge `avoid` → `main` | Completed | Fast-forward to `a80ac54` | 2026-11-30 |
| Video | Completed | Demos 1 and 2 filmed in the final session (not in the repo). | 2026-12-10 |
| Future work | Planned | Cone-aware pass check; rear sensing for faster traffic; cones at loop exits; record the confidence on the new map; the original 4-config ablation on the car. | 2026-12-10 |
