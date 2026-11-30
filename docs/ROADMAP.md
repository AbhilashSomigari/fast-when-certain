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
| Demo 1: path tracking, 10 laps | Tested (sim) | Speed 0.3: 3 × 10 laps, 0 contacts, 0 false switches ([DEMOS.md](DEMOS.md)). Car: TODO(verify). | 2026-11-30 |
| Demo 2: random static obstacles, 10 laps | Tested (sim), with known limits | Speed 0.3: 8/20 random 4-cone layouts clean, 13/20 finish 10 laps (was 1/12 and 2/12). Failures: cones on the line just after a tight bend (mostly the left hairpin exit, lap 16.2–19.2 m). Backing up needs reverse on the car. Car: TODO(verify). | 2026-11-30 |
| Demo 3: overtake a slower car, return to tracking | Tested (sim), with known limits | Speed 0.3: steady 0.5 m/s car clean, 5 overtakes, back on the line. A 0.8 m/s car is not caught at this speed. Overtake test passes (xfail removed). Car: TODO(verify), with the classmate at ≲ 0.5 m/s. | 2026-11-30 |
| VM gym check with 2 agents (gate C) | Planned | Not recorded as done | 2026-11-30 |
| Gym obstacle map (`sim/maps/levine_obs`) | Blocked | Needs a launch option for a second (clean) map server in sim, see `sim/README.md` | 2026-11-30 |
| Merge `avoid` → `main` | Completed | Fast-forward to `a80ac54` | 2026-11-30 |
| Report + video | In progress | Method, design and sim results drafted. Car result tables empty as of 2026-11-19. TODO(verify) | 2026-11-30 |
