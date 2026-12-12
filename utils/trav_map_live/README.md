# trav_map_live

First run of `app_trav_map` on the ZED's own depth and the live cuVSLAM pose, on orintwo, rover standing
still and not driven.

## Written before the first run (2026-12-12)

**Question.** Does the node keep up with the live sensors next to cuVSLAM, and is a map from the ZED's own
depth (not SGBM, not simulated) plausible and stable while nothing moves?

**Prediction** (from the laptop replay and simulation; a miss refutes it).

| what | expected |
|---|---|
| map frames | 6-8 Hz (every 2nd of 14.7 Hz depth images) |
| time per frame | median < 25 ms, worst < 60 ms (laptop: 4-5 ms worst per second) |
| capture -> grid received | median < 450 ms (133 ms pose + processing + up to 250 ms grid period) |
| node CPU | < 40 % of one core, no GPU |
| `/trav_map/ok` | true in > 99 % of messages, 0 resets |
| cells changing class between two grids | median < 1 % of the known cells |
| unknown in the camera's view, 1-3 m ahead | < 30 % |
| colours | flat floor mostly green. Walls, furniture, people red or magenta. Nothing known behind the rover except under it |

**Validity**, checked by `live.py` before it prints a result (exit 2 = run invalid, no conclusions):
depth and pose >= 10 Hz; the camera moved < 5 cm and < 2 deg (standing still); at least 60 % finite depth
pixels; the status is there at >= 0.5 Hz; `/cmd_vel` never non-zero.

**Baseline.** None on the same input. **Repeats:** 3 windows of 60 s, node restarted between them.

**What it can't show.** Motion: smearing, drift, red ghosts while driving, sun. Whether distances are right:
nothing here is measured with a tape.

## Run

On orintwo, with cuVSLAM up and `app_trav_map` running: `live.py <out folder> [seconds]` in the app_nav_relay
image (`run.sh`). It only subscribes.
