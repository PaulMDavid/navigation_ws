# app_trav_map

Traversability map from the ZED (no lidar), for Nav2 and the phone app. `src/` is the map itself (Rust, no
dependencies), `node/` the ROS 2 node (r2r), `config/trav_map.yaml` its parameters.

| `/trav_map/grid` | phone colour | meaning |
|---|---|---|
| 0 | green | free |
| 50 | orange | ground steeper than 20 deg, or slope changing faster than 40 deg/m with a > 4 cm jump |
| 75 | magenta | moving object (was free, now blocked); forgotten 2 s after it is last seen |
| 100 | red | more than 10 cm above the ground around it |
| -1 | dark | never seen. Never counted as free, but Nav2 may plan through it |

Orange, magenta and red all block for Nav2. The per-heading footprint check (`footprint.rs`, WIP) is not used.

`/trav_map/ok` (Bool, 5 Hz) is true only while fresh depth and poses become map. teleop_mux holds Nav2 at
zero without it. `/trav_map/status` (JSON, 1 Hz) says what is missing. A pose jump clears the map.

## The chain (2026-12-12)

| link | state |
|---|---|
| ZED depth → trav_map | node written; tested with recorded stereo (SGBM) and simulated depth, **never with the ZED's own depth** |
| cuVSLAM `/cuvslam/camera_odometry` → trav_map | written against `app_cuvslam/INTERFACE.md`; tested with recorded and simulated poses |
| trav_map → Nav2 costmaps, planner, controller | `app_nav2/config/params_trav.yaml`; real Nav2, simulated rover |
| Nav2 `/cmd_vel_auto` → teleop_mux → `/cmd_vel` | sign corrected (#52) + map gate; simulated rover |
| `/cmd_vel` → robot_control → wheels | existing; driven from the phone, **never by this Nav2 setup**. Turning direction measured from bags |
| trav_map → nav_relay → phone | real relay, PNG checked pixel by pixel; not on a phone |
| phone tap → nav_relay → Nav2 goal | real relay, simulated app; not from a phone |
| NAV UP → bringup manager | `stages_trav.yaml` written, **not run** |

Tests: `utils/trav_nav_sim` (whole chain), `utils/trav_map_replay` (recorded drive), `utils/steering_sign`.

Known problem: people walking close past a standing rover can leave red ghosts (`utils/trav_map_replay`).

## Before the first live drive

1. Start `app_cuvslam`, rover standing still. `/trav_map/status` shows `ok: true`, ~7 Hz, 0 resets.
2. Look at the map on the phone: floor green, a box red, at the right place and distance.
3. Wheels off the ground: goal to the left, the front wheels steer left.
4. Open area, 2 m goal, a hand on STOP.
