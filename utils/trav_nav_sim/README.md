# trav_nav_sim

The whole autonomy chain on the laptop, with only the rover, the ZED and cuVSLAM replaced:

    phone topics -> nav_relay -> Nav2 -> teleop_mux -> /cmd_vel -> [fake rover]
    [fake rover] -> depth image + pose -> trav_map node -> /trav_map/grid -> Nav2 and nav_relay

`fake_rover.py` integrates a rover that answers `/cmd_vel` the way `utils/steering_sign` measured it
(positive angular.z turns right, 15 % less yaw rate than asked, 1.5 m radius clamp, 0.15 s late) and
ray-casts a depth image of a small world (ground, boxes, a 30 deg ramp, a person) from the camera's
pose, with stereo-like noise (3 cm at 2 m, growing with distance squared). `check.py` plays the phone:
it sends goals on `/teleop/phone/nav_cmd` and reads the map and state the app would get.

Runs in one container with `--network none`: nothing can reach a robot.

## Written before the first run (2026-12-12)

**Question.** Does a goal from the phone's topics get planned, driven and reached on the live
traversability map, without touching anything that blocks?

**Prediction.** All scenarios pass in 3 of 3 runs. Any collision, reverse or turn-in-place command,
or a wrong colour refutes it.

| scenario | expected |
|---|---|
| colours | app PNG: ground green, 0.5 m box red, 30 deg ramp orange, behind the box dark (unknown) |
| refuse | goal on the red box: refused with the reason, no motion |
| straight | goal 2.5 m ahead on free ground: succeeded, final error <= 0.5 m |
| around | goal behind the box: succeeded, no contact, path leaves the straight line |
| person | a person steps 2 m in front of the moving rover and leaves 8 s later: no contact, then succeeded |
| blind | depth stops for 4 s while driving: `/cmd_vel` zero within 1.5 s, then succeeded |
| cancel | `/cmd_vel` zero within 1.5 s |

**Changed after the first tries.** The ramp was 0.7 m wide, which the rules treat as an object (the
ground window is 0.6 m) and colour red; it is 2.4 m wide now. Added: a 5 cm box must stay green.
`colours` looks from three places, because ramp and 5 cm box were outside the camera's view.

**Validity** (a failed one makes the run invalid, exit 2): map rate >= 5 Hz and depth >= 9 Hz outside
the blind test; every process alive at the end.

**Negative control.** With `nav_angular_sign: 1.0` (Nav2 uncorrected, as it was before) the `around`
scenario must NOT succeed cleanly. If it does, the test can't see reversed steering.

**What it can't show.** Real ZED depth (texture, sky, sun), real pose drift and jumps, wheel slip,
orintwo's CPU load, timing over the real DDS network, the app's own drawing.

## Run

    ./setup_env.sh                     # once: ROS Humble + Nav2 + Rust on the data drive (~3 GB), builds the node
    ./run.sh                           # all scenarios
    SIGN=1.0 ./run.sh around           # negative control

## Result (2026-12-12): prediction confirmed

7 of 7 scenarios in 3 of 3 runs (seeds 1-3), all valid; `results/2026-12-12.txt`. No contact, no reverse
and no turn-in-place command. Final error 0.30-0.34 m (the goal tolerance is 0.35), closest pass 0.29 m,
`/cmd_vel` zero 1.05-1.11 s after depth stopped and 0.66-0.74 s after cancel. Map 7.9 Hz, worst frame per
second typically 4-5 ms (laptop).

Negative control: with the old steering sign both goals fail and the rover runs into the ramp.

The fake rover's steering is fitted to `utils/steering_sign`, so this shows the chain is consistent with
that measurement, not that the rover follows it. The sign itself still needs a check on the rover.

## Blocking unseen ground (written before the run, 2026-12-12)

**Question.** Is `NAV2_ALLOW_UNKNOWN=false` (plans only over ground the camera has seen) workable?
Geometry, from the URDF and the live camera_info: the left camera is 0.47 m up and 0.31 m behind the front
edge, so the floor is first seen 0.64 / 0.26 / 0.17 / 0.03 m ahead of the front edge at 1.7 / 15 / 20 / 30 deg
pitch. The ground under the rover counts as free, the strip between is unseen at the start.

**Prediction** (simulated camera pitched 15 deg).
- A: from a standstill on a fresh map, `straight` and `around` fail with no plan and no motion.
- B: after 1 m driven forward by hand (`ROLL=1.0`) the strip has been seen; `straight` passes.
  `around` may fail, because ground behind the box is unseen until the rover is beside it.

**Baseline**: the 2026-12-12 runs with `true`. **Repeats**: seeds 1-3. Validity as above.

**Result: confirmed, 3 of 3 valid runs each** (`results/2026-12-12_block_unknown.txt`). A: no plan, no motion in both
scenarios. B: `straight` passes (error 0.32-0.33 m), `around` has no plan: a goal 9 m away lies beyond the 4 m the map
sees. So blocking unseen ground works only for goals on ground already seen, after rolling forward by hand. A 25-30 deg
camera pitch should shrink the strip at the start to 3-9 cm (geometry, not simulated); it doesn't help far goals.

## Pose stops (`lost`, written before the run, 2026-12-12)

cuVSLAM's new state `diverged` stops pose and TF while depth goes on. **Prediction:** `/cmd_vel` is zero within 1.5 s
(trav_map gets no pose, `/trav_map/ok` goes false, the mux holds Nav2) and stays zero. 3 seeds.

**Result: confirmed, 3 of 3:** zero after 1.05 / 1.19 / 1.25 s, reason `/trav_map/ok is false` (`results/2026-12-12_lost.txt`).

## FREE AHEAD (`free_ahead`, written before the run, 2026-12-18)

The phone's FREE AHEAD (`/trav_map/mark_free_ahead` via nav_relay `mark_free`) marks a channel straight ahead free:
body width (0.9 m) from 1.3 m behind the camera, widening to 2 m at 1.5 m ahead; each line stops at the first cell
the camera classified, and only unknown cells change. The camera overwrites them later.

**Question.** Does FREE AHEAD get Nav2 going from a standstill on a fresh map when unseen ground blocks?
**Prediction** (`UNKNOWN=false`, `ROLL=0`, camera 15 deg): the goal 2.5 m ahead first ends `aborted` with < 5 cm driven
(as in "Blocking unseen ground" A), and after FREE AHEAD the same goal succeeds: error <= 0.5 m, no contact, no reverse
or turn-in-place. Refuted by any failure in 3 seeds.
**Baseline**: "Blocking unseen ground" A (same settings, no FREE AHEAD). **Validity**: as above.
**What it can't show**: whether 1.3 / 1.5 m / the widths fit the real rover and camera pitch; the box-stays-red and
stops-at-obstacles rules are covered by the unit test `mark_free_channel` (app_trav_map), not here.

**Result: not completed.** Seed 1 passed (1.9 m2 marked, then error 0.32 m, drove 2.2 m, min gap 1.27 m; map 7.9 Hz,
depth 14.9 Hz), then the run was stopped to go to the rover (user's call). One seed of three: no conclusion from the
sim. On the rover the same day FREE AHEAD marked 2.7 m2 and Nav2 then reached a goal tapped on the phone (user's
report, not recorded): see `app_trav_map/README.md`.
