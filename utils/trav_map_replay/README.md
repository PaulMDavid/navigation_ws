# trav_map_replay

Recorded rover data through the live `trav_map` node (not the offline program): stereo disparity from
the 2026-11-14 drive as depth images + recorded cuVSLAM poses, in a container without network.

## Written before the run (2026-12-12)

**Question.** On ground the rover really drove over, does the map say it is passable? Every blocked
cell there is a false obstacle that would make Nav2 stop or go around.

**Measure.** For each grid, the corridor the rover drove in the next 3 m (Nav2's footprint width, 0.84 m),
from 1.2 m ahead of the camera. Share of its known cells that block, and share of grids with at least
one blocked cell in it ("Nav2 would not have driven this").

**Prediction.** The node keeps up (>= 6 Hz, no pose resets) and < 2 % of driven cells block. But more
than 10 % of the grids have a blocked cell in the corridor, because the offline test already showed
speckle and red blobs on open ground. Share of grids above 10 % = the map needs tuning before it can
lead a real drive.

**Data.** `trav_map/orintwo_1114a_120-420_tex` (SGBM with the texture mask, 7.3 Hz), windows 120-180,
240-300 and 340-400 s; poses `isaac_cuvslam_stereo_imu@laptop/orintwo_1114a`. Same input as the v4
result of `utils/trav_map_offline`.

**Validity** (exit 2 otherwise): map rate >= 6 Hz, 0 resets, >= 10 m driven, >= 50 grids scored.

**Control, added after the first run** gave exactly 0.00 % blocked: the same corridor moved 1 and 2 m to
each side has to hit the hedges, signs and poles there. If it reads 0 % too, the scoring is broken.

**Limits.** SGBM on recorded images, not the ZED's own depth, which no bag contains. The corridor
comes from the same pose as the map, so pose error cancels. Passing people or cars would count as
false obstacles here.

    ./run.sh 0 60       # seconds into the 120-420 s window

## Result (2026-12-12): clean on open ground, ghosts where people walked past

`results/2026-12-12.txt`, one run per window (not repeated). The control works: moved sideways, the
corridor hits obstacles.

| window | driven | driven cells that block | grids with a blocked cell in the corridor |
|---|---|---|---|
| 120-180 s | 27.8 m | 0.00 % | 0 % of 200 |
| 240-300 s | 25.4 m | 0.00 % | 0 % of 185 |
| 340-400 s | 8.1 m | invalid, too short | |
| 300-400 s (added to cover that spot) | 21.9 m | 6.68 % (step 5.36, moving 1.32) | **40 % of 353** |

Prediction refuted in the first two windows, confirmed in the last. Node: 7.0 Hz, worst frame 9.4 ms on
the laptop.

From 347 to 381 s the rover stands at a traffic light and pedestrians pass close by. Red cells stay where
they walked: on ground that had not been seen before, a person is a `Step`, not `Dynamic`, so it does not
time out, and the camera (not pitched down in this drive) never looks at that spot again to clear it.
That explanation is read off the v4 video, not tested. **Open problem:** on such a spot Nav2 stops or goes
around a ghost. The mosaic keeps it until the cell is seen again; restarting the node clears the map.

The known share of the corridor is only 56-66 %. The rest is unknown, which Nav2 may plan through.
