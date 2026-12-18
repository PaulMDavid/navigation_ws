# steering_sign

Which way does the rover turn for a positive `/cmd_vel` angular.z, and how tightly? Needed
before Nav2 may drive it (navigation_ws#52): Nav2 follows REP-103 (positive = left).

## Written before the run (2026-12-12)

**Question.** In robot_control's autonomous input (the path Nav2 uses), what is the sign and
gain of measured yaw rate vs `/cmd_vel` `angular.z` while driving forward, and what is the
smallest turning radius reached?

**Why it is open.** #47/#52 say "Ackermann-only negates angular.z". The installed
`robot_control.py` (read 2026-12-12 on the rover, md5 `b2aca1a2…`, same as `wheels_ws` HEAD)
negates only in the *manual* path; the autonomous path ignores Ackermann-only, has no
negation and clamps the radius to 1.5 m. Its straight/crab code negates the wheel angle
(`crab_angle_sign = -1`), its arc code does not.

**Prediction.** Slope of yaw rate (left +) vs commanded angular.z is negative, about -1 for
|v / wz| >= 1.5 m. Refuted if the slope is positive.

**Data.** `/cmd_vel` (after the mux, i.e. what the rover got) and the ZED's gyro, one several
chunks of two recordings: 2026-11-21b and 2026-11-14.

**Validity.** (`analyse.py` exits non-zero otherwise)
- at least 60 s of samples with v >= 0.1 m/s and |wz| >= 0.03 rad/s, both turn directions >= 15 s each;
- |correlation| of yaw rate with the command, at the best lag in 0..1.5 s, >= 0.6;
- gyro vertical axis checked against gravity: the accelerometer gives up in the IMU frame,
  yaw rate = gyro projected on it (the camera is pitched down).

- gyro sign against an independent source: corr >= 0.5 with the yaw rate of stereo-only cuVSLAM
  (no IMU in it), `runs/isaac_cuvslam_stereo@laptop/<seq>/work/frames.csv` of rover_vio.

**Changed after the first try.** That last check first used the ZED SDK odometry's yaw. It failed on
all 7 chunks tried, so all 7 runs were invalid. The SDK odometry turned out to be the broken part: its
5 s yaw change has slope +0.21 against the gyro in one chunk and -1.66 in another. It was replaced by
stereo-only cuVSLAM *after* the command/gyro correlations (-0.70 to -0.98) had been seen; the
thresholds did not change.

    P=/mnt/data_drive/orintwo_bags/2026-11-12/orbslam3_zed2i/.venv/bin/python
    systemd-run --user --scope -p MemoryMax=2G -p MemorySwapMax=0 -- $P -I analyse.py <chunk.db3.zstd> <tmp_dir> <stereo-only frames.csv>

## Result (2026-12-12): prediction confirmed

4 of 6 chunks valid (one failed the reference check, one had 49 s of turning instead of 60);
`results/2026-12-12.txt`. Measured on the 4 valid ones:

| chunk | corr | yaw rate / (command, radius clamped at 1.5 m) | same sign as the command |
|---|---|---|---|
| 11-21b #3 | -0.95 | -0.83 | 1 % |
| 11-21b #5 | -0.92 | -0.77 | 0-2 % |
| 11-14 #2 | -0.70 | -0.87 | 1-5 % |
| 11-14 #8 | -0.96 | -0.91 | 0-2 % |

- A positive `/cmd_vel` angular.z turns the rover **right**. Nav2's command has to be negated.
- The rover turns 10-25 % less than asked; commands tighter than 1.5 m gave a median radius of
  1.6 m (6 s, one chunk).
- All chunks were recorded with the mux in manual and robot_control in autonomous input, so this is
  the path Nav2 uses. That the sign is the same without Ackermann-only is *inferred* from the code
  (the autonomous path does not look at it), not measured.
