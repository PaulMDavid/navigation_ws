# trav_map_offline

Offline test of `src/app_trav_map` (Rust, no deps): ZED-only traversability for the local costmap.
Stereo disparity -> points in a gravity-levelled frame (cuVSLAM pose + gravity) -> robot-centric
2.5D height grid (8 x 8 m, 5 cm) -> rules:

- **step**: cell top > 10 cm above the local ground (ground = opening of the per-cell lowest point,
  0.6 m window, so it follows slopes and fills in under objects)
- **slope**: ground slope > 20 deg, or slope change > 40 deg/m (crests, ditch edges)

Unknown stays unknown (never free).

## Run (laptop)

    D=/mnt/data_drive/rover_vio_data/trav_map
    P=/mnt/data_drive/orintwo_bags/2026-11-12/orbslam3_zed2i/.venv/bin/python   # has cv2
    systemd-run --user --scope -p MemoryMax=3G -p MemorySwapMax=0 -- \
      $P -I disparity.py /mnt/data_drive/rover_vio_data/seq/orintwo_1114a $D/orintwo_1114a_120-420 --t0 120 --t1 420
    CARGO_TARGET_DIR=$D/target cargo build --release -j4
    $D/target/release/trav_map_offline $D/orintwo_1114a_120-420 \
      ~/uni/rover_vio_wt_cuvslam/runs/isaac_cuvslam_stereo_imu@laptop/orintwo_1114a/work/frames.csv \
      $D/trav_1114a_120-420.mp4

`disparity.py` (OpenCV SGBM, half res 480x270, 64 disparities) stands in for the live depth source.
Poses: cuVSLAM stereo+IMU (PyCuVSLAM 17.0.1) from the rover_vio testbed (branch work/isaac-cuvslam).
Unit tests for the rules: `cd src/app_trav_map && cargo test --release`.

## Last result (2026-11-29, laptop i5-13420H, orintwo 11-14 A, 120-420 s, every 2nd frame = 7.3 Hz)

| stage | mean ms | p95 ms |
|---|---|---|
| SGBM disparity, half res (Python/OpenCV CPU) | 7.3 | 8.9 |
| disparity -> levelled points (~4.5k pts) | 0.23 | 0.38 |
| grid insert | 0.22 | 0.39 |
| ground (opening + smoothing) | 3.34 | 4.92 |
| rules | 0.51 | 0.83 |
| **map total** | **4.30** | **6.40** |

Video: `$D/trav_1114a_120-420.mp4`. Signs, poles, fences and hedges are blocked correctly. Known
problems: orange speckle from the slope-change rule on stereo noise, and red blobs on open ground
(e.g. ~365 s, under the rover) — to be tuned. Not run on orintwo yet.
