#!/usr/bin/env python3
"""Precompute stereo disparity for the offline traversability test.

Stands in for the depth source the rover will use live (on orintwo: VPI stereo disparity on the Orin's
hardware engine). Half resolution, OpenCV SGBM, written as 16-bit PNG = disparity * 16 at half resolution
(0 = invalid), one per used frame, plus the left half-res image for the video.

  disparity.py <seq_dir> <out_dir> [--t0 120] [--t1 420] [--every 2]

seq_dir: EuRoC-style sequence (mav0/cam0, mav0/cam1 rectified mono8 PNGs), e.g.
/mnt/data_drive/rover_vio_data/seq/orintwo_1114a
"""
import argparse, csv, os, time

import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("seq"); ap.add_argument("out")
ap.add_argument("--t0", type=float, default=120.0); ap.add_argument("--t1", type=float, default=420.0)
ap.add_argument("--every", type=int, default=2)
ap.add_argument("--num-disp", type=int, default=64)  # half res: min depth = f/2 * b / 64 = 0.51 m
ap.add_argument("--min-texture", type=float, default=3.0)  # mean |gradient| over the block; below = no match (sky)
a = ap.parse_args()

rows = [r for r in csv.reader(open(os.path.join(a.seq, "mav0/cam0/data.csv"))) if r and not r[0].startswith("#")]
right = {r[0]: r[1] for r in csv.reader(open(os.path.join(a.seq, "mav0/cam1/data.csv"))) if r and not r[0].startswith("#")}
t_first = int(rows[0][0])
sel = [r for r in rows if a.t0 <= (int(r[0]) - t_first) / 1e9 < a.t1][:: a.every]
os.makedirs(os.path.join(a.out, "disp"), exist_ok=True)
os.makedirs(os.path.join(a.out, "left"), exist_ok=True)

bs = 5
sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=a.num_disp, blockSize=bs, P1=8 * bs * bs,
                             P2=32 * bs * bs, disp12MaxDiff=1, uniquenessRatio=15, speckleWindowSize=100,
                             speckleRange=2, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
ms, out_rows = [], []
for r in sel:
    if r[0] not in right:
        continue
    L = cv2.imread(os.path.join(a.seq, "mav0/cam0/data", r[1]), cv2.IMREAD_GRAYSCALE)
    R = cv2.imread(os.path.join(a.seq, "mav0/cam1/data", right[r[0]]), cv2.IMREAD_GRAYSCALE)
    if L is None or R is None:
        continue
    t = time.perf_counter()
    Lh, Rh = cv2.pyrDown(L), cv2.pyrDown(R)
    d = sgbm.compute(Lh, Rh)  # int16, disparity * 16, < 0 invalid
    ms.append((time.perf_counter() - t) * 1e3)
    # textureless pixels (sky, flat walls) give arbitrary SGBM matches: drop them
    gx = cv2.Sobel(Lh, cv2.CV_16S, 1, 0, ksize=3)
    tex = cv2.blur(np.abs(gx).astype(np.float32), (bs + 2, bs + 2))
    d[(d < 0) | (tex < a.min_texture * 4)] = 0  # Sobel 3x3 = 4 x the 1-px gradient
    ms[-1] = (time.perf_counter() - t) * 1e3
    cv2.imwrite(os.path.join(a.out, "disp", r[0] + ".png"), d.astype(np.uint16))
    cv2.imwrite(os.path.join(a.out, "left", r[0] + ".png"), Lh)
    out_rows.append(r[0])
with open(os.path.join(a.out, "frames.txt"), "w") as f:
    f.write("\n".join(out_rows) + "\n")
print(f"{len(out_rows)} frames, SGBM half-res {np.mean(ms):.1f} ms mean, {np.percentile(ms, 95):.1f} ms p95 (laptop CPU)")
