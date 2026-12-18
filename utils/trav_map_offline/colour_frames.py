#!/usr/bin/env python3
"""Pull the colour left frames for the frames disparity.py used, straight from the orintwo bag (the
rover_vio sequences are grey). Half resolution, BGR PNG in <disp_dir>/left_rgb/<t>.png.

  colour_frames.py <bag_dir> <disp_dir> <chunk> [<chunk> ...]

One chunk at a time: zstd -dc to <disp_dir>/_chunk.db3 (kept on the data drive), stream the left
compressed topic row by row, delete. Needs `rosbags` + cv2 and the bagio reader from the rover_vio
ORB-SLAM3 baseline (path below). Run under a memory cap.
"""
import os, subprocess, sys

import cv2
import numpy as np

sys.path.insert(0, os.path.expanduser("~/uni/rover_vio_wt_orbslam3/orbslam3_baseline/scripts"))
from bagio import iter_msgs, stamp  # noqa: E402

L = "/zed2i/zed_node/left/color/rect/image/compressed"
bag, out, chunk_ids = sys.argv[1], sys.argv[2], sys.argv[3:]
want = set(open(os.path.join(out, "frames.txt")).read().split())
os.makedirs(os.path.join(out, "left_rgb"), exist_ok=True)
tmp = os.path.join(out, "_chunk.db3")
got = 0
for ci in chunk_ids:
    ch = os.path.join(bag, f"{os.path.basename(bag.rstrip('/'))}_{ci}.db3.zstd")
    with open(tmp, "wb") as fo:
        subprocess.run(["zstd", "-dc", "-q", ch], stdout=fo, stderr=subprocess.DEVNULL)
    try:
        for _, _, m in iter_msgs(tmp, {L}):
            ts = str(stamp(m))
            if ts in want:
                img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
                cv2.imwrite(os.path.join(out, "left_rgb", ts + ".png"), cv2.pyrDown(img))
                got += 1
    except Exception as ex:  # truncated chunk: keep what was read
        print(f"chunk {ci}: stopped at {str(ex)[:80]}")
    os.remove(tmp)
    print(f"chunk {ci}: {got}/{len(want)} frames so far", flush=True)
