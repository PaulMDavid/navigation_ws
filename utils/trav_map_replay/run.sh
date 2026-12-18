#!/usr/bin/env bash
# ./run.sh <from s> <to s>, seconds into the 120-420 s window. Needs utils/trav_nav_sim/setup_env.sh once.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
export EXTRA="-v ${DISP:-/mnt/data_drive/rover_vio_data/trav_map/orintwo_1114a_120-420_tex}:/disp:ro -v ${POSES:-$HOME/uni/rover_vio_wt_cuvslam/runs/isaac_cuvslam_stereo_imu@laptop/orintwo_1114a/work/frames.csv}:/poses.csv:ro"
"$here/../trav_nav_sim/env.sh" -c "source /opt/ros/humble/setup.bash; export OUT=/build/replay; mkdir -p \$OUT
  /build/target/release/trav_map_node --ros-args --params-file /ws/src/app_trav_map/config/trav_map.yaml -p stride:=2 ${PARAMS:-} > \$OUT/node.log 2>&1 &
  python3 /ws/utils/trav_map_replay/replay.py $1 $2"
