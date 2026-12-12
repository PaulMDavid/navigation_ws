#!/usr/bin/env bash
# Runs in the container (run.sh). Starts every process of the chain, then check.py.
source /opt/ros/humble/setup.bash
mkdir -p /workspace/src /workspace/install/share/ament_index/resource_index/packages "$OUT"
ln -sfn /ws/src/app_nav2 /workspace/src/app_nav2
ln -sfn /ws/src/app_nav2 /workspace/install/share/app_nav2     # a package share, without colcon
touch /workspace/install/share/ament_index/resource_index/packages/app_nav2
export AMENT_PREFIX_PATH=/workspace/install:$AMENT_PREFIX_PATH PYTHONUNBUFFERED=1
T="--ros-args --params-file /ws/src/app_teleop/config/teleop.yaml"
declare -A pids
start() { local n=$1; shift; "$@" > "$OUT/$n.log" 2>&1 & pids[$n]=$!; }
start rover  python3 /ws/utils/trav_nav_sim/fake_rover.py
start trav   "$NODE" --ros-args --params-file /ws/src/app_trav_map/config/trav_map.yaml -p stride:=2
cd /ws/src/app_teleop
start mux    python3 teleop_mux.py $T -p source:=phone -p initial_mode:=stop -p nav_angular_sign:="$SIGN"
start relay  python3 nav_relay.py $T
start nav2   ros2 launch /ws/src/app_nav2/launch/nav2_trav.launch.py
python3 /ws/utils/trav_nav_sim/check.py "$@"; rc=$?
for n in "${!pids[@]}"; do kill -0 "${pids[$n]}" 2>/dev/null || { echo "INVALID: $n died"; tail -5 "$OUT/$n.log"; rc=2; }; done
kill "${pids[@]}" 2>/dev/null
exit $rc
