#!/usr/bin/env bash
# On orintwo: start Nav2 cut off from the wheels, ask only the planner for paths, stop it again. No navigation goal is sent.
# Nav2's output is renamed to /nav2_test/cmd_vel, which nothing reads. Refuses to start if anything listens to /cmd_vel,
# or if teleop_mux is not in stop.
set -uo pipefail
ws=${WS:-/mnt/ssd/pdavid/navigation_ws}; here=$(cd "$(dirname "$0")" && pwd); out=${1:?output folder}; mkdir -p "$out"
R="docker exec -i app_nav_relay_container bash -c"
S="source /opt/ros/humble/setup.bash"
$R "$S; ros2 topic info /cmd_vel" 2>&1 | grep -q "Subscription count: 0" || { echo "REFUSED: something reads /cmd_vel"; exit 3; }
$R "$S; timeout 10 ros2 topic echo --once --full-length /teleop/state" 2>&1 | grep -q '"mode": "stop"' || { echo "REFUSED: teleop_mux is not in stop"; exit 3; }
tmp=$(mktemp -d "$out/nav2src.XXXX"); cp -r "$ws/src/app_nav2" "$tmp/"
sed -i "s#'cmd_vel_auto'#'/nav2_test/cmd_vel'#g" "$tmp/app_nav2/launch/navigation.launch.py"
[ "$(grep -v '^#' "$tmp/app_nav2/launch/navigation.launch.py" | grep -c cmd_vel_auto)" = 0 ] || { echo "REFUSED: renaming failed"; exit 3; }
trap 'docker rm -f nav2_plan_only >/dev/null 2>&1' EXIT
docker run -d --rm --name nav2_plan_only --network host --ipc host -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID=0 \
  -e CYCLONEDDS_URI=file:///etc/cyclonedds.xml -v "$ws/src/config/dds/cyclonedds.xml:/etc/cyclonedds.xml:ro" -v "$tmp/app_nav2:/workspace/src/app_nav2" \
  navbringup-app_nav2 ros2 launch app_nav2 nav2_trav.launch.py >/dev/null
$R "$S; python3 -" < "$here/plan_only.py"; rc=$?
docker stats --no-stream --format '{{.Name}} {{.CPUPerc}} {{.MemUsage}}' | grep -E 'nav2|trav|cuvslam'
docker logs nav2_plan_only > "$out/nav2.log" 2>&1
exit $rc
