#!/usr/bin/env bash
# On orintwo: run.sh <out folder> [seconds]. WS = deployed navigation_ws
ws=${WS:-/mnt/ssd/pdavid/navigation_ws}; here=$(cd "$(dirname "$0")" && pwd); mkdir -p "$1"; out=$(cd "$1" && pwd)
exec docker run --rm --name trav_map_live --network host --ipc host -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID=0 \
  -e CYCLONEDDS_URI=file:///etc/cyclonedds.xml -v "$ws/src/config/dds/cyclonedds.xml:/etc/cyclonedds.xml:ro" \
  -v "$ws/src/app_teleop:/workspace/app_teleop:ro" -v "$here:/t:ro" -v "$out:/out" navbringup-app_nav_relay \
  bash -c "source /opt/ros/humble/setup.bash && python3 /t/live.py /out ${2:-60}"
