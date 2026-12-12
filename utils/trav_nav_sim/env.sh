#!/usr/bin/env bash
# env.sh <bash args>: bash in the ROS Humble + Nav2 + Rust container of setup_env.sh. This repo is /ws.
# env: NET (default none = no network at all), MEM, CPUS
ws=$(cd "$(dirname "$0")/../.." && pwd); D=${NAV_TRAV_DIR:-/mnt/data_drive/nav_trav}; m=${MEM:-4g}
exec docker run --rm --memory "$m" --memory-swap "$m" --cpus "${CPUS:-4}" --network "${NET:-none}" --ipc private --shm-size 512m \
  -v "$D/root/usr:/usr" -v "$D/root/opt:/opt" -v "$D/root/var:/var" -v "$D/root/etc:/etc" -v "$D/rust:/rust" -v "$D/build:/build" -v "$ws:/ws" ${EXTRA:-} \
  -e CARGO_HOME=/rust/cargo -e RUSTUP_HOME=/rust/rustup -e CARGO_TARGET_DIR=/build/target \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e CYCLONEDDS_URI=file:///ws/utils/rover_arming/cyclonedds_lo.xml \
  -e ROS_DOMAIN_ID=77 -e TELEOP_PHONE_DOMAIN=78 --entrypoint bash -w /ws navws/nav_relay_test "$@"
