#!/usr/bin/env bash
# ROS Humble + Nav2 + Rust for run.sh, kept on the data drive: the laptop's root disk is full, so
# /usr, /opt, /var and /etc of the container are bind mounts there. Then builds the trav_map node.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd); D=${NAV_TRAV_DIR:-/mnt/data_drive/nav_trav}
mkdir -p "$D"/{root,rust,build}
[[ -d $D/root/usr ]] || docker run --rm --memory 2g -v "$D:/out" navws/nav_relay_test bash -c 'for d in usr opt var etc; do cp -a /$d /out/root/; done'
NET=bridge "$here/env.sh" -c '
  set -e; cd /ws
  if ! ls /opt/ros/humble/share | grep -q nav2_smac; then apt-get update -qq
    DEBIAN_FRONTEND=noninteractive apt-get install -y -q --no-install-recommends ros-humble-navigation2 ros-humble-nav2-bringup \
      ros-humble-nav2-smac-planner ros-humble-nav2-regulated-pure-pursuit-controller libclang-dev clang curl; fi
  [ -x /rust/cargo/bin/cargo ] || curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal --no-modify-path
  export PATH=/rust/cargo/bin:$PATH; source src/app_trav_map/msgs.env; source /opt/ros/humble/setup.bash
  cargo test --release --manifest-path src/app_trav_map/Cargo.toml
  cargo build --release -j4 --manifest-path src/app_trav_map/node/Cargo.toml'
