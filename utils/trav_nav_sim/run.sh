#!/usr/bin/env bash
# ./run.sh [scenario...]   env: SIGN (nav_angular_sign, default -1.0), SEED, UNKNOWN (NAV2_ALLOW_UNKNOWN), ROLL (m)
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
export SIGN=${SIGN:--1.0} SEED=${SEED:-0}
NET=none MEM=${MEM:-5g} CPUS=${CPUS:-8} "$here/env.sh" -c "NAV2_ALLOW_UNKNOWN=${UNKNOWN:-true} ROLL=${ROLL:-0} SIGN=$SIGN SEED=$SEED OUT=/build/sim_logs NODE=/build/target/release/trav_map_node /ws/utils/trav_nav_sim/inside.sh $*"
