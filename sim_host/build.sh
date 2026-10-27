#!/usr/bin/env bash
# Build the host simulator with the controller source of the PX4 module (same TiltCore.cpp).
# No FMA contraction and no -march: the arithmetic follows the Python reference operation by operation.
set -e
source "$(dirname "${BASH_SOURCE[0]}")/../scripts/paths.sh"
M=$PX4/src/modules/tiltrotor_ctrl
g++ -O2 -std=c++17 -ffp-contract=off -Wall -Wextra -I"$M" "$ROOT/sim_host/tilt_sim.cpp" "$M/TiltCore.cpp" \
	-o "$ROOT/sim_host/tilt_sim"
echo "built $ROOT/sim_host/tilt_sim"
g++ -O2 -std=c++17 -ffp-contract=off -Wall -Wextra -I"$M" "$ROOT/sim_host/replay_ref.cpp" "$M/TiltCore.cpp" \
	-o "$ROOT/sim_host/replay_ref"
echo "built $ROOT/sim_host/replay_ref"
g++ -O2 -std=c++17 -ffp-contract=off -Wall -Wextra -I"$M" "$ROOT/sim_host/replay_ulog.cpp" "$M/TiltCore.cpp" \
	-o "$ROOT/sim_host/replay_ulog"
echo "built $ROOT/sim_host/replay_ulog"
