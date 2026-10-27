#!/usr/bin/env bash
# SITL campaign runs (world tiltrotor_world, headless, real time), one PX4 + Gazebo instance at a time, each run
# after the CPU guard (other processes below 6 cores).
#   campaign.sh <tag> <path> <scenario> <run> [<run> ...]
#   path      line (straight profile) | circle (TRC_PATH 1, radius 630 m / 2 pi at constant altitude)
#   scenario  s1        airframe 4071 (mocap-like), nominal
#             s2        4071, TRC_DIST 1 (pack S2 disturbances)
#             s3_head   4071, 2.5 m/s steady wind against the initial heading, 1-cos gusts of 1.5 m/s (3 s) at
#                       12, 32, 60 s of the profile, turbulence 0.3 m/s (1 s), seed = run number
#             s3_tail   idem, wind along the initial heading (on the circle the wind is fixed in the world: the vehicle
#                       meets it head on, across and from behind in one lap)
#             gps       airframe 4070 (EKF2 with GPS), nominal
# EXTRA="--param NAME=VALUE ..." adds parameters (e.g. TRC_WIND_EST=0).
# Output: logs/<tag>_<scenario>[_circ]_<run>.ulg (+ .json), results/sitl/<same>.csv (ulog_to_ref.py)
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
TAG=$1 PTH=$2 SC=$3
shift 3
case $PTH in
line) SUF= PATHP=() ;;
circle) SUF=_circ PATHP=(--param TRC_PATH=1) ;;
*) echo "unknown path $PTH"; exit 1 ;;
esac
for K in "$@"; do
	unset TILTROTOR_WIND TILTROTOR_GUST_DIR TILTROTOR_GUST TILTROTOR_TURB
	AF=4071 PARAMS=()
	case $SC in
	s1) ;;
	s2) PARAMS=(--param TRC_DIST=1) ;;
	s3_head | s3_tail)
		[ "$SC" = s3_head ] && s=-1 || s=1
		export TILTROTOR_WIND="0,$(python3 -c "print($s * 2.5)"),0"
		export TILTROTOR_GUST_DIR="0,$s,0" TILTROTOR_GUST="1.5,3,12,32,60" TILTROTOR_TURB="0.3,1.0,$K" ;;
	gps) AF=4070 ;;
	*) echo "unknown scenario $SC"; exit 1 ;;
	esac
	NAME=${TAG}_${SC}${SUF}_$K
	while :; do
		c=$(python3 scripts/other_cpu.py 5)
		python3 -c "import sys; sys.exit(0 if $c < 6 else 1)" && break
		echo "$NAME: waiting, other cores $c ($(date +%T))"; sleep 120
	done
	echo "$NAME: other cores before $c ($(date +%T))"
	scripts/sitl.sh stop > /dev/null
	scripts/sitl.sh start tiltrotor_world "$AF" || { scripts/sitl.sh stop; continue; }
	# shellcheck disable=SC2086
	python3 scripts/trc_flight.py --name "$NAME" --settle 10 --profile 95 "${PARAMS[@]}" "${PATHP[@]}" ${EXTRA:-}
	echo "$NAME: other cores after $(python3 scripts/other_cpu.py 2)"
	scripts/sitl.sh stop > /dev/null
	python3 scripts/ulog_to_ref.py "logs/$NAME.ulg" "results/sitl/$NAME.csv" | tail -1
done
echo "CAMPAIGN DONE"
