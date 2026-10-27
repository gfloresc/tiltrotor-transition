#!/usr/bin/env bash
# Record the camera frames of the video runs (method of the multi-rotor project): world tiltrotor_world_video
# (scripts/make_video_world.py), Gazebo server with offscreen rendering on the GPU (no window), real time; PX4
# attaches to it through scripts/sitl.sh. The flight is the same as in the campaign (trc_flight.py, settle 10 s,
# profile 95 s); the camera adds no physics.
#   record_videos.sh <scenario> [<scenario> ...]
#   s1        airframe 4071 (mocap-like), nominal
#   s2        4071, TRC_DIST 1 (pack S2 disturbances)
#   s3_head   4071, 2.5 m/s head wind, gusts of 1.5 m/s at 12, 32, 60 s, turbulence 0.3 m/s (seed 1)
#   s3_tail   idem, tail wind
#   gps       airframe 4070 (EKF2 with GPS), nominal
#   s1_clean  s1 in the world without markers and with a 2400 x 2025 camera (stills for the paper)
#   circle    4071, nominal profile flown on a circle of radius 630 m / 2 pi at constant altitude (TRC_PATH 1)
#   circle_wind  idem with the wind of s3_head (fixed in the world: head wind at the start, then across and from
#             behind along the lap)
# Output: logs/video/<scenario>.ulg (+ .json) and logs/video/frames_<scenario>/ (JPEG + frames.csv, simulation time);
# circle worlds also logs/video/frames_<scenario>_far/ (far follow camera) and _wide/ (fixed camera, whole circle)
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
ROOT=$PWD
PX4=$ROOT/PX4-Autopilot
OUT=$ROOT/logs/video
# gz-transport on the loopback only (as PX4 sets it): a WiFi change must not cut the server from PX4
export GZ_IP=127.0.0.1
mkdir -p "$OUT"
# shellcheck disable=SC1091
source scripts/gpu_env.sh
python3 scripts/make_video_world.py > /dev/null
python3 scripts/make_video_world.py circle > /dev/null
python3 scripts/make_video_world.py clean > /dev/null

for SC in "$@"; do
	unset TILTROTOR_WIND TILTROTOR_GUST_DIR TILTROTOR_GUST TILTROTOR_TURB
	AF=4071; PARAMS=(); WORLD=tiltrotor_world_video
	case $SC in
	s1) ;;
	s1_clean) WORLD=tiltrotor_world_video_clean ;;
	s2) PARAMS=(--param TRC_DIST=1) ;;
	s3_head | s3_tail)
		[ "$SC" = s3_head ] && s=-1 || s=1
		export TILTROTOR_WIND="0,$(python3 -c "print($s * 2.5)"),0"
		export TILTROTOR_GUST_DIR="0,$s,0" TILTROTOR_GUST="1.5,3,12,32,60" TILTROTOR_TURB="0.3,1.0,1" ;;
	gps) AF=4070 ;;
	circle) PARAMS=(--param TRC_PATH=1); WORLD=tiltrotor_world_video_circle ;;
	circle_wind)
		PARAMS=(--param TRC_PATH=1); WORLD=tiltrotor_world_video_circle
		export TILTROTOR_WIND="0,-2.5,0" TILTROTOR_GUST_DIR="0,-1,0" TILTROTOR_GUST="1.5,3,12,32,60" \
			TILTROTOR_TURB="0.3,1.0,1" ;;
	*) echo "unknown scenario $SC"; exit 1 ;;
	esac
	while :; do
		c=$(python3 scripts/other_cpu.py 5)
		python3 -c "import sys; sys.exit(0 if $c < 6 else 1)" && break
		echo "$SC: waiting, other cores $c ($(date +%T))"; sleep 120
	done
	echo "$SC: other cores before $c, GPU $GPU_NAME"
	scripts/sitl.sh stop > /dev/null
	( set +u; source "$PX4/build/px4_sitl_default/rootfs/gz_env.sh" && setsid nohup env -u DISPLAY \
		gz sim -s -r --headless-rendering "$PX4/Tools/simulation/gz/worlds/$WORLD.sdf" \
		> "$OUT/gz_$SC.log" 2>&1 < /dev/null & )
	sleep 6
	scripts/sitl.sh start "$WORLD" "$AF" || { scripts/sitl.sh stop; continue; }
	rm -rf "$OUT/frames_$SC" "$OUT/frames_${SC}_wide" "$OUT/frames_${SC}_far"
	python3 scripts/record_camera.py "$OUT/frames_$SC" &
	REC=$!
	REC2= REC3=
	if [ "$WORLD" = tiltrotor_world_video_circle ]; then
		python3 scripts/record_camera.py "$OUT/frames_${SC}_wide" /trc_wide &
		REC2=$!
		python3 scripts/record_camera.py "$OUT/frames_${SC}_far" /trc_far &
		REC3=$!
	fi
	python3 scripts/trc_flight.py --name "$SC" --outdir "$OUT" --settle 10 --profile 95 "${PARAMS[@]}"
	kill -TERM $REC $REC2 $REC3; wait $REC $REC2 $REC3
	echo "$SC: other cores after $(python3 scripts/other_cpu.py 2)"
	scripts/sitl.sh stop > /dev/null
	python3 scripts/ulog_to_ref.py "$OUT/$SC.ulg" "$OUT/$SC.csv"
	echo "$SC: $(($(wc -l < "$OUT/frames_$SC/frames.csv") - 1)) frames"
done
echo "RECORD DONE"
