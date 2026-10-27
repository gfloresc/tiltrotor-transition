#!/usr/bin/env bash
# Fly a tiltrotor_ctrl run with the Gazebo GUI open and record the GUI's 3D view.
#   gz_record.sh <run name> [airframe (default 4071)] [extra trc_flight.py args]
# PX4 and the gz server run headless as in every batch (scripts/sitl.sh), here at SIM_SPEED 0.4 (lockstep: the same
# flight in simulation time) so that the GUI renders every frame; the GUI (scripts/gz_gui_record.config) is a
# separate client that only renders. scripts/gz_capture.py points the camera at the vehicle and saves the GUI's own
# render at 25 frames per simulated second (other windows on the screen never enter the video).
# Video: results/sitl/videos/<run>_gazebo.mp4 (real speed); ULog and table as in any run.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
NAME=$1; AIRFRAME=${2:-4071}; shift; [ $# -gt 0 ] && shift
export DISPLAY=${DISPLAY:-:0}
export SIM_SPEED=${SIM_SPEED:-0.4}
OUT=results/sitl/videos/${NAME}_gazebo.mp4
FRAMES=${FRAMES:-$PWD/logs/gz_frames_$NAME}
rm -rf "$FRAMES"; mkdir -p "$FRAMES" results/sitl/videos

scripts/sitl.sh start tiltrotor_world "$AIRFRAME" || exit 1
setsid nohup gz sim -g --gui-config "$PWD/scripts/gz_gui_record.config" > logs/gz_gui.log 2>&1 < /dev/null &
sleep 15
python3 scripts/gz_capture.py --outdir "$FRAMES" --video "$OUT" &
CAP_PID=$!

python3 scripts/trc_flight.py --name "$NAME" --settle 10 --profile 95 --speed "$SIM_SPEED" "$@"

touch "$FRAMES/STOP"; wait $CAP_PID
pkill -f '^(ruby [^ ]*)?gz sim -g' 2> /dev/null
scripts/sitl.sh stop > /dev/null
python3 scripts/ulog_to_ref.py "logs/$NAME.ulg"
rm -rf "$FRAMES"
echo "video: $OUT"
