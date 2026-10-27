# Common paths of the shell scripts (sourced): the repository root is the parent of scripts/.
#   S     scripts directory
#   ROOT  repository root (logs/, results/ live here); exported as TRC_ROOT for the Gazebo plugins
#   PX4   PX4-Autopilot tree: $PX4_DIR if set, else <root>/PX4-Autopilot
S=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(dirname "$S")
PX4=${PX4_DIR:-$ROOT/PX4-Autopilot}
export TRC_ROOT=$ROOT
# airframe of the SITL experiments (env TRC_AIRFRAME): 4020 = stock gz_tiltrotor (smoke test),
# 4070 = tiltrotor_t1 (vehicle of Table I of the paper, EKF2 with GPS), 4071 = the same with mocap-like external vision
AIRFRAME=${TRC_AIRFRAME:-4070}
case "$AIRFRAME" in
4020) SIM_TARGET=gz_tiltrotor ;;
4071) SIM_TARGET=gz_tiltrotor_t1 ;;
*) SIM_TARGET=gz_tiltrotor_t1 ;;
esac
