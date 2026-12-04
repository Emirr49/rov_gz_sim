# Usage: source scripts/env.sh   (do NOT execute)
_ROV_SIM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/sim_ws/install/setup.bash" ] && source "$HOME/sim_ws/install/setup.bash"

export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_VERSION=harmonic
export ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
export ARDUSUB_BIN="$ARDUPILOT_DIR/build/sitl/bin/ardusub"
export MAVPROXY_BIN="$HOME/venv-ardupilot/bin/mavproxy.py"   # venv path, never activated
export ROV_SIM_DIR="$_ROV_SIM_DIR"
# Gazebo GUI renders black under Wayland otherwise
[ "${XDG_SESSION_TYPE:-}" = "wayland" ] && export QT_QPA_PLATFORM=xcb
unset _ROV_SIM_DIR