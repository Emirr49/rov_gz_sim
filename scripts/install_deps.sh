#!/usr/bin/env bash
# Idempotent installer for rov_sim: ROS 2 Jazzy + Gazebo Harmonic + MAVROS + ArduSub SITL + sim_ws.
# Safe to re-run. Also used by docker/Dockerfile (runs as a non-root user with passwordless sudo).
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SIM_WS="${SIM_WS:-$HOME/sim_ws}"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
ARDUPILOT_TAG="${ARDUPILOT_TAG:-Sub-4.7.3}"   # = ArduSub-stable as of 2026-12
AP_VENV="$HOME/venv-ardupilot"
export GZ_VERSION=harmonic
export DEBIAN_FRONTEND=noninteractive

SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"
log() { printf '\n\033[1;34m[install_deps] %s\033[0m\n' "$*"; }

# --- 1. ROS 2 apt source -------------------------------------------------------
log "Base tools + ROS 2 apt source"
$SUDO apt-get update
$SUDO apt-get install -y --no-install-recommends curl git lsb-release software-properties-common locales python3-pip
if ! ls /etc/apt/sources.list.d/ 2>/dev/null | grep -q ros2; then
  $SUDO add-apt-repository -y universe
  ver=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F'"' '{print $4}')
  curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.$(. /etc/os-release && echo "$VERSION_CODENAME")_all.deb"
  $SUDO dpkg -i /tmp/ros2-apt-source.deb
  $SUDO apt-get update
fi

# --- 2. apt packages (Gazebo Harmonic comes in via ros-jazzy-ros-gz vendor packages) ---
log "apt packages"
$SUDO apt-get install -y \
  ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-mavros ros-jazzy-mavros-extras \
  ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-cv-bridge \
  python3-colcon-common-extensions python3-rosdep python3-vcstool \
  rapidjson-dev libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav gstreamer1.0-gl

# --- 3. MAVROS geographiclib datasets ---------------------------------------------
if [ ! -d /usr/share/GeographicLib/geoids ]; then
  log "GeographicLib datasets"
  $SUDO /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh
fi

# --- 4. rosdep ----------------------------------------------------------------------
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || $SUDO rosdep init
rosdep update

# --- 5. pip: OpenCV with ArucoDetector (apt has 4.6), numpy 1.x for Jazzy cv_bridge ---
log "pip packages (user site, shadows apt cv2)"
python3 -m pip install --user --break-system-packages \
  "numpy<2" "opencv-contrib-python==4.10.0.84" pymavlink

# --- 6. ArduSub SITL ------------------------------------------------------------
if [ ! -d "$ARDUPILOT_DIR/.git" ]; then
  log "Cloning ArduPilot $ARDUPILOT_TAG"
  git clone --branch "$ARDUPILOT_TAG" --depth 1 --recurse-submodules --shallow-submodules \
    https://github.com/ArduPilot/ardupilot.git "$ARDUPILOT_DIR"
elif [ "$(git -C "$ARDUPILOT_DIR" rev-parse HEAD)" != \
       "$(git -C "$ARDUPILOT_DIR" rev-parse -q --verify "$ARDUPILOT_TAG^{commit}" || echo none)" ]; then
  # compare commits, not tag names: several tags (e.g. APMrover2-beta) share one commit
  log "Switching ArduPilot to $ARDUPILOT_TAG"
  git -C "$ARDUPILOT_DIR" fetch --depth 1 origin tag "$ARDUPILOT_TAG"
  git -C "$ARDUPILOT_DIR" checkout -f "$ARDUPILOT_TAG"
  git -C "$ARDUPILOT_DIR" submodule update --init --recursive --depth 1
  rm -rf "$ARDUPILOT_DIR/build"
fi
if [ ! -x "$AP_VENV/bin/mavproxy.py" ]; then
  log "ArduPilot prereqs (creates $AP_VENV, may edit ~/.profile and ~/.bashrc)"
  for f in .bashrc .profile; do
    touch "$HOME/$f"; cp "$HOME/$f" "/tmp/$f.before_ardupilot"
    # the prereqs script appends without a leading newline; don't let it glue onto our last line
    [ -z "$(tail -c1 "$HOME/$f")" ] || echo >> "$HOME/$f"
  done
  # DO_PYTHON_VENV_ENV=0: don't auto-activate the ArduPilot venv in every shell (would hijack ROS's python)
  (cd "$ARDUPILOT_DIR" && SKIP_AP_EXT_ENV=1 SKIP_AP_GRAPHIC_ENV=1 SKIP_AP_COV_ENV=1 \
     SKIP_AP_GIT_CHECK=1 SKIP_AP_COMPLETION_ENV=1 DO_AP_STM_ENV=0 DO_PYTHON_VENV_ENV=0 \
     Tools/environment_install/install-prereqs-ubuntu.sh -y)
  # belt and braces, in case a future script ignores DO_PYTHON_VENV_ENV
  sed -i '/venv-ardupilot\/bin\/activate/ s/^/# disabled by rov_sim: /' "$HOME/.bashrc" "$HOME/.profile"
  for f in .bashrc .profile; do
    log "~/$f changes made by ArduPilot prereqs:"
    diff -u "/tmp/$f.before_ardupilot" "$HOME/$f" || true
  done
fi
if [ ! -x "$ARDUPILOT_DIR/build/sitl/bin/ardusub" ]; then
  log "Building ardusub (SITL)"
  (source "$AP_VENV/bin/activate" && cd "$ARDUPILOT_DIR" \
     && ./waf configure --board sitl && ./waf sub)
fi

# --- 7. sim_ws: ardupilot_gazebo + bluerov2_gz (+ this repo) -----------------------
log "sim_ws"
mkdir -p "$SIM_WS/src"
vcs import --input "$REPO_DIR/sim.repos" "$SIM_WS/src"
ln -sfn "$REPO_DIR" "$SIM_WS/src/rov_sim"
set +u; source /opt/ros/jazzy/setup.bash; set -u
# gz-* keys are satisfied by the ros-jazzy gz vendor packages, not osrf's libgz-*-dev
rosdep install --from-paths "$SIM_WS/src" --ignore-src -y --rosdistro jazzy \
  --skip-keys "gz-cmake3 gz-sim8"
(cd "$SIM_WS" && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo)

log "Done. In each new terminal:  source $REPO_DIR/scripts/env.sh"