#!/usr/bin/env bash
# Bare sim without ROS: Gazebo world + ArduSub SITL (JSON) + MAVProxy fan-out.
# Usage: scripts/run_sitl.sh [--headless] [--world bluerov2_underwater.world] [--contract path.yaml]
# Ctrl-C stops everything. Logs/eeprom go to <repo>/logs/.
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$REPO_DIR/scripts/env.sh"

HEADLESS=0
WORLD=bluerov2_underwater.world
CONTRACT="$REPO_DIR/config/interface_contract.yaml"
while [ $# -gt 0 ]; do
  case "$1" in
    --headless) HEADLESS=1 ;;
    --world) WORLD="$2"; shift ;;
    --contract) CONTRACT="$2"; shift ;;
    *) echo "unknown arg: $1"; exit 1 ;;
  esac
  shift
done

# Pull SITL/MAVLink settings out of the contract
eval "$(python3 - "$CONTRACT" <<'EOF'
import sys, yaml
c = yaml.safe_load(open(sys.argv[1]))
s, m = c["sitl"], c["mavlink"]
print(f'SITL_DEFAULTS={s["defaults"]}')
print(f'SITL_VEHICLE_PARAMS={s["vehicle_params"]}')
print(f'SITL_HOME={s["home"]}')
print(f'SITL_INSTANCE={s["instance"]}')
print(f'SITL_MASTER={m["sitl_master"]}')
print('MAVPROXY_OUTS="' + " ".join(f"--out {u}" for u in m["outputs"].values()) + '"')
EOF
)"

LOG_DIR="$REPO_DIR/logs"; mkdir -p "$LOG_DIR"
PIDS=()
cleanup() {
  trap - INT TERM EXIT
  kill "${PIDS[@]}" 2>/dev/null
  sleep 1
  kill -9 "${PIDS[@]}" 2>/dev/null   # ardusub ignores TERM/INT while blocked waiting for Gazebo
  wait 2>/dev/null
}
trap cleanup INT TERM EXIT

GZ_ARGS=(-r -v 2 "$WORLD"); [ "$HEADLESS" = 1 ] && GZ_ARGS=(-s "${GZ_ARGS[@]}")
gz sim "${GZ_ARGS[@]}" > "$LOG_DIR/gz.log" 2>&1 & PIDS+=($!)

# -w wipes eeprom so sub.parm defaults always apply; SITL waits for Gazebo on JSON port 9002
(cd "$LOG_DIR" && exec "$ARDUSUB_BIN" -S -w -M JSON -I"$SITL_INSTANCE" \
    --home "$SITL_HOME" \
    --defaults "$ARDUPILOT_DIR/$SITL_DEFAULTS,$REPO_DIR/$SITL_VEHICLE_PARAMS" --sim-address=127.0.0.1) > "$LOG_DIR/ardusub.log" 2>&1 & PIDS+=($!)

sleep 2   # let SITL open its TCP port
# shellcheck disable=SC2086
(cd "$LOG_DIR" && exec "$MAVPROXY_BIN" --master "$SITL_MASTER" $MAVPROXY_OUTS \
    --non-interactive --state-basedir "$LOG_DIR" --default-modules=) > "$LOG_DIR/mavproxy.log" 2>&1 & PIDS+=($!)

echo "[run_sitl] world=$WORLD headless=$HEADLESS  logs: $LOG_DIR/{gz,ardusub,mavproxy}.log"
echo "[run_sitl] MAVLink outs: $MAVPROXY_OUTS"
wait -n "${PIDS[@]}"
echo "[run_sitl] a process exited; shutting down"
