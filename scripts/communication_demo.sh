#!/usr/bin/env bash
# Complete Qt console + communication exercise, with no vehicle drivers.
set -eo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROBOT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$ROBOT_ROOT"
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311
unset ROS_IP ROS_HOSTNAME
DEMO_LOG_DIR="${DEMO_LOG_DIR:-$ROBOT_ROOT/log/platform_demo_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$DEMO_LOG_DIR"
MASTER_PID=""; LINK_PID=""; BRIDGE_PID=""; PANEL_PID=""; TARGETS_PID=""
cleanup() {
  trap - EXIT INT TERM
  for process_id in "$LINK_PID" "$BRIDGE_PID" "$PANEL_PID" "$TARGETS_PID" "$MASTER_PID"; do
    [[ -n "$process_id" ]] || continue
    kill -TERM "$process_id" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 0' INT TERM
if ! timeout 3s rosparam list >/dev/null 2>&1; then
  roscore >"$DEMO_LOG_DIR/roscore.log" 2>&1 & MASTER_PID=$!
  for attempt in {1..40}; do
    if rosparam list >/dev/null 2>&1; then break; fi
    sleep .2
  done
fi
if python3 -c 'import rosnode,sys;sys.exit(0 if rosnode.rosnode_ping("/fod_platform_link",max_count=1,verbose=False) else 1)' >/dev/null 2>&1; then
  echo 'A platform link is already running. Reuse or close that session first.' >&2
  exit 1
fi
if ! rosservice info /gps/keepout/command >/dev/null 2>&1; then
  # Data-only map/target storage; no drivers, navigation goals or fake GPS.
  printf '{"enabled":false}\n' >"$DEMO_LOG_DIR/demo_keepout.json"
  rosrun autolabor_gps_keepout gps_keepout_node.py __name:=communication_targets \
    "_storage_file:=$DEMO_LOG_DIR/demo_keepout.json" >"$DEMO_LOG_DIR/targets.log" 2>&1 & TARGETS_PID=$!
fi
python3 -u "$SCRIPT_DIR/fod_platform_demo.py" "_log_directory:=$DEMO_LOG_DIR" >"$DEMO_LOG_DIR/platform.log" 2>&1 & LINK_PID=$!
if [[ "${OPERATOR_START_RABBITMQ:-false}" == "true" ]]; then
  python3 -u "$SCRIPT_DIR/rabbitmq_gps_goal_bridge.py" </dev/null >"$DEMO_LOG_DIR/legacy_bridge.log" 2>&1 & BRIDGE_PID=$!
fi
rosrun autolabor_operator_gui autolabor_operator_gui_node __name:=communication_demo_ui \
  _enable_rviz:=false _camera_driver:=zed --communication-demo >"$DEMO_LOG_DIR/qt.log" 2>&1 & PANEL_PID=$!
printf 'supervisor=%s\nmaster=%s\nplatform=%s\nlegacy_bridge=%s\nqt=%s\ntargets=%s\n' \
  "$$" "$MASTER_PID" "$LINK_PID" "$BRIDGE_PID" "$PANEL_PID" "$TARGETS_PID" >"$DEMO_LOG_DIR/processes.txt"
printf '%s\n' "$$" >"$DEMO_LOG_DIR/supervisor.pid"
printf '%s\n' "$DEMO_LOG_DIR" >/tmp/agx_platform_demo_current
wait "$PANEL_PID"
