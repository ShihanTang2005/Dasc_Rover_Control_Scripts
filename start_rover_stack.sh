#!/usr/bin/env bash
set -euo pipefail

# Laptop stack:
#   Vicon (lab Wi-Fi) -> three EKFs -> three PIDs -> ROS 2 DDS over Mesh LAN

SESSION="${TMUX_SESSION:-rover}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
ROVERS=(roverpi1 roverpi2 roverpi3)

# Body-frame correction from each raw Vicon object origin to the calibrated
# rover center. Body x is forward and body y is left, in meters.
declare -A VICON_TO_CENTER_X_M=(
    [roverpi1]="0.0218"
    [roverpi2]="-0.0037"
    [roverpi3]="-0.0273"
)
declare -A VICON_TO_CENTER_Y_M=(
    [roverpi1]="0.0090"
    [roverpi2]="0.0144"
    [roverpi3]="-0.0069"
)

# Calibrated physical output limits. PID and feedforward gains use the original
# defaults declared in movement_controller/velocity_tracking_controller.py.
declare -A V_OUT_MAX=(
    [roverpi1]="1.2313"
    [roverpi2]="1.2857"
    [roverpi3]="1.3135"
)
declare -A W_OUT_MAX=(
    [roverpi1]="3.5008"
    [roverpi2]="3.8472"
    [roverpi3]="3.9351"
)

VICON_HOST="${VICON_HOST:-192.168.1.115}"
VICON_INTERFACE="${VICON_INTERFACE:-wlo1}"
VICON_PORT="${VICON_PORT:-801}"
VICON_ROUTE_MODE="${VICON_ROUTE_MODE:-fix}"
VICON_BUFFER_SIZE="${VICON_BUFFER_SIZE:-10}"
VICON_NAMESPACE="${VICON_NAMESPACE:-vicon}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-4}"
ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$SCRIPT_DIR/fastdds_mesh.xml}"

usage() {
    cat <<EOF
Usage: $0

Optional:
  VICON_HOST             Vicon server on lab Wi-Fi (default: 192.168.1.115)
  VICON_INTERFACE        lab interface for Vicon (default: wlo1)
  VICON_PORT             Vicon DataStream TCP port (default: 801)
  VICON_ROUTE_MODE       fix its /32 host route or check only (default: fix)
  VICON_BUFFER_SIZE      Vicon client buffer (default: 10)
  VICON_NAMESPACE        Vicon topic prefix (default: vicon)
  ROS_DOMAIN_ID          shared laptop/rover ROS domain (default: 4)
  ROS_LOCALHOST_ONLY     must be 0 for Mesh DDS (default: 0)
  RMW_IMPLEMENTATION     must be rmw_fastrtps_cpp (default: rmw_fastrtps_cpp)
  FASTRTPS_DEFAULT_PROFILES_FILE
                         Fast DDS Mesh profile (default: fastdds_mesh.xml)
  TMUX_SESSION           tmux session name (default: rover)
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    usage
    exit 0
fi
if [[ $# -ne 0 ]]; then
    usage >&2
    exit 2
fi

die() {
    echo "$*" >&2
    exit 2
}

[[ "$SESSION" =~ ^[A-Za-z0-9_-]+$ ]] || die "Invalid TMUX_SESSION: $SESSION"
[[ "$VICON_HOST" =~ ^[A-Za-z0-9_.:-]+$ ]] || die "Invalid VICON_HOST: $VICON_HOST"
[[ "$VICON_INTERFACE" =~ ^[A-Za-z0-9_.:-]+$ ]] || die "Invalid VICON_INTERFACE"
[[ "$VICON_PORT" =~ ^[0-9]+$ ]] || die "Invalid VICON_PORT"
[[ "$VICON_ROUTE_MODE" == "fix" || "$VICON_ROUTE_MODE" == "check" ]] || \
    die "VICON_ROUTE_MODE must be fix or check"
[[ "$VICON_BUFFER_SIZE" =~ ^[0-9]+$ ]] || die "VICON_BUFFER_SIZE must be an integer"
[[ "$VICON_NAMESPACE" =~ ^[A-Za-z][A-Za-z0-9_]*$ ]] || die "Invalid VICON_NAMESPACE"
[[ "$ROS_DOMAIN_ID" =~ ^[0-9]+$ ]] || die "ROS_DOMAIN_ID must be an integer"
[[ "$ROS_LOCALHOST_ONLY" == "0" ]] || \
    die "ROS_LOCALHOST_ONLY must be 0 so rover DDS participants are reachable"
[[ "$RMW_IMPLEMENTATION" == "rmw_fastrtps_cpp" ]] || \
    die "This stack requires Fast DDS: export RMW_IMPLEMENTATION=rmw_fastrtps_cpp"

command -v tmux >/dev/null 2>&1 || die "tmux is required"
command -v python3 >/dev/null 2>&1 || die "python3 is required for Vicon network checks"
[[ -f /opt/ros/galactic/setup.bash ]] || die "Missing /opt/ros/galactic/setup.bash"
[[ -f "$WORKSPACE_DIR/install/setup.bash" ]] || \
    die "Missing $WORKSPACE_DIR/install/setup.bash; build vicon_receiver first"
[[ -f "$SCRIPT_DIR/movement_controller/velocity_tracking_controller.py" ]] || \
    die "Missing PID controller"
[[ -f "$FASTRTPS_DEFAULT_PROFILES_FILE" ]] || \
    die "Missing Fast DDS profile: $FASTRTPS_DEFAULT_PROFILES_FILE"
[[ -f "$SCRIPT_DIR/vicon_preflight.py" ]] || die "Missing Vicon network checker"

# Validate before replacing an existing stack. A DDS interface whitelist does
# not select the interface used by the Vicon SDK's separate TCP connection.
python3 "$SCRIPT_DIR/vicon_preflight.py" \
    --host "$VICON_HOST" --port "$VICON_PORT" \
    --interface "$VICON_INTERFACE" --route-mode "$VICON_ROUTE_MODE" || \
    die "Vicon network check failed; existing tmux session was left running"

VICON_ENDPOINT="$VICON_HOST"
if [[ "$VICON_HOST" != *:* ]]; then
    VICON_ENDPOINT="$VICON_HOST:$VICON_PORT"
fi

ROS_ENV_CMD="source /opt/ros/galactic/setup.bash && source \"$WORKSPACE_DIR/install/setup.bash\" && export ROS_DOMAIN_ID=\"$ROS_DOMAIN_ID\" ROS_LOCALHOST_ONLY=\"$ROS_LOCALHOST_ONLY\" RMW_IMPLEMENTATION=\"$RMW_IMPLEMENTATION\" FASTRTPS_DEFAULT_PROFILES_FILE=\"$FASTRTPS_DEFAULT_PROFILES_FILE\""

run_in_pane() {
    local pane="$1"
    local command="$2"
    tmux send-keys -t "$pane" "cd \"$SCRIPT_DIR\" && $ROS_ENV_CMD && $command" C-m
}

echo "Starting laptop stack in tmux session '$SESSION'"
echo "Vicon: $VICON_ENDPOINT via $VICON_INTERFACE"
echo "ROS 2 DDS: domain $ROS_DOMAIN_ID via $RMW_IMPLEMENTATION"
echo "Fast DDS profile: $FASTRTPS_DEFAULT_PROFILES_FILE"

tmux kill-session -t "$SESSION" 2>/dev/null || true
tmux new-session -d -s "$SESSION" -n "vicon"

run_in_pane "$SESSION:vicon.0" \
    "ros2 run vicon_receiver vicon_client --ros-args -p hostname:=\"$VICON_ENDPOINT\" -p buffer_size:=\"$VICON_BUFFER_SIZE\" -p namespace:=\"$VICON_NAMESPACE\""

tmux split-window -h -t "$SESSION:vicon"
run_in_pane "$SESSION:vicon.1" \
    "echo 'Check Vicon: ros2 topic list | grep ^/vicon/roverpi'"

window_index=1
for rover in "${ROVERS[@]}"; do
    tmux new-window -d -t "$SESSION:$window_index" -n "$rover"
    run_in_pane "$SESSION:$rover.0" \
        "python3 ekf_estimator/ekf_vicon_velocity_estimator.py --ros-args -r __node:=${rover}_ekf -p vicon_topic:=/$VICON_NAMESPACE/$rover/$rover -p velocity_topic:=/$rover/velocity_estimate -p odom_topic:=/$rover/ekf_odom -p child_frame_id:=$rover/base_link_ekf -p vicon_to_center_x_m:=${VICON_TO_CENTER_X_M[$rover]} -p vicon_to_center_y_m:=${VICON_TO_CENTER_Y_M[$rover]}"

    tmux split-window -h -t "$SESSION:$rover"
    run_in_pane "$SESSION:$rover.1" \
        "python3 movement_controller/velocity_tracking_controller.py --ros-args -r __node:=${rover}_velocity_controller -p target_topic:=/$rover/cmd_vel_target -p velocity_estimate_topic:=/$rover/velocity_estimate -p output_topic:=/$rover/cmd_vel -p stale_velocity_fallback:=zero -p v_out_max:=${V_OUT_MAX[$rover]} -p w_out_max:=${W_OUT_MAX[$rover]}"
    tmux select-layout -t "$SESSION:$rover" even-horizontal >/dev/null
    window_index=$((window_index + 1))
done

tmux select-window -t "$SESSION:vicon"
echo "Laptop stack ready. PID outputs are published over ROS 2 DDS."

if [[ -n "${TMUX:-}" ]]; then
    tmux switch-client -t "$SESSION"
else
    tmux attach-session -t "$SESSION"
fi
