#!/usr/bin/env bash
set -euo pipefail

# Laptop stack:
#   Vicon (lab Wi-Fi) -> three EKFs -> three PIDs -> UDP over Mesh LAN

SESSION="${TMUX_SESSION:-rover}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
ROVERS=(roverpi1 roverpi2 roverpi3)

VICON_HOST="${VICON_HOST:-192.168.1.115}"
VICON_BUFFER_SIZE="${VICON_BUFFER_SIZE:-10}"
VICON_NAMESPACE="${VICON_NAMESPACE:-vicon}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-4}"

MESH_FORWARDING="${MESH_FORWARDING:-1}"
LAPTOP_MESH_IP="${LAPTOP_MESH_IP:-0.0.0.0}"
MESH_CMD_PORT="${MESH_CMD_PORT:-42000}"

usage() {
    cat <<EOF
Usage: $0

Required when MESH_FORWARDING=1 (the default):
  MESH_ROVERPI1_IP       roverpi1 Mesh IPv4 address
  MESH_ROVERPI2_IP       roverpi2 Mesh IPv4 address
  MESH_ROVERPI3_IP       roverpi3 Mesh IPv4 address

Optional:
  LAPTOP_MESH_IP         laptop Mesh IPv4 address (default: route automatically)
  MESH_CMD_PORT          UDP destination port on every rover (default: 42000)
  MESH_FORWARDING        set to 0 for local Vicon/EKF/PID testing only
  VICON_HOST             Vicon server on lab Wi-Fi (default: 192.168.1.115)
  VICON_BUFFER_SIZE      Vicon client buffer (default: 10)
  VICON_NAMESPACE        Vicon topic prefix (default: vicon)
  ROS_DOMAIN_ID          laptop ROS domain (default: 4)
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

is_ipv4() {
    local ip="$1"
    local octet
    local -a octets
    [[ "$ip" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]] || return 1
    IFS=. read -r -a octets <<<"$ip"
    for octet in "${octets[@]}"; do
        ((10#$octet <= 255)) || return 1
    done
}

[[ "$SESSION" =~ ^[A-Za-z0-9_-]+$ ]] || die "Invalid TMUX_SESSION: $SESSION"
[[ "$VICON_HOST" =~ ^[A-Za-z0-9_.:-]+$ ]] || die "Invalid VICON_HOST: $VICON_HOST"
[[ "$VICON_BUFFER_SIZE" =~ ^[0-9]+$ ]] || die "VICON_BUFFER_SIZE must be an integer"
[[ "$VICON_NAMESPACE" =~ ^[A-Za-z][A-Za-z0-9_]*$ ]] || die "Invalid VICON_NAMESPACE"
[[ "$ROS_DOMAIN_ID" =~ ^[0-9]+$ ]] || die "ROS_DOMAIN_ID must be an integer"
[[ "$MESH_FORWARDING" == "0" || "$MESH_FORWARDING" == "1" ]] || \
    die "MESH_FORWARDING must be 0 or 1"
if ! [[ "$MESH_CMD_PORT" =~ ^[0-9]+$ ]] || \
    ((MESH_CMD_PORT < 1 || MESH_CMD_PORT > 65535)); then
    die "MESH_CMD_PORT must be in 1..65535"
fi
[[ "$LAPTOP_MESH_IP" == "0.0.0.0" ]] || is_ipv4 "$LAPTOP_MESH_IP" || \
    die "Invalid LAPTOP_MESH_IP: $LAPTOP_MESH_IP"

declare -A ROVER_IPS
if [[ "$MESH_FORWARDING" == "1" ]]; then
    for rover in "${ROVERS[@]}"; do
        variable="MESH_${rover^^}_IP"
        ip="${!variable:-}"
        [[ -n "$ip" ]] || die "$variable is required when MESH_FORWARDING=1"
        is_ipv4 "$ip" || die "Invalid $variable: $ip"
        ROVER_IPS["$rover"]="$ip"
    done
fi

command -v tmux >/dev/null 2>&1 || die "tmux is required"
[[ -f /opt/ros/galactic/setup.bash ]] || die "Missing /opt/ros/galactic/setup.bash"
[[ -f "$WORKSPACE_DIR/install/setup.bash" ]] || \
    die "Missing $WORKSPACE_DIR/install/setup.bash; build vicon_receiver first"
[[ -f "$SCRIPT_DIR/movement_controller/velocity_tracking_controller.py" ]] || \
    die "Missing PID controller"

ROS_ENV_CMD="source /opt/ros/galactic/setup.bash && source \"$WORKSPACE_DIR/install/setup.bash\" && export ROS_DOMAIN_ID=\"$ROS_DOMAIN_ID\""

run_in_pane() {
    local pane="$1"
    local command="$2"
    tmux send-keys -t "$pane" "cd \"$SCRIPT_DIR\" && $ROS_ENV_CMD && $command" C-m
}

echo "Starting laptop stack in tmux session '$SESSION'"
echo "Vicon: $VICON_HOST via lab Wi-Fi"
if [[ "$MESH_FORWARDING" == "1" ]]; then
    echo "Mesh UDP port: $MESH_CMD_PORT"
    for rover in "${ROVERS[@]}"; do
        echo "  $rover -> ${ROVER_IPS[$rover]}:$MESH_CMD_PORT"
    done
else
    echo "Mesh forwarding disabled (local test mode)"
fi

tmux kill-session -t "$SESSION" 2>/dev/null || true
tmux new-session -d -s "$SESSION" -n "vicon"

run_in_pane "$SESSION:vicon.0" \
    "ros2 run vicon_receiver vicon_client --ros-args -p hostname:=\"$VICON_HOST\" -p buffer_size:=\"$VICON_BUFFER_SIZE\" -p namespace:=\"$VICON_NAMESPACE\""

tmux split-window -h -t "$SESSION:vicon"
run_in_pane "$SESSION:vicon.1" \
    "echo 'Check Vicon: ros2 topic list | grep ^/vicon/roverpi'"

for rover in "${ROVERS[@]}"; do
    tmux new-window -t "$SESSION" -n "$rover"
    run_in_pane "$SESSION:$rover.0" \
        "python3 ekf_estimator/ekf_vicon_velocity_estimator.py --ros-args -r __node:=${rover}_ekf -p vicon_topic:=/$VICON_NAMESPACE/$rover/$rover -p velocity_topic:=/$rover/velocity_estimate -p odom_topic:=/$rover/ekf_odom -p child_frame_id:=$rover/base_link_ekf"

    tmux split-window -h -t "$SESSION:$rover"
    run_in_pane "$SESSION:$rover.1" \
        "python3 movement_controller/velocity_tracking_controller.py --ros-args -r __node:=${rover}_velocity_controller -p target_topic:=/$rover/cmd_vel_target -p velocity_estimate_topic:=/$rover/velocity_estimate -p output_topic:=/$rover/cmd_vel -p stale_velocity_fallback:=zero"
    tmux select-layout -t "$SESSION:$rover" even-horizontal >/dev/null
done

if [[ "$MESH_FORWARDING" == "1" ]]; then
    sender_command="python3 mesh_transport/cmd_vel_sender.py --bind-ip=\"$LAPTOP_MESH_IP\" --port=\"$MESH_CMD_PORT\""
    for rover in "${ROVERS[@]}"; do
        sender_command="$sender_command --rover=\"$rover=${ROVER_IPS[$rover]}\""
    done
    tmux new-window -t "$SESSION" -n "mesh"
    run_in_pane "$SESSION:mesh.0" "$sender_command"
fi

tmux select-window -t "$SESSION:vicon"
echo "Laptop stack ready. PID outputs are forwarded over Mesh UDP."

if [[ -n "${TMUX:-}" ]]; then
    tmux switch-client -t "$SESSION"
else
    tmux attach-session -t "$SESSION"
fi
