#!/usr/bin/env bash
set -eo pipefail

# Run this on exactly one physical rover. The receiver converts Mesh UDP into
# the rover-local /cmd_vel topic consumed by its actuator bridge.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/galactic/setup.bash}"

usage() {
    cat <<EOF
Usage: $0 roverpi1|roverpi2|roverpi3

Environment:
  MESH_BIND_IP           rover Mesh IPv4 to bind (default: 0.0.0.0)
  MESH_CMD_PORT          UDP port (default: 42000)
  LAPTOP_MESH_IP         if set, reject packets from any other source IP
  CMD_VEL_TOPIC          local actuator topic (default: /cmd_vel)
  CMD_TIMEOUT_SEC        link-loss stop timeout (default: 0.25)
  ROS_SETUP              ROS setup file (default: /opt/ros/galactic/setup.bash)
  ROS_DOMAIN_ID          rover-local ROS domain (default: 4)
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    usage
    exit 0
fi

ROVER_NAME="${1:-}"
case "$ROVER_NAME" in
    roverpi1|roverpi2|roverpi3)
        ;;
    *)
        usage >&2
        exit 2
        ;;
esac

MESH_BIND_IP="${MESH_BIND_IP:-0.0.0.0}"
MESH_CMD_PORT="${MESH_CMD_PORT:-42000}"
LAPTOP_MESH_IP="${LAPTOP_MESH_IP:-}"
CMD_VEL_TOPIC="${CMD_VEL_TOPIC:-/cmd_vel}"
CMD_TIMEOUT_SEC="${CMD_TIMEOUT_SEC:-0.25}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-4}"

[[ -f "$ROS_SETUP" ]] || {
    echo "Missing ROS setup: $ROS_SETUP" >&2
    exit 1
}

# ROS Galactic setup scripts are not compatible with nounset while sourcing.
# shellcheck disable=SC1090
source "$ROS_SETUP"
set -u
export ROS_DOMAIN_ID

ARGS=(
    --rover "$ROVER_NAME"
    --bind-ip "$MESH_BIND_IP"
    --port "$MESH_CMD_PORT"
    --output-topic "$CMD_VEL_TOPIC"
    --timeout-sec "$CMD_TIMEOUT_SEC"
)
if [[ -n "$LAPTOP_MESH_IP" ]]; then
    ARGS+=(--allowed-sender-ip "$LAPTOP_MESH_IP")
fi

echo "Starting $ROVER_NAME Mesh receiver on $MESH_BIND_IP:$MESH_CMD_PORT"
echo "Publishing rover-local command: $CMD_VEL_TOPIC"
exec python3 "$SCRIPT_DIR/mesh_transport/cmd_vel_receiver.py" "${ARGS[@]}"
