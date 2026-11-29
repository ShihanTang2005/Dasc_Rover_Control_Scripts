#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

source /opt/ros/galactic/setup.bash
source "$WORKSPACE_DIR/install/setup.bash"
if [ -f "$SCRIPT_DIR/install/setup.bash" ]; then
    source "$SCRIPT_DIR/install/setup.bash"
fi

export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-4}

export DIFF_CVAR_HOST_IP=${DIFF_CVAR_HOST_IP:-127.0.0.1}
export DIFF_CVAR_HOST_PORT=${DIFF_CVAR_HOST_PORT:-41000}

export DIFF_CVAR_CMD_LISTEN_IP=${DIFF_CVAR_CMD_LISTEN_IP:-0.0.0.0}
export DIFF_CVAR_CMD_LISTEN_PORT=${DIFF_CVAR_CMD_LISTEN_PORT:-41001}
export DIFF_CVAR_CMD_TOPIC=${DIFF_CVAR_CMD_TOPIC:-/cmd_vel_target}

echo "[docker bridge] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[docker bridge] state -> $DIFF_CVAR_HOST_IP:$DIFF_CVAR_HOST_PORT"
echo "[docker bridge] cmd <- $DIFF_CVAR_CMD_LISTEN_IP:$DIFF_CVAR_CMD_LISTEN_PORT"
echo "[docker bridge] publish cmd topic: $DIFF_CVAR_CMD_TOPIC"

exec python3 "$SCRIPT_DIR/udp_bridge/udp_state_bridge_galactic.py"
