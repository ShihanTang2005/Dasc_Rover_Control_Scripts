#!/usr/bin/env bash
# Usage:
#   ./start_rover_stack.sh          # current policy-driven rover stack
#   ./start_rover_stack.sh basic    # no UDP policy bridge
#   ./start_rover_stack.sh viz      # current stack plus RViz/obstacle helpers
SESSION="rover"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

MODE=${1:-policy}
case "$MODE" in
    policy|basic|viz)
        ;;
    *)
        echo "Usage: $0 [policy|basic|viz]" >&2
        exit 2
        ;;
esac

ROS_ENV_CMD="source /opt/ros/galactic/setup.bash && source \"$WORKSPACE_DIR/install/setup.bash\""
if [ -f "$SCRIPT_DIR/install/setup.bash" ]; then
    ROS_ENV_CMD="$ROS_ENV_CMD && source \"$SCRIPT_DIR/install/setup.bash\""
fi

run_in_pane() {
    local pane="$1"
    local command="$2"
    tmux send-keys -t "$pane" "cd \"$SCRIPT_DIR\" && $ROS_ENV_CMD && $command" C-m
}

# kill old session if exists
tmux kill-session -t $SESSION 2>/dev/null

# create session
tmux new-session -d -s $SESSION -n "core"

# pane 0: Vicon connection
run_in_pane "$SESSION:core.0" "ros2 launch vicon_receiver client.launch.py"

# pane 1: EKF velocity estimator
tmux split-window -h -t $SESSION:core
run_in_pane "$SESSION:core.1" "python3 ekf_estimator/ekf_vicon_velocity_estimator.py"

# pane 2: velocity PID tracker, /cmd_vel_target -> /cmd_vel
tmux split-window -v -t $SESSION:core.1
run_in_pane "$SESSION:core.2" "python3 movement_controller/velocity_tracking_controller.py"

# pane 3: manual shell
tmux split-window -v -t $SESSION:core.0
run_in_pane "$SESSION:core.3" "echo 'Manual shell ready. Try: ros2 topic list'"

if [ "$MODE" = "policy" ] || [ "$MODE" = "viz" ]; then
    tmux new-window -t $SESSION -n "policy"
    run_in_pane "$SESSION:policy.0" "python3 udp_bridge/udp_state_bridge_galactic.py"
fi

if [ "$MODE" = "viz" ]; then
    tmux new-window -t $SESSION -n "viz"

    # pane 0: RViz marker
    run_in_pane "$SESSION:viz.0" "python3 visualization/vicon_rviz_marker.py"

    # pane 1: virtual obstacle publisher
    tmux split-window -h -t $SESSION:viz
    run_in_pane "$SESSION:viz.1" "python3 obstacle/virtual_obstacle_publisher.py"

    # pane 2: visualization/manual shell
    tmux split-window -v -t $SESSION:viz.1
    run_in_pane "$SESSION:viz.2" "echo 'Visualization shell ready.'"
fi

tmux select-window -t $SESSION:core
tmux attach-session -t $SESSION
