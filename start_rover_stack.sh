#!/usr/bin/env bash
# Usage: ./start_rover_stack.sh [basic|cbf]
SESSION="rover"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# mode: basic or cbf
MODE=${1:-basic}

# kill old session if exists
tmux kill-session -t $SESSION 2>/dev/null

# create session
tmux new-session -d -s $SESSION -n "core"

# pane 0: Vicon connection
tmux send-keys -t $SESSION:core.0 "cd $SCRIPT_DIR && source source_all_u_need.sh && bash start_vicon_connection.sh" C-m

# pane 1: EKF velocity estimator
tmux split-window -h -t $SESSION:core
tmux send-keys -t $SESSION:core.1 "cd $SCRIPT_DIR && source source_all_u_need.sh && python3 ekf_estimator/ekf_vicon_velocity_estimator.py" C-m

# pane 2: manual shell
tmux split-window -v -t $SESSION:core.1
tmux send-keys -t $SESSION:core.2 "cd $SCRIPT_DIR && source source_all_u_need.sh && echo 'Manual shell ready. Try: ros2 topic list'" C-m

# CBF extra window
if [ "$MODE" = "cbf" ]; then
    tmux new-window -t $SESSION -n "cbf"

    # pane 0: RViz marker
    tmux send-keys -t $SESSION:cbf.0 "cd $SCRIPT_DIR && source source_all_u_need.sh && python3 visualization/vicon_rviz_marker.py" C-m

    # pane 1: virtual obstacle publisher
    tmux split-window -h -t $SESSION:cbf
    tmux send-keys -t $SESSION:cbf.1 "cd $SCRIPT_DIR && source source_all_u_need.sh && python3 obstacle/virtual_obstacle_publisher.py" C-m

    # pane 2: manual shell for CBF controller
    tmux split-window -v -t $SESSION:cbf.1
    tmux send-keys -t $SESSION:cbf.2 "cd $SCRIPT_DIR && source source_all_u_need.sh && echo 'CBF manual shell ready. Controller: python3 movement_controller/go_to_point_controller_softcbf.py'" C-m
fi

tmux select-window -t $SESSION:core
tmux attach-session -t $SESSION
