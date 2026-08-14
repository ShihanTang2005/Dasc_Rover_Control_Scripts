SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

source /opt/ros/galactic/setup.bash
source "$WORKSPACE_DIR/install/setup.bash"
source "$SCRIPT_DIR/install/setup.bash"
echo "ROS env sourced"
