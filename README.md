# Vicon EKF/PID over ROS 2 Mesh DDS

This directory runs the laptop side of the real-rover control path for
`roverpi1`, `roverpi2`, and `roverpi3`.

```text
Vicon server (192.168.1.x)
        |
        v
dual-homed laptop
  Vicon client
  three Vicon EKFs
  three PID velocity trackers
        |
        | ROS 2 DDS over the 192.168.50.x Mesh network
        +----------------+----------------+
        v                v                v
     roverpi1         roverpi2         roverpi3
 /roverpi1/cmd_vel  /roverpi2/cmd_vel  /roverpi3/cmd_vel
```

The Vicon client connects to the Vicon server through normal IP routing. ROS 2
DDS is pinned to the laptop's Mesh address by `fastdds_mesh.xml`. The
laptop and rovers use ROS domain ID `4` and communicate directly through ROS 2
topics; no custom UDP command bridge is started by the main script.

## Topic contract

| Rover | Vicon input | PID target input | PID output consumed by rover |
|---|---|---|---|
| `roverpi1` | `/vicon/roverpi1/roverpi1` | `/roverpi1/cmd_vel_target` | `/roverpi1/cmd_vel` |
| `roverpi2` | `/vicon/roverpi2/roverpi2` | `/roverpi2/cmd_vel_target` | `/roverpi2/cmd_vel` |
| `roverpi3` | `/vicon/roverpi3/roverpi3` | `/roverpi3/cmd_vel_target` | `/roverpi3/cmd_vel` |

Each EKF also publishes `/<rover>/velocity_estimate` and
`/<rover>/ekf_odom` on the laptop.

The PID needs a target on `/<rover>/cmd_vel_target`, supplied by the keyboard
or position controller. Without a fresh target, or when the Vicon velocity
estimate becomes stale, the PID publishes a zero command.

## Laptop setup

The laptop needs both routes:

- a lab-network route to the Vicon server, default `192.168.1.115`;
- a Mesh route to the rovers on `192.168.50.0/24`.

The default Fast DDS configuration selects address `192.168.50.50`. Change
the interface whitelist in `fastdds_mesh.xml` if the laptop Mesh IP changes.

Start the stack:

```bash
cd ~/ros2-vicon-receiver/scripts
./start_rover_stack.sh
```

Before rebuilding tmux, the launcher checks the Vicon interface, routing and
TCP port. By default, it repairs only the Vicon server's `/32` host route to
use `wlo1`, without changing the Mesh subnet or default routes. The interface's
current IPv4 address is detected automatically. Both `ip` and legacy `route`
are supported. Route repair requires `NET_ADMIN` in the relevant network
namespace; an already correct route needs no administrative route changes.
If any check fails, the existing tmux session is preserved.

Use `VICON_INTERFACE=<lab-interface>` if the lab connection uses another name,
or `VICON_ROUTE_MODE=check` to verify routing without changing it. A nondefault
port can be set with `VICON_PORT`; a port included in `VICON_HOST=host:port`
takes precedence. The direct-route repair assumes the Vicon server is on the
interface's own subnet. Configure an appropriate gateway route separately
for remote subnets. These are startup checks: to survive a later network
reconnect, also configure the Vicon host route persistently on the host.

Optional variables:

| Variable | Default | Purpose |
|---|---:|---|
| `VICON_HOST` | `192.168.1.115` | Vicon server on the lab network |
| `VICON_INTERFACE` | `wlo1` | Lab interface for Vicon TCP traffic |
| `VICON_PORT` | `801` | Vicon DataStream TCP port |
| `VICON_ROUTE_MODE` | `fix` | Repair the Vicon host route, or `check` without mutation |
| `ROS_DOMAIN_ID` | `4` | Shared ROS 2 domain for laptop and rovers |
| `ROS_LOCALHOST_ONLY` | `0` | Allows DDS communication over the Mesh |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | Required DDS implementation |
| `FASTRTPS_DEFAULT_PROFILES_FILE` | `fastdds_mesh.xml` | Fast DDS Mesh configuration |
| `TMUX_SESSION` | `rover` | tmux session name |

The script creates the tmux windows `vicon`, `roverpi1`, `roverpi2`, and
`roverpi3`.

## Keyboard control and outdoor open loop

Run the keyboard in an interactive terminal with the same DDS environment:

```bash
cd ~/ros2-vicon-receiver/scripts
source /opt/ros/galactic/setup.bash
export ROS_DOMAIN_ID=4 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_mesh.xml"
python3 keyboard_ctrl.py --speed 0.2 --turn 0.4
```

W/S drive forward/back; A/D turn; 1/2/3 select the rover; Space stops;
Q exits. Hold a motion key to keep moving. Releasing it stops after the
key timeout (default 0.25 seconds).

Press **O** to toggle between **PID** (`/<rover>/cmd_vel_target`) and
**DIRECT** (`/<rover>/cmd_vel`). Switching stops the previous mode and
discards motion keys queued in the same input batch. The status line shows
the current mode, destination topic, subscriber count, and command.

For outdoor operation without Vicon, run only the keyboard and rover-side
control nodes. Stop the laptop PID processes first: they otherwise keep
publishing zeros to the same `cmd_vel` topics. If the laptop stack runs in
the default tmux session, stop that stack with `tmux kill-session -t rover`
after stopping the vehicles. Do not start `start_rover_stack.sh` outdoors.
Start the keyboard directly in open-loop mode:

```bash
python3 keyboard_ctrl.py --direct --speed 0.2 --turn 0.4
```

DIRECT requires a subscriber and no other publisher on the selected output
topic. `BLOCKED_OTHER_PUBLISHER` means a PID or another teleop must be stopped.
Only the active mode publishes commands. Open-loop operation needs the Mesh
network, but no Vicon, EKF, PID, or `192.168.1.x` network.

For custom topic names, supply corresponding `--topics` and `--direct-topics`
lists in the same rover order. Without `--direct-topics`, direct names are
inferred by changing `/cmd_vel_target` to `/cmd_vel`.

## RViz field overview

`field_rviz.py` contains the measured field corners, marker publisher and an
embedded RViz configuration. No separate `.rviz` or field YAML file is needed.

Recorded corners are in `map`, in meters.

In a sourced ROS terminal with the existing Docker X11 authorization:

```bash
cd ~/ros2-vicon-receiver/scripts
source /opt/ros/galactic/setup.bash
python3 field_rviz.py

# Optional initial display goals; repeat --goal for more than one rover.
python3 field_rviz.py --goal roverpi1 1.0 0.0 --goal roverpi2 -1.0 0.0
```

The script defaults to domain 4 and Fast DDS with `fastdds_mesh.xml`, while
honoring environment overrides. Software rendering is selected automatically
when no GPU device is exposed. Closing RViz or pressing Ctrl+C stops the
visualization process. Use `--no-rviz` to publish markers for an existing
window, then add a MarkerArray display on `/field_visualization/markers`
and set Fixed Frame to `map`.

Vehicle data comes from `/roverpi{1,2,3}/ekf_odom`; it must use `map` with
fresh timestamps. Vehicles with stale poses turn gray; vehicles without any
valid pose remain hidden. Dynamic markers expire if the visualization publisher
itself stops. The default stale threshold is 0.5 seconds (`--stale-after`).

`--goal ROVER X Y` supplies initial display markers only. RViz's **2D Goal
Pose** tool publishes `geometry_msgs/msg/PoseStamped` on `/roverpi1/goal_pose`;
choose another rover with `--goal-rover roverpi2`. The matching position
controller consumes that same topic: clicking a goal moves the rover when
its controller is running. Drag the goal arrow to select the final heading.
The window includes a **Tool Properties** panel with **2D Goal Pose** expanded.
Edit its **Topic** value to `/roverpi1/goal_pose`, `/roverpi2/goal_pose`, or
`/roverpi3/goal_pose` before placing the corresponding rover's target.
The visualization displays incoming goals on each `/<rover>/goal_pose` topic
and colors goals outside the field red; this color does not enforce a motion
boundary. The visualization itself publishes no velocity commands.

Restart `field_rviz.py` after updating from the earlier preview-only version,
or change the existing RViz **2D Goal Pose / Topic** property to
`/roverpi1/goal_pose`. The old `/field_visualization/goal_preview` topic remains
a display-only input unless explicitly selected with the controller's
`--goal-topic` override.

## Drive to a position

`movement_controller/position_controller.py` drives one rover to an absolute
XY position using `PoseStamped` goals, including final yaw. XY uses meters in
the odometry frame (default `map`, matching the Vicon EKF), not a displacement
from the start. `PoseStamped` orientation is a quaternion; the CLI option
`--yaw-deg` uses degrees. Zero yaw faces frame +X; positive yaw turns
counterclockwise toward +Y.

The default control path retains the existing velocity PID:

```text
XY goal + ekf_odom -> position/heading P control -> cmd_vel_target
                  -> velocity PID -> cmd_vel -> rover
```

The position loop asks for higher speed when farther away, slows near the
goal, and limits speed/acceleration. It rotates in place for heading errors
of 45 degrees or more, and otherwise drives forward while steering. Start
with proportional distance/heading control; the speed PID handles velocity
tracking. There is no position integral to accumulate while turning/stopped.

Start the normal stack for Vicon/EKF/PID, exit the keyboard with Q, then run
this in another terminal using the same Fast DDS environment:

```bash
cd ~/ros2-vicon-receiver/scripts
source /opt/ros/galactic/setup.bash
export ROS_DOMAIN_ID=4 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_mesh.xml"

# Wait stopped for a new RViz goal on /roverpi1/goal_pose.
python3 movement_controller/position_controller.py \
    --rover roverpi1 --max-speed 0.2

# Only control goal XY, ignoring the final goal arrow orientation.
python3 movement_controller/position_controller.py \
    --rover roverpi1 --max-speed 0.2 --ignore-goal-yaw

# Optional initial map position (1.0 m, 0.0 m), before any topic goal arrives.
python3 movement_controller/position_controller.py \
    --rover roverpi1 --x 1.0 --y 0.0 --max-speed 0.2

# Also finish facing map +Y (90 degrees).
python3 movement_controller/position_controller.py \
    --rover roverpi1 --x 1.0 --y 0.0 --yaw-deg 90 --max-speed 0.2
```

Defaults are 0.3 m/s maximum speed, 0.8 rad/s maximum turn, 0.3 m/s² linear
acceleration, 5 cm position tolerance, and 5 degrees final yaw tolerance.
The rover must remain within tolerance at low measured speed for 0.5 seconds
before reporting `REACHED`. Completion latches and continues publishing zeros
until a different goal arrives. A new goal stops the previous command and
resets arrival/settling state while retaining the latest odometry. Repeating
an identical goal does not reset tracking. Ctrl+C/SIGTERM also sends a stop
burst. A wrong-frame, nonfinite, or invalid-quaternion goal clears the active
goal and stops the rover until a valid goal arrives.

The default goal topic is `/<rover>/goal_pose`; use `--goal-topic /goal_pose`
for an RViz window configured with that shared topic. Each controller should
normally use its own rover topic. The controller waits for a new goal message
after startup (unless `--x` and `--y` supply an initial goal); it does not
execute cached goals from an earlier controller session. Start it before
clicking. Goals persist after reception and do not need periodic publishing.
Both an initial CLI goal and later topic goals can be used in one run.

To bypass the velocity PID, add `--direct`. Keep the Vicon/EKF running: stop
only the selected rover's PID, not the whole tmux session. With the standard
layout, and the keyboard already exited:

```bash
tmux send-keys -t rover:roverpi1.1 C-c
python3 movement_controller/position_controller.py \
    --rover roverpi1 --max-speed 0.2 --direct
```

This sends straight to `/roverpi1/cmd_vel`. Position is still controlled using
feedback; only the inner velocity PID is bypassed. Do not restart that PID
while the direct controller is active. Another publisher on the output topic
blocks motion; close other keyboard/position controllers first.

Outdoor position control needs another localization source when Vicon is
unavailable. Supply an absolute `nav_msgs/msg/Odometry` topic and matching
frame, for example `--odom-topic /roverpi1/odom --frame odom --direct`.
The odometry must have finite poses/velocities, a valid quaternion, and a
fresh nonzero timestamp using the same ROS clock as the controller.
Missing/stale odometry (default 0.5 seconds), frame mismatch, or a missing
command subscriber produces zero velocity. No localization means no automatic
position control. The script does not perform TF conversion, obstacle avoidance,
or path planning; choose a clear route to the goal.

## Rover requirements

Each rover must:

- be reachable through the `192.168.50.0/24` Mesh network;
- use `ROS_DOMAIN_ID=4` and `ROS_LOCALHOST_ONLY=0`;
- subscribe to its namespaced `geometry_msgs/msg/Twist` topic, such as
  `/roverpi1/cmd_vel`;
- implement its own command timeout that stops the rover when DDS commands
  stop arriving.

The final requirement is important: the laptop PID publishes zero when its
inputs become stale, but it cannot publish that zero after the Mesh link itself
has failed. Link-loss stopping must therefore be enforced on the rover.

## Bring-up checks

Confirm the Mesh route and ROS graph:

```bash
ping -c 4 192.168.50.102
ROS_DOMAIN_ID=4 ros2 node list
ROS_DOMAIN_ID=4 ros2 topic info --verbose /roverpi1/cmd_vel
```

The topic should report a subscription from the rover's actuator node. Confirm
Vicon and EKF data before publishing a nonzero target:

```bash
ros2 topic hz /vicon/roverpi1/roverpi1
ros2 topic echo /roverpi1/velocity_estimate
```

Publish a zero target first:

```bash
ros2 topic pub --once /roverpi1/cmd_vel_target geometry_msgs/msg/Twist '{}'
```

Only after the zero-command and rover-side timeout checks pass should a low
nonzero target be tested.

## Files

| Path | Purpose |
|---|---|
| `start_rover_stack.sh` | Starts laptop Vicon, EKF, and PID processes |
| `vicon_preflight.py` | Checks Vicon routing/TCP and repairs its host route before startup |
| `fastdds_mesh.xml` | Pins Fast DDS to the laptop Mesh address |
| `keyboard_ctrl.py` | PID-target or direct open-loop keyboard control |
| `field_rviz.py` | Single-file RViz field, rover pose and goal visualization |
| `ekf_estimator/ekf_vicon_velocity_estimator.py` | Vicon pose/velocity EKF |
| `movement_controller/velocity_tracking_controller.py` | Velocity PID tracker |
| `movement_controller/position_controller.py` | XY goal controller with optional final yaw and velocity-PID bypass |
| `mesh_transport/` | Inactive custom UDP transport retained as a fallback |
| `start_rover_receiver.sh` | Inactive custom UDP receiver launcher |

The `mesh_transport` path is not used by `start_rover_stack.sh`. It remains in
the repository only in case future Mesh experiments require fixed-IP unicast
or a transport independent of DDS discovery.
