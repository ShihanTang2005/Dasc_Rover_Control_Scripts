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
or another command source. Without a fresh target, or when the Vicon velocity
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
| `ekf_estimator/ekf_vicon_velocity_estimator.py` | Vicon pose/velocity EKF |
| `movement_controller/velocity_tracking_controller.py` | Velocity PID tracker |
| `mesh_transport/` | Inactive custom UDP transport retained as a fallback |
| `start_rover_receiver.sh` | Inactive custom UDP receiver launcher |

The `mesh_transport` path is not used by `start_rover_stack.sh`. It remains in
the repository only in case future Mesh experiments require fixed-IP unicast
or a transport independent of DDS discovery.
