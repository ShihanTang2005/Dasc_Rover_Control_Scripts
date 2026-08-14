# Rover Runtime Bridge

This directory contains the rover-side ROS2 runtime layer for the Vicon rover
experiments.

Its current responsibility is intentionally narrow:

```text
Vicon pose
  -> EKF state / velocity estimate
  -> UDP bridge to the high-level policy repo
  -> /cmd_vel_target
  -> PID velocity tracker
  -> /cmd_vel
  -> rover actuator bridge
```

High-level navigation, policy logic, visualization, and virtual obstacle setup
live in the separate `DiffCVaR_NAV2` repository. This repository should stay
focused on the real-rover interface: state estimation, policy communication,
and low-level velocity tracking.

## Quick Start

On the rover computer:

```bash
cd ~/ros2-vicon-receiver/scripts
```

Start the normal policy-driven rover stack:

```bash
./start_rover_stack.sh
```

This is equivalent to:

```bash
./start_rover_stack.sh policy
```

The script creates a tmux session named `rover` and starts:

| tmux window | Process | Purpose |
|---|---|---|
| `core` | Vicon connection | Starts `vicon_receiver` |
| `core` | EKF velocity estimator | Estimates rover pose, velocity, and odometry from Vicon pose |
| `core` | velocity tracker | Converts `/cmd_vel_target` into `/cmd_vel` using PID feedback |
| `core` | manual shell | Shell for checking ROS topics |
| `policy` | UDP policy bridge | Exchanges rover state and velocity commands with `DiffCVaR_NAV2` or another external policy process |

For low-level testing without the UDP policy bridge:

```bash
./start_rover_stack.sh basic
```

This starts Vicon, EKF, the velocity tracker, and a manual shell. Use it when
manually publishing `/cmd_vel_target` or debugging the low-level tracker.

Stop the stack:

```bash
tmux kill-session -t rover
```

`start_rover_stack.sh` kills any existing `rover` tmux session before starting a
new one.

## Shell Scripts

There are two shell entry points:

| File | Purpose |
|---|---|
| `start_rover_stack.sh` | Main one-command rover startup script |
| `run_diff_cvar_bridge_docker.sh` | Standalone UDP policy bridge launcher, useful for Docker or bridge-only debugging |

`start_rover_stack.sh` sources the ROS environment internally:

```bash
/opt/ros/galactic/setup.bash
../install/setup.bash
./install/setup.bash
```

`../install/setup.bash` comes from the outer `ros2-vicon-receiver` workspace and
usually provides packages such as `vicon_receiver` and `px4_msgs`.
`./install/setup.bash` comes from this directory and provides the local message
package, if it has been built.

## Runtime Data Flow

The current runtime path is:

```text
/vicon/shihanRover6_10/shihanRover6_10
  -> ekf_estimator/ekf_vicon_velocity_estimator.py
  -> /rover/velocity_estimate
  -> /rover/ekf_odom

/rover/ekf_odom and Vicon obstacle tracks
  -> udp_bridge/udp_state_bridge_galactic.py
  -> UDP state packet to DiffCVaR_NAV2

UDP command packet from DiffCVaR_NAV2
  -> /cmd_vel_target
  -> movement_controller/velocity_tracking_controller.py
  -> /cmd_vel
```

New high-level controllers should normally publish `/cmd_vel_target`, not
`/cmd_vel`, so the velocity tracker can remain in the loop.

## UDP Policy Bridge

`udp_bridge/udp_state_bridge_galactic.py` connects ROS2 to an external policy
process over UDP.

ROS -> policy:

| Input topic | Type | Contents |
|---|---|---|
| `/rover/ekf_odom` | `nav_msgs/msg/Odometry` | Rover pose and velocity |
| `/vicon/obstacle_1/obstacle_1` | `vicon_receiver/msg/Position` | Obstacle/human 0 |
| `/vicon/obstacle_2/obstacle_2` | `vicon_receiver/msg/Position` | Obstacle/human 1 |
| `/vicon/obstacle_3/obstacle_3` | `vicon_receiver/msg/Position` | Obstacle/human 2 |

The bridge packages rover and obstacle state into JSON and sends it to the
external policy over UDP.

Policy -> ROS:

| Output topic | Type | Contents |
|---|---|---|
| `/cmd_vel_target` | `geometry_msgs/msg/Twist` | Target linear velocity `v` and angular velocity `w` from the policy |

Environment variables:

| Variable | Default | Meaning |
|---|---|---|
| `ROS_DOMAIN_ID` | `4` | ROS2 domain id |
| `DIFF_CVAR_HOST_IP` | `127.0.0.1` | IP address where the policy receives state packets |
| `DIFF_CVAR_HOST_PORT` | `41000` | UDP port where the policy receives state packets |
| `DIFF_CVAR_CMD_LISTEN_IP` | `0.0.0.0` | IP address where the bridge listens for policy commands |
| `DIFF_CVAR_CMD_LISTEN_PORT` | `41001` | UDP port where the bridge listens for policy commands |
| `DIFF_CVAR_CMD_TOPIC` | `/cmd_vel_target` | ROS topic used for publishing policy velocity commands |

Run the bridge by itself:

```bash
DIFF_CVAR_HOST_IP=192.168.1.100 ./run_diff_cvar_bridge_docker.sh
```

If the full stack is already running through `./start_rover_stack.sh` or
`./start_rover_stack.sh policy`, do not also run
`run_diff_cvar_bridge_docker.sh`. That would start a second bridge, which may
conflict on the UDP command port or publish duplicate `/cmd_vel_target`
messages.

## Code Layout

Active runtime directories:

| Directory | Purpose |
|---|---|
| `ekf_estimator/` | EKF state estimation from Vicon pose to rover velocity and odometry |
| `movement_controller/` | Low-level velocity tracking; currently uses `velocity_tracking_controller.py` |
| `udp_bridge/` | UDP bridge between ROS2 and the external policy/Docker process |
| `px4_helper/` | Optional helper bridge from Vicon pose to PX4 visual odometry |
| `msg/` | Local ROS2 messages kept for compatibility with older CBF/obstacle tooling |

Reference and non-runtime directories:

| Directory | Purpose |
|---|---|
| `legacy_code/` | Historical controllers, CBF utilities, RViz markers, and virtual obstacle publishers |
| `test_code/` | Test and plotting scripts |
| `*_logs/`, `tmp/` | Experimental outputs and temporary data, not primary source code |
| `build/`, `install/`, `log/` | Colcon build outputs |

## Main Nodes

### `ekf_estimator/ekf_vicon_velocity_estimator.py`

Estimates body-frame forward velocity and yaw rate from Vicon pose.

Input:

```text
/vicon/shihanRover6_10/shihanRover6_10
```

Outputs:

```text
/rover/velocity_estimate
/rover/ekf_odom
```

### `movement_controller/velocity_tracking_controller.py`

The current low-level controller. It does not plan a path or choose target
velocity. It tracks the upstream policy command on `/cmd_vel_target` and
publishes the final rover command on `/cmd_vel`.

Inputs:

```text
/cmd_vel_target
/rover/velocity_estimate
```

Output:

```text
/cmd_vel
```

### `udp_bridge/udp_state_bridge_galactic.py`

Sends ROS2 rover/obstacle state to the external policy and publishes returned
`v,w` commands as `/cmd_vel_target`.

### `px4_helper/vicon_to_px4_odom.py`

Optional helper for publishing Vicon-derived visual odometry to PX4. This is not
part of the default rover stack.

## Messages

This directory is also a ROS2 message package named `rover_cbf_msgs`.

```text
msg/CircleObstacle.msg
msg/CircleObstacleArray.msg
```

These messages are kept mainly for compatibility with older CBF, obstacle, and
visualization tooling. The current policy-driven runtime does not use virtual
obstacles from this repository.

Build the message package:

```bash
cd ~/ros2-vicon-receiver/scripts
colcon build
```

Then source the local install space:

```bash
source install/setup.bash
```

## Legacy Code

The following components are historical or optional and are not part of the
default runtime stack:

| Path | Notes |
|---|---|
| `legacy_code/go_to_point_controller_softcbf.py` | Early go-to-point and soft-CBF navigation demo |
| `legacy_code/cbf_core/` | Older CBF-QP helper code |
| `legacy_code/visualization/` | Older RViz marker code; visualization now lives in `DiffCVaR_NAV2` |
| `legacy_code/obstacle/` | Older virtual obstacle publisher; virtual obstacle setup now lives in `DiffCVaR_NAV2` |

Do not run legacy controllers together with the current policy stack unless the
experiment explicitly requires it. In particular, legacy controllers that
publish `/cmd_vel_target` can conflict with the external policy bridge.

## Useful Checks

List ROS topics:

```bash
ros2 topic list
```

Check Vicon pose:

```bash
ros2 topic echo /vicon/shihanRover6_10/shihanRover6_10
```

Check EKF outputs:

```bash
ros2 topic echo /rover/velocity_estimate
ros2 topic echo /rover/ekf_odom
```

Check policy target velocity:

```bash
ros2 topic echo /cmd_vel_target
```

Check final rover command:

```bash
ros2 topic echo /cmd_vel
```

## Notes for Future Maintainers

- Keep this repository focused on the rover-side runtime layer.
- High-level navigation, visualization, virtual obstacles, and policy logic
  should live in `DiffCVaR_NAV2`.
- New experiments should usually publish `/cmd_vel_target`, not `/cmd_vel`,
  unless intentionally bypassing the velocity tracker.
- If Vicon object names change, update the default topics in the EKF node and
  UDP bridge.
- `build/`, `install/`, `log/`, `*_logs/`, and `tmp/` are build or experiment
  outputs. They are not the right entry point for understanding the system.
