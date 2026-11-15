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

The PID needs a target on `/<rover>/cmd_vel_target`. Without a fresh target,
or when the Vicon velocity estimate becomes stale, the PID publishes a zero
command.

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

Optional variables:

| Variable | Default | Purpose |
|---|---:|---|
| `VICON_HOST` | `192.168.1.115` | Vicon server on the lab network |
| `ROS_DOMAIN_ID` | `4` | Shared ROS 2 domain for laptop and rovers |
| `ROS_LOCALHOST_ONLY` | `0` | Allows DDS communication over the Mesh |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | Required DDS implementation |
| `FASTRTPS_DEFAULT_PROFILES_FILE` | `fastdds_mesh.xml` | Fast DDS Mesh configuration |
| `TMUX_SESSION` | `rover` | tmux session name |

The script creates the tmux windows `vicon`, `roverpi1`, `roverpi2`, and
`roverpi3`.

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
| `fastdds_mesh.xml` | Pins Fast DDS to the laptop Mesh address |
| `ekf_estimator/ekf_vicon_velocity_estimator.py` | Vicon pose/velocity EKF |
| `movement_controller/velocity_tracking_controller.py` | Velocity PID tracker |
| `mesh_transport/` | Inactive custom UDP transport retained as a fallback |
| `start_rover_receiver.sh` | Inactive custom UDP receiver launcher |

The `mesh_transport` path is not used by `start_rover_stack.sh`. It remains in
the repository only in case future Mesh experiments require fixed-IP unicast
or a transport independent of DDS discovery.
