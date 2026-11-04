# Vicon EKF/PID with Mesh cmd_vel forwarding

This branch contains only the real-rover control path for `roverpi1`,
`roverpi2`, and `roverpi3`:

```text
Vicon host (lab Wi-Fi)
        |
        v
dual-homed laptop
  one Vicon client
  three EKFs
  three PID velocity trackers
        |
        | only final cmd_vel, UDP over the Mesh LAN
        +----------------+----------------+
        v                v                v
     roverpi1         roverpi2         roverpi3
  UDP receiver     UDP receiver     UDP receiver
        |                |                |
  local /cmd_vel   local /cmd_vel   local /cmd_vel
```

Vicon pose, EKF odometry, and velocity estimates remain on the laptop. They do
not need to cross the Mesh network because the closed-loop EKF/PID calculation
runs on the laptop. Each rover receives only the final actuator command.

## Topic contract on the laptop

| Rover | Vicon input | PID target input | PID output sent over Mesh |
|---|---|---|---|
| `roverpi1` | `/vicon/roverpi1/roverpi1` | `/roverpi1/cmd_vel_target` | `/roverpi1/cmd_vel` |
| `roverpi2` | `/vicon/roverpi2/roverpi2` | `/roverpi2/cmd_vel_target` | `/roverpi2/cmd_vel` |
| `roverpi3` | `/vicon/roverpi3/roverpi3` | `/roverpi3/cmd_vel_target` | `/roverpi3/cmd_vel` |

The EKF also publishes `/<rover>/velocity_estimate` and
`/<rover>/ekf_odom` locally on the laptop.

The PID still needs a target on `/<rover>/cmd_vel_target`. This repository no
longer contains a policy or decision layer. If no other local node or manual
publisher supplies that target, the PID deliberately outputs zero.

## Laptop setup

The laptop needs two working interfaces and routes:

- lab Wi-Fi route to the Vicon server;
- Mesh route to the three rover IP addresses.

Start the stack by providing the rover Mesh IPv4 addresses:

```bash
cd ~/ros2-vicon-receiver/scripts

LAPTOP_MESH_IP=192.168.50.1 \
MESH_ROVERPI1_IP=192.168.50.11 \
MESH_ROVERPI2_IP=192.168.50.12 \
MESH_ROVERPI3_IP=192.168.50.13 \
./start_rover_stack.sh
```

Replace these example addresses with the addresses assigned by the Mesh
hardware. `LAPTOP_MESH_IP` is optional: when omitted, Linux routing selects the
source interface. Setting it explicitly is preferable on a dual-homed laptop.

Other variables:

| Variable | Default | Purpose |
|---|---:|---|
| `VICON_HOST` | `192.168.1.115` | Vicon server on lab Wi-Fi |
| `MESH_CMD_PORT` | `42000` | UDP command port on all rovers |
| `ROS_DOMAIN_ID` | `4` | Laptop-side ROS 2 domain |
| `MESH_FORWARDING` | `1` | Set to `0` for local EKF/PID testing |
| `TMUX_SESSION` | `rover` | tmux session name |

The script creates the tmux windows `vicon`, `roverpi1`, `roverpi2`,
`roverpi3`, and `mesh`.

If this stack still runs inside a Galactic Docker container, that container
must be able to route packets through the laptop's Mesh interface. Host
networking is the simplest arrangement; a bridge-isolated container will need
an explicit route and permission to send UDP to the Mesh subnet.

## Rover setup

Copy this directory, or at least `mesh_transport/` and
`start_rover_receiver.sh`, to each rover. Start exactly one receiver on each
physical rover.

On roverpi1:

```bash
LAPTOP_MESH_IP=10.42.0.1 ./start_rover_receiver.sh roverpi1
```

On roverpi2 and roverpi3:

```bash
LAPTOP_MESH_IP=10.42.0.1 ./start_rover_receiver.sh roverpi2
LAPTOP_MESH_IP=10.42.0.1 ./start_rover_receiver.sh roverpi3
```

Each receiver publishes `geometry_msgs/msg/Twist` on its rover-local
`/cmd_vel`. Override this only if the actuator bridge uses another topic:

```bash
CMD_VEL_TOPIC=/motor/cmd_vel ./start_rover_receiver.sh roverpi1
```

The optional `LAPTOP_MESH_IP` filter makes the receiver reject UDP packets from
other Mesh hosts. Allow UDP port `42000` through each rover's firewall.

## Safety behavior

- The laptop PID outputs zero when its target or Vicon velocity becomes stale.
- Each rover receiver republishes the latest command at 30 Hz.
- If no valid UDP command arrives for 0.25 seconds, the receiver publishes zero.
- Commands are tagged with rover name, sender session, and sequence number;
  malformed, wrong-rover, duplicate, and out-of-order packets are discarded.
- The receiver clamps linear speed to `1.25 m/s` and angular speed to
  `3.30 rad/s` by default.

The UDP transport is intentionally one-way. It provides link-loss stopping but
not delivery acknowledgement. If command acknowledgement or rover telemetry is
needed later, add a separate status channel rather than forwarding the whole
ROS graph.

## Bring-up checks

On the laptop, confirm Vicon and EKF data before publishing a nonzero target:

```bash
ros2 topic hz /vicon/roverpi1/roverpi1
ros2 topic echo /roverpi1/velocity_estimate
```

Confirm the Mesh route:

```bash
ping 10.42.0.11
```

Publish a zero target first:

```bash
ros2 topic pub --once /roverpi1/cmd_vel_target geometry_msgs/msg/Twist '{}'
```

On roverpi1, verify the local output:

```bash
ros2 topic echo /cmd_vel
```

Only after those checks should a low nonzero target be tested.

## Remaining code

| Path | Purpose |
|---|---|
| `start_rover_stack.sh` | Laptop Vicon, EKF, PID, and Mesh sender startup |
| `start_rover_receiver.sh` | Physical-rover Mesh receiver startup |
| `ekf_estimator/ekf_vicon_velocity_estimator.py` | Vicon pose/velocity EKF |
| `movement_controller/velocity_tracking_controller.py` | Velocity PID tracker |
| `mesh_transport/cmd_vel_sender.py` | Laptop ROS-to-UDP sender |
| `mesh_transport/cmd_vel_receiver.py` | Rover UDP-to-ROS receiver |
| `mesh_transport/protocol.py` | Fixed command packet format |

The old Jazzy/Galactic policy bridge, Docker bridge launcher, PX4 helper, and
unused custom ROS messages have been removed.
