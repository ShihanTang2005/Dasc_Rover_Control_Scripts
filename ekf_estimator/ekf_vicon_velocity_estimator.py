#!/usr/bin/env python3
"""
ekf_vicon_velocity_estimator.py

Estimate rover forward velocity and yaw rate from Vicon pose using an EKF.

Input:
  /vicon/roverpi1/roverpi1
    type: vicon_receiver/msg/Position
    fields: x_trans, y_trans, z_trans, x_rot, y_rot, z_rot, w

Output:
  /roverpi1/velocity_estimate
    type: geometry_msgs/msg/TwistStamped
    twist.linear.x  = EKF-estimated body-frame forward velocity v (m/s)
    twist.angular.z = EKF-estimated yaw rate omega (rad/s)

  /roverpi1/ekf_odom
    type: nav_msgs/msg/Odometry
    pose  = EKF pose estimate
    twist = EKF velocity estimate

EKF state:
  X = [x, y, yaw, v, omega]^T

Process model, unicycle constant-velocity:
  x_next     = x + v * cos(yaw) * dt
  y_next     = y + v * sin(yaw) * dt
  yaw_next   = yaw + omega * dt
  v_next     = v
  omega_next = omega

Measurement:
  z = [x_vicon, y_vicon, yaw_vicon]^T

Notes:
  - Vicon translation is assumed to be in mm, converted to meters.
  - A fixed body-frame offset can move the Vicon object origin to the rover's
    calibrated geometric center before the EKF update.
  - This first version does not use cmd_vel as control input. It estimates velocity
    only from Vicon pose plus the unicycle motion model.
"""

import math
import time

import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped, Quaternion
from nav_msgs.msg import Odometry
from vicon_receiver.msg import Position


def normalize_angle(angle: float) -> float:
    """Normalize angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    """Extract yaw from quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_from_yaw(yaw: float) -> Quaternion:
    """Create quaternion from yaw only."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(0.5 * yaw)
    q.w = math.cos(0.5 * yaw)
    return q


class EkfViconVelocityEstimator(Node):
    def __init__(self):
        super().__init__("ekf_vicon_velocity_estimator")

        # Topics
        self.declare_parameter("vicon_topic", "/vicon/roverpi1/roverpi1")
        self.declare_parameter("velocity_topic", "/roverpi1/velocity_estimate")
        self.declare_parameter("odom_topic", "/roverpi1/ekf_odom")

        # Body-frame vector from the raw Vicon object origin to the calibrated
        # rover center. Body x is forward and body y is left, in meters.
        self.declare_parameter("vicon_to_center_x_m", 0.0)
        self.declare_parameter("vicon_to_center_y_m", 0.0)

        # Frames
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("child_frame_id", "roverpi1/base_link_ekf")

        # Timing protection
        self.declare_parameter("min_dt", 0.002)
        self.declare_parameter("max_dt", 0.20)

        # Measurement noise std. Vicon position is usually accurate, but orientation
        # can be noisier depending on marker geometry.
        self.declare_parameter("meas_std_x", 0.005)      # meters
        self.declare_parameter("meas_std_y", 0.005)      # meters
        self.declare_parameter("meas_std_yaw", 0.030)    # rad

        # Process noise std-like tuning terms. Larger values let the estimate change faster.
        # These are intentionally conservative first-pass values.
        self.declare_parameter("proc_std_x", 0.020)
        self.declare_parameter("proc_std_y", 0.020)
        self.declare_parameter("proc_std_yaw", 0.050)
        self.declare_parameter("proc_std_v", 0.300)
        self.declare_parameter("proc_std_omega", 0.800)

        # Initial covariance
        self.declare_parameter("init_std_x", 0.020)
        self.declare_parameter("init_std_y", 0.020)
        self.declare_parameter("init_std_yaw", 0.050)
        self.declare_parameter("init_std_v", 0.500)
        self.declare_parameter("init_std_omega", 1.000)

        # Output and logging
        self.declare_parameter("publish_odom", True)
        self.declare_parameter("log_rate_sec", 0.50)

        self.vicon_topic = self.get_parameter("vicon_topic").value
        self.velocity_topic = self.get_parameter("velocity_topic").value
        self.odom_topic = self.get_parameter("odom_topic").value
        self.vicon_to_center_x_m = float(
            self.get_parameter("vicon_to_center_x_m").value
        )
        self.vicon_to_center_y_m = float(
            self.get_parameter("vicon_to_center_y_m").value
        )
        self.frame_id = self.get_parameter("frame_id").value
        self.child_frame_id = self.get_parameter("child_frame_id").value

        self.min_dt = float(self.get_parameter("min_dt").value)
        self.max_dt = float(self.get_parameter("max_dt").value)

        self.R = np.diag([
            float(self.get_parameter("meas_std_x").value) ** 2,
            float(self.get_parameter("meas_std_y").value) ** 2,
            float(self.get_parameter("meas_std_yaw").value) ** 2,
        ])

        self.proc_var = np.array([
            float(self.get_parameter("proc_std_x").value) ** 2,
            float(self.get_parameter("proc_std_y").value) ** 2,
            float(self.get_parameter("proc_std_yaw").value) ** 2,
            float(self.get_parameter("proc_std_v").value) ** 2,
            float(self.get_parameter("proc_std_omega").value) ** 2,
        ])

        init_var = np.array([
            float(self.get_parameter("init_std_x").value) ** 2,
            float(self.get_parameter("init_std_y").value) ** 2,
            float(self.get_parameter("init_std_yaw").value) ** 2,
            float(self.get_parameter("init_std_v").value) ** 2,
            float(self.get_parameter("init_std_omega").value) ** 2,
        ])

        self.P = np.diag(init_var)
        self.x = np.zeros((5, 1), dtype=float)
        self.initialized = False
        self.last_time = None
        self.last_log_time = 0.0

        self.publish_odom = bool(self.get_parameter("publish_odom").value)
        self.log_rate_sec = float(self.get_parameter("log_rate_sec").value)

        self.sub = self.create_subscription(Position, self.vicon_topic, self.vicon_cb, 50)
        self.vel_pub = self.create_publisher(TwistStamped, self.velocity_topic, 10)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)

        self.get_logger().info("EKF Vicon velocity estimator started.")
        self.get_logger().info(f"Subscribing Vicon pose: {self.vicon_topic}")
        self.get_logger().info(f"Publishing velocity estimate: {self.velocity_topic}")
        self.get_logger().info(f"Publishing EKF odometry: {self.odom_topic}")
        self.get_logger().info(
            "Vicon origin -> calibrated center: "
            f"x={self.vicon_to_center_x_m:+.4f} m, "
            f"y={self.vicon_to_center_y_m:+.4f} m"
        )
        self.get_logger().info(
            "State = [x, y, yaw, v, omega]; measurement = [x_vicon, y_vicon, yaw_vicon]"
        )

    def measurement_from_vicon(self, msg: Position):
        x_m = float(msg.x_trans) / 1000.0
        y_m = float(msg.y_trans) / 1000.0
        yaw = yaw_from_quat(
            float(msg.x_rot),
            float(msg.y_rot),
            float(msg.z_rot),
            float(msg.w),
        )
        c = math.cos(yaw)
        s = math.sin(yaw)
        x_m += c * self.vicon_to_center_x_m - s * self.vicon_to_center_y_m
        y_m += s * self.vicon_to_center_x_m + c * self.vicon_to_center_y_m
        return x_m, y_m, yaw

    def predict(self, dt: float):
        x = float(self.x[0, 0])
        y = float(self.x[1, 0])
        yaw = float(self.x[2, 0])
        v = float(self.x[3, 0])
        omega = float(self.x[4, 0])

        c = math.cos(yaw)
        s = math.sin(yaw)

        # Nonlinear state prediction
        x_pred = np.array([
            [x + v * c * dt],
            [y + v * s * dt],
            [normalize_angle(yaw + omega * dt)],
            [v],
            [omega],
        ])

        # Jacobian F = df/dx
        F = np.eye(5)
        F[0, 2] = -v * s * dt
        F[0, 3] = c * dt
        F[1, 2] = v * c * dt
        F[1, 3] = s * dt
        F[2, 4] = dt

        # Simple discrete process covariance.
        # Multiplying by dt keeps noise roughly time-step invariant.
        Q = np.diag(self.proc_var * max(dt, 1.0e-3))

        self.x = x_pred
        self.P = F @ self.P @ F.T + Q
        self.x[2, 0] = normalize_angle(float(self.x[2, 0]))

    def update(self, z: np.ndarray):
        # Measurement h(x) = [x, y, yaw]
        H = np.zeros((3, 5))
        H[0, 0] = 1.0
        H[1, 1] = 1.0
        H[2, 2] = 1.0

        z_pred = H @ self.x

        innovation = z - z_pred
        innovation[2, 0] = normalize_angle(float(innovation[2, 0]))

        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + K @ innovation
        self.x[2, 0] = normalize_angle(float(self.x[2, 0]))

        # Joseph-form covariance update for numerical stability
        I = np.eye(5)
        self.P = (I - K @ H) @ self.P @ (I - K @ H).T + K @ self.R @ K.T

    def publish_outputs(self):
        stamp = self.get_clock().now().to_msg()

        x = float(self.x[0, 0])
        y = float(self.x[1, 0])
        yaw = float(self.x[2, 0])
        v = float(self.x[3, 0])
        omega = float(self.x[4, 0])

        vel_msg = TwistStamped()
        vel_msg.header.stamp = stamp
        vel_msg.header.frame_id = self.child_frame_id
        vel_msg.twist.linear.x = v
        vel_msg.twist.linear.y = 0.0
        vel_msg.twist.linear.z = 0.0
        vel_msg.twist.angular.x = 0.0
        vel_msg.twist.angular.y = 0.0
        vel_msg.twist.angular.z = omega
        self.vel_pub.publish(vel_msg)

        if self.publish_odom:
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = self.frame_id
            odom.child_frame_id = self.child_frame_id

            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.position.z = 0.0
            odom.pose.pose.orientation = quat_from_yaw(yaw)

            odom.twist.twist.linear.x = v
            odom.twist.twist.linear.y = 0.0
            odom.twist.twist.angular.z = omega

            # Fill relevant covariance entries: x, y, yaw, v, omega.
            odom.pose.covariance[0] = float(self.P[0, 0])    # x
            odom.pose.covariance[7] = float(self.P[1, 1])    # y
            odom.pose.covariance[35] = float(self.P[2, 2])   # yaw

            odom.twist.covariance[0] = float(self.P[3, 3])   # linear x
            odom.twist.covariance[35] = float(self.P[4, 4])  # angular z

            self.odom_pub.publish(odom)

        now = time.time()
        if now - self.last_log_time >= self.log_rate_sec:
            self.get_logger().info(
                f"EKF pose x={x:+.3f}, y={y:+.3f}, yaw={math.degrees(yaw):+.1f} deg | "
                f"vel v={v:+.3f} m/s, omega={omega:+.3f} rad/s"
            )
            self.last_log_time = now

    def vicon_cb(self, msg: Position):
        now = time.monotonic()
        meas_x, meas_y, meas_yaw = self.measurement_from_vicon(msg)
        z = np.array([[meas_x], [meas_y], [meas_yaw]], dtype=float)

        if not self.initialized:
            self.x[0, 0] = meas_x
            self.x[1, 0] = meas_y
            self.x[2, 0] = meas_yaw
            self.x[3, 0] = 0.0
            self.x[4, 0] = 0.0
            self.initialized = True
            self.last_time = now
            self.get_logger().warn(
                f"EKF initialized from Vicon: x={meas_x:+.3f}, y={meas_y:+.3f}, "
                f"yaw={math.degrees(meas_yaw):+.1f} deg"
            )
            self.publish_outputs()
            return

        dt = now - self.last_time
        self.last_time = now

        if dt < self.min_dt:
            # Too soon; update only with measurement to avoid numerical weirdness.
            self.update(z)
            self.publish_outputs()
            return

        if dt > self.max_dt:
            # Large gap: do not extrapolate too aggressively.
            self.get_logger().warn(
                f"Large Vicon dt={dt:.3f}s. Clamping prediction dt to {self.max_dt:.3f}s.",
                throttle_duration_sec=1.0,
            )
            dt = self.max_dt

        self.predict(dt)
        self.update(z)
        self.publish_outputs()


def main():
    rclpy.init()
    node = EkfViconVelocityEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
