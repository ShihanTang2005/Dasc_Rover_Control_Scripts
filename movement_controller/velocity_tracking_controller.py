#!/usr/bin/env python3
"""
velocity_tracking_controller_ff_asymmetric.py

Velocity feedback controller using EKF velocity estimate, with calibrated/piecewise feedforward.

Architecture:
  target source                ->  /roverpi1/cmd_vel_target
  ekf_vicon_velocity_estimator ->  /roverpi1/velocity_estimate
  this node                    ->  /roverpi1/cmd_vel
  Mesh UDP sender              ->  physical rover

Key changes from the previous asymmetric controller:
  1) Do NOT use v_target directly as feedforward by default.
  2) Use piecewise feedforward for linear velocity:
       low speed:  v_ff = v_target
       high speed: v_ff = sign(v_target) * (breakpoint + high_scale * (abs(v_target)-breakpoint))
  3) Keep asymmetric PID correction:
       small positive correction to avoid startup kick
       larger negative correction to suppress overspeed

Reason:
  The rover is roughly correct at low target speeds, but runs too fast at higher target speeds.
  A direct feedforward v_ff = v_target is too aggressive in the high-speed region.
"""

import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def apply_deadband(x, deadband):
    return 0.0 if abs(x) < deadband else x


def signed_piecewise_feedforward(value, breakpoint, high_scale):
    """Piecewise feedforward preserving sign.

    For abs(value) <= breakpoint:
        ff = value

    For abs(value) > breakpoint:
        ff_abs = breakpoint + high_scale * (abs(value) - breakpoint)
        ff = sign(value) * ff_abs
    """
    sign = 1.0 if value >= 0.0 else -1.0
    mag = abs(value)

    if mag <= breakpoint:
        return value

    ff_mag = breakpoint + high_scale * (mag - breakpoint)
    return sign * ff_mag


class VelocityPid:
    def __init__(
        self,
        kp,
        ki,
        kd,
        integral_limit,
        positive_correction_limit,
        negative_correction_limit,
        error_deadband,
    ):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_limit = abs(float(integral_limit))
        self.positive_correction_limit = abs(float(positive_correction_limit))
        self.negative_correction_limit = abs(float(negative_correction_limit))
        self.error_deadband = abs(float(error_deadband))

        self.integral = 0.0
        self.prev_error = None

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def update(self, error, dt):
        if abs(error) < self.error_deadband:
            error = 0.0

        if dt <= 1.0e-6 or self.prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.prev_error) / dt

        self.prev_error = error

        self.integral += error * max(dt, 0.0)
        self.integral = clamp(self.integral, -self.integral_limit, self.integral_limit)

        correction_raw = self.kp * error + self.ki * self.integral + self.kd * derivative
        correction = clamp(
            correction_raw,
            -self.negative_correction_limit,
            self.positive_correction_limit,
        )

        return correction, correction_raw, error, self.integral, derivative


class VelocityTrackingController(Node):
    def __init__(self):
        super().__init__("velocity_tracking_controller")

        self.declare_parameter("target_topic", "/roverpi1/cmd_vel_target")
        self.declare_parameter("velocity_estimate_topic", "/roverpi1/velocity_estimate")
        self.declare_parameter("output_topic", "/roverpi1/cmd_vel")

        self.declare_parameter("control_rate_hz", 30.0)
        self.declare_parameter("target_timeout_sec", 0.50)
        self.declare_parameter("velocity_timeout_sec", 0.50)
        self.declare_parameter("stale_velocity_fallback", "zero")  # passthrough or zero

        self.declare_parameter("target_v_stop_threshold", 0.015)
        self.declare_parameter("target_w_stop_threshold", 0.050)

        self.declare_parameter("v_out_max", 1.25)
        self.declare_parameter("w_out_max", 3.30)

        self.declare_parameter("actual_v_deadband", 0.010)
        self.declare_parameter("actual_w_deadband", 0.030)

        # Linear feedforward mode:
        #   identity  -> v_ff = v_target
        #   scale     -> v_ff = v_feedforward_scale * v_target
        #   piecewise -> low speed unchanged, high speed compressed
        self.declare_parameter("v_feedforward_mode", "piecewise")
        self.declare_parameter("v_feedforward_scale", 0.95)
        self.declare_parameter("v_ff_breakpoint", 0.45)
        self.declare_parameter("v_ff_high_scale", 0.75)

        # Angular feedforward. Keep identity-ish by default for now.
        self.declare_parameter("w_feedforward_mode", "scale")  # identity or scale
        self.declare_parameter("w_feedforward_scale", 1.3)

        # Linear velocity feedback. Keep I/D off initially.
        self.declare_parameter("kp_v", 0.70)
        self.declare_parameter("ki_v", 0.2)
        self.declare_parameter("kd_v", 0.1)
        self.declare_parameter("v_integral_limit", 0.70)

        # Asymmetric correction:
        # positive small: avoid startup kick
        # negative larger: suppress actual > target overspeed
        self.declare_parameter("v_positive_correction_limit", 0.02)
        self.declare_parameter("v_negative_correction_limit", 0.80)
        self.declare_parameter("v_error_deadband", 0.025)

        # Angular feedback. Usually disable during straight-line tests.
        self.declare_parameter("kp_w", 1.00)
        self.declare_parameter("ki_w", 0.30)
        self.declare_parameter("kd_w", 0.1)
        self.declare_parameter("w_integral_limit", 1.00)
        self.declare_parameter("w_positive_correction_limit", 1.60)
        self.declare_parameter("w_negative_correction_limit", 1.60)
        self.declare_parameter("w_error_deadband", 0.050)

        self.declare_parameter("enable_v_loop", True)
        self.declare_parameter("enable_w_loop", True)

        self.target_topic = self.get_parameter("target_topic").value
        self.velocity_estimate_topic = self.get_parameter("velocity_estimate_topic").value
        self.output_topic = self.get_parameter("output_topic").value

        self.control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        self.target_timeout_sec = float(self.get_parameter("target_timeout_sec").value)
        self.velocity_timeout_sec = float(self.get_parameter("velocity_timeout_sec").value)
        self.stale_velocity_fallback = str(self.get_parameter("stale_velocity_fallback").value)

        self.target_v_stop_threshold = float(self.get_parameter("target_v_stop_threshold").value)
        self.target_w_stop_threshold = float(self.get_parameter("target_w_stop_threshold").value)

        self.v_out_max = abs(float(self.get_parameter("v_out_max").value))
        self.w_out_max = abs(float(self.get_parameter("w_out_max").value))

        self.actual_v_deadband = abs(float(self.get_parameter("actual_v_deadband").value))
        self.actual_w_deadband = abs(float(self.get_parameter("actual_w_deadband").value))

        self.v_feedforward_mode = str(self.get_parameter("v_feedforward_mode").value).lower()
        self.v_feedforward_scale = float(self.get_parameter("v_feedforward_scale").value)
        self.v_ff_breakpoint = abs(float(self.get_parameter("v_ff_breakpoint").value))
        self.v_ff_high_scale = float(self.get_parameter("v_ff_high_scale").value)

        self.w_feedforward_mode = str(self.get_parameter("w_feedforward_mode").value).lower()
        self.w_feedforward_scale = float(self.get_parameter("w_feedforward_scale").value)

        self.enable_v_loop = bool(self.get_parameter("enable_v_loop").value)
        self.enable_w_loop = bool(self.get_parameter("enable_w_loop").value)

        self.pid_v = VelocityPid(
            self.get_parameter("kp_v").value,
            self.get_parameter("ki_v").value,
            self.get_parameter("kd_v").value,
            self.get_parameter("v_integral_limit").value,
            self.get_parameter("v_positive_correction_limit").value,
            self.get_parameter("v_negative_correction_limit").value,
            self.get_parameter("v_error_deadband").value,
        )

        self.pid_w = VelocityPid(
            self.get_parameter("kp_w").value,
            self.get_parameter("ki_w").value,
            self.get_parameter("kd_w").value,
            self.get_parameter("w_integral_limit").value,
            self.get_parameter("w_positive_correction_limit").value,
            self.get_parameter("w_negative_correction_limit").value,
            self.get_parameter("w_error_deadband").value,
        )

        self.target_v = 0.0
        self.target_w = 0.0
        self.actual_v = 0.0
        self.actual_w = 0.0

        self.have_target = False
        self.have_velocity = False
        self.last_target_time = 0.0
        self.last_velocity_time = 0.0
        self.last_control_time = None

        self.sub_target = self.create_subscription(Twist, self.target_topic, self.target_cb, 10)
        self.sub_velocity = self.create_subscription(
            TwistStamped, self.velocity_estimate_topic, self.velocity_cb, 10
        )
        self.pub = self.create_publisher(Twist, self.output_topic, 10)

        self.timer = self.create_timer(1.0 / max(self.control_rate_hz, 1.0), self.control_loop)

        self.get_logger().warn("Feedforward + asymmetric velocity tracking controller started.")
        self.get_logger().info(f"Subscribing target: {self.target_topic}")
        self.get_logger().info(f"Subscribing velocity estimate: {self.velocity_estimate_topic}")
        self.get_logger().info(f"Publishing corrected cmd_vel: {self.output_topic}")
        self.get_logger().info(
            f"v feedforward mode={self.v_feedforward_mode}, scale={self.v_feedforward_scale}, "
            f"breakpoint={self.v_ff_breakpoint}, high_scale={self.v_ff_high_scale}"
        )
        self.get_logger().info(
            f"v loop enabled={self.enable_v_loop}, kp={self.pid_v.kp}, "
            f"ki={self.pid_v.ki}, kd={self.pid_v.kd}, "
            f"corr_limit=[-{self.pid_v.negative_correction_limit}, +{self.pid_v.positive_correction_limit}]"
        )
        self.get_logger().info(
            f"w feedforward mode={self.w_feedforward_mode}, scale={self.w_feedforward_scale}"
        )
        self.get_logger().info(
            f"w loop enabled={self.enable_w_loop}, kp={self.pid_w.kp}, "
            f"ki={self.pid_w.ki}, kd={self.pid_w.kd}, "
            f"corr_limit=[-{self.pid_w.negative_correction_limit}, +{self.pid_w.positive_correction_limit}]"
        )

        if self.target_topic == self.output_topic:
            self.get_logger().error(
                "target_topic and output_topic are the same. "
                "Use /<rover>/cmd_vel_target as target and /<rover>/cmd_vel as output."
            )

    def target_cb(self, msg):
        self.target_v = float(msg.linear.x)
        self.target_w = float(msg.angular.z)
        self.have_target = True
        self.last_target_time = time.monotonic()

    def velocity_cb(self, msg):
        self.actual_v = float(msg.twist.linear.x)
        self.actual_w = float(msg.twist.angular.z)
        self.have_velocity = True
        self.last_velocity_time = time.monotonic()

    def publish_cmd(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.pub.publish(msg)

    def is_target_zero(self):
        return (
            abs(self.target_v) < self.target_v_stop_threshold
            and abs(self.target_w) < self.target_w_stop_threshold
        )

    def compute_v_feedforward(self, v_target):
        if self.v_feedforward_mode == "identity":
            return v_target

        if self.v_feedforward_mode == "scale":
            return self.v_feedforward_scale * v_target

        if self.v_feedforward_mode == "piecewise":
            return signed_piecewise_feedforward(
                v_target,
                breakpoint=self.v_ff_breakpoint,
                high_scale=self.v_ff_high_scale,
            )

        self.get_logger().warn(
            f"Unknown v_feedforward_mode={self.v_feedforward_mode}; using identity.",
            throttle_duration_sec=1.0,
        )
        return v_target

    def compute_w_feedforward(self, w_target):
        if self.w_feedforward_mode == "scale":
            return self.w_feedforward_scale * w_target
        return w_target

    def control_loop(self):
        now = time.monotonic()

        if self.last_control_time is None:
            dt = 1.0 / max(self.control_rate_hz, 1.0)
        else:
            dt = now - self.last_control_time
        self.last_control_time = now

        target_fresh = self.have_target and (now - self.last_target_time <= self.target_timeout_sec)
        velocity_fresh = self.have_velocity and (now - self.last_velocity_time <= self.velocity_timeout_sec)

        if not target_fresh:
            self.pid_v.reset()
            self.pid_w.reset()
            self.publish_cmd(0.0, 0.0)
            self.get_logger().info("No fresh target. Publishing zero cmd_vel.", throttle_duration_sec=0.5)
            return

        if self.is_target_zero():
            self.pid_v.reset()
            self.pid_w.reset()
            self.publish_cmd(0.0, 0.0)
            self.get_logger().info(
                "Target near zero. Reset PID and publish zero cmd_vel.",
                throttle_duration_sec=0.5,
            )
            return

        if not velocity_fresh:
            self.pid_v.reset()
            self.pid_w.reset()
            if self.stale_velocity_fallback == "zero":
                self.publish_cmd(0.0, 0.0)
                self.get_logger().warn("Velocity estimate stale. Publishing zero.", throttle_duration_sec=0.5)
            else:
                v_pass = clamp(self.compute_v_feedforward(self.target_v), -self.v_out_max, self.v_out_max)
                w_pass = clamp(self.compute_w_feedforward(self.target_w), -self.w_out_max, self.w_out_max)
                self.publish_cmd(v_pass, w_pass)
                self.get_logger().warn(
                    "Velocity estimate stale. Publishing feedforward only.",
                    throttle_duration_sec=0.5,
                )
            return

        actual_v = apply_deadband(self.actual_v, self.actual_v_deadband)
        actual_w = apply_deadband(self.actual_w, self.actual_w_deadband)

        e_v = self.target_v - actual_v
        e_w = self.target_w - actual_w

        v_ff = self.compute_v_feedforward(self.target_v)
        w_ff = self.compute_w_feedforward(self.target_w)

        if self.enable_v_loop:
            corr_v, corr_v_raw, _, _, _ = self.pid_v.update(e_v, dt)
        else:
            corr_v = 0.0
            corr_v_raw = 0.0

        if self.enable_w_loop:
            corr_w, corr_w_raw, _, _, _ = self.pid_w.update(e_w, dt)
        else:
            corr_w = 0.0
            corr_w_raw = 0.0

        v_out = clamp(v_ff + corr_v, -self.v_out_max, self.v_out_max)
        w_out = clamp(w_ff + corr_w, -self.w_out_max, self.w_out_max)

        self.publish_cmd(v_out, w_out)

        self.get_logger().info(
            f"target v={self.target_v:+.3f}, w={self.target_w:+.3f} | "
            f"ff v={v_ff:+.3f}, w={w_ff:+.3f} | "
            f"actual v={actual_v:+.3f}, w={actual_w:+.3f} | "
            f"err v={e_v:+.3f}, w={e_w:+.3f} | "
            f"corr v={corr_v:+.3f} raw={corr_v_raw:+.3f}, "
            f"corr w={corr_w:+.3f} raw={corr_w_raw:+.3f} | "
            f"out v={v_out:+.3f}, w={w_out:+.3f}",
            throttle_duration_sec=0.25,
        )


def main():
    rclpy.init()
    node = VelocityTrackingController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
