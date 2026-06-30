# pid controller for go to point behavior + soft CBF + fallback recovery
# author: Shihan Tang, patched with soft CBF and fallback strategy

#!/usr/bin/env python3

# Source before running:
# cd ~/ros2-vicon-receiver
# source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash
# source install/setup.bash

import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import cvxpy as cp

import rclpy
from rclpy.node import Node

from vicon_receiver.msg import Position
from geometry_msgs.msg import Twist

from rover_cbf_msgs.msg import CircleObstacleArray


@dataclass
class SoftCBFResult:
    v: float
    omega: float
    status: str
    h_min: float
    closest_obstacle: str
    slack_max: float
    slack_sum: float
    mode: str


def yaw_from_quat(x, y, z, w):
    """Convert quaternion to yaw angle in radians."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    """Normalize angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(value, low, high):
    return max(low, min(high, value))


def solve_unicycle_soft_cbf_qp(
    robot_pos: Tuple[float, float],
    robot_yaw: float,
    goal_pos: Tuple[float, float],
    obstacles: List[Dict],
    robot_radius: float,
    safety_margin: float,
    lookahead: float,
    cbf_alpha: float,
    v_min: float,
    v_max: float,
    omega_max: float,
    k_v: float,
    slack_weight: float,
    omega_weight: float,
    actuator_v_real_max: float,
    actuator_omega_real_max: float,
    actuator_motor_total_max: float,
) -> SoftCBFResult:
    """
    Soft-CBF QP for a unicycle rover.

    The lookahead point is:
        p_L = p + L [cos(yaw), sin(yaw)]

    Its velocity is:
        p_L_dot = J(yaw) [v, omega]^T

    For each circular obstacle, the CBF is:
        h = ||p_L - p_obs||^2 - R^2

    Hard CBF:
        2 rel^T J u >= -alpha h + 2 rel^T v_obs

    Soft CBF:
        2 rel^T J u + slack_i >= -alpha h + 2 rel^T v_obs
        slack_i >= 0

    Slack keeps the QP feasible on the real rover when Vicon noise, wheel slip,
    or actuation delay makes the exact hard constraint temporarily impossible.
    """
    x, y = robot_pos
    gx, gy = goal_pos
    c = math.cos(robot_yaw)
    s = math.sin(robot_yaw)

    dx = gx - x
    dy = gy - y
    dist = math.hypot(dx, dy)

    # Nominal lookahead-point velocity points toward the goal.
    if dist > 1.0e-6:
        nominal_speed = clamp(k_v * dist, 0.0, v_max)
        u_nom_xy = (nominal_speed * dx / dist, nominal_speed * dy / dist)
    else:
        u_nom_xy = (0.0, 0.0)

    # J maps [v, omega] to the Cartesian velocity of the lookahead point.
    # p_L_dot = [ [c, -L s], [s, L c] ] [v, omega]^T
    u = cp.Variable(2)  # u[0] = v, u[1] = omega
    pL_dot_x = c * u[0] - lookahead * s * u[1]
    pL_dot_y = s * u[0] + lookahead * c * u[1]

    constraints = [
        u[0] >= v_min,
        u[0] <= v_max,
        u[1] >= -omega_max,
        u[1] <= omega_max,
    ]
    # Actuator feasibility constraints:
    # These make sure that the final left/right actuator norm commands
    # will stay within the physical motor output range.
    if actuator_v_real_max > 1.0e-6 and actuator_omega_real_max > 1.0e-6:
        left_norm = u[0] / actuator_v_real_max - u[1] / actuator_omega_real_max
        right_norm = u[0] / actuator_v_real_max + u[1] / actuator_omega_real_max

        constraints += [
            left_norm <= actuator_motor_total_max,
            left_norm >= -actuator_motor_total_max,
            right_norm <= actuator_motor_total_max,
            right_norm >= -actuator_motor_total_max,
        ]

    slack = None
    slack_terms = []

    pL_x = x + lookahead * c
    pL_y = y + lookahead * s

    h_min = float("inf")
    closest_obstacle = "none"

    if obstacles:
        slack = cp.Variable(len(obstacles), nonneg=True)

        for i, obs in enumerate(obstacles):
            obs_x, obs_y = obs["pos"]
            obs_vx, obs_vy = obs.get("vel", (0.0, 0.0))
            obs_radius = float(obs["radius"])
            obs_name = obs.get("name", f"obstacle_{i}")

            rel_x = pL_x - obs_x
            rel_y = pL_y - obs_y
            cbf_radius = robot_radius + obs_radius + safety_margin + lookahead
            h = rel_x * rel_x + rel_y * rel_y - cbf_radius * cbf_radius

            if h < h_min:
                h_min = h
                closest_obstacle = obs_name

            # 2 rel^T J u >= -alpha h + 2 rel^T v_obs
            lhs = 2.0 * rel_x * pL_dot_x + 2.0 * rel_y * pL_dot_y
            rhs = -cbf_alpha * h + 2.0 * (rel_x * obs_vx + rel_y * obs_vy)

            # Softened CBF constraint.
            constraints.append(lhs + slack[i] >= rhs)
            slack_terms.append(slack[i])

    if h_min == float("inf"):
        h_min = 999.0

    tracking_cost = cp.sum_squares(
        cp.hstack([pL_dot_x - u_nom_xy[0], pL_dot_y - u_nom_xy[1]])
    )
    regularization_cost = omega_weight * cp.square(u[1]) + 1.0e-4 * cp.sum_squares(u)

    if slack_terms:
        slack_cost = slack_weight * cp.sum_squares(cp.hstack(slack_terms))
    else:
        slack_cost = 0.0

    objective = cp.Minimize(tracking_cost + regularization_cost + slack_cost)
    problem = cp.Problem(objective, constraints)

    try:
        problem.solve(solver=cp.OSQP, warm_start=True, verbose=False)
    except Exception as exc:
        raise RuntimeError(f"Soft CBF-QP solve raised: {exc}")

    if problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE):
        raise RuntimeError(f"Soft CBF-QP infeasible or failed, status={problem.status}")

    if u.value is None:
        raise RuntimeError("Soft CBF-QP returned no control value")

    if slack is not None and slack.value is not None:
        slack_values = [max(0.0, float(v)) for v in slack.value]
        slack_max = max(slack_values) if slack_values else 0.0
        slack_sum = sum(slack_values)
    else:
        slack_max = 0.0
        slack_sum = 0.0

    return SoftCBFResult(
        v=float(u.value[0]),
        omega=float(u.value[1]),
        status=str(problem.status),
        h_min=float(h_min),
        closest_obstacle=closest_obstacle,
        slack_max=float(slack_max),
        slack_sum=float(slack_sum),
        mode="soft_cbf",
    )


class GoToPointController(Node):
    def __init__(self):
        super().__init__("go_to_point_controller")

        # --- Parameters ---
        self.declare_parameter("vicon_topic", "/vicon/shihanRover6_10/shihanRover6_10")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel_target")
        # updated to cmd_vel_target to avoid conflict with the real rover's cmd_vel bridge

        # Goal point in Vicon/RViz map frame, unit: meter
        self.declare_parameter("goal_x", 1.0)
        self.declare_parameter("goal_y", -2.0)

        # Controller gains
        self.declare_parameter("k_dist", 0.35)
        self.declare_parameter("k_yaw", 1.2)

        # Limits
        self.declare_parameter("v_max", 1.0)      # m/s, slow first test
        self.declare_parameter("w_max", 3.0)       # rad/s
        self.declare_parameter("goal_tolerance", 0.20)  # meter
        self.declare_parameter("yaw_align_threshold_deg", 15.0)

        # Keep this consistent with the Raspberry Pi actuator bridge.
        # First real test: use 0.60. After validation, both sides can be raised to 1.00.
        self.declare_parameter("actuator_v_real_max", 1.25)
        self.declare_parameter("actuator_omega_real_max", 3.00)
        self.declare_parameter("actuator_motor_total_max", 1.0)

        # If no Vicon update for this long, stop
        self.declare_parameter("vicon_timeout", 0.30)

        self.vicon_topic = self.get_parameter("vicon_topic").value
        self.cmd_vel_topic = self.get_parameter("cmd_vel_topic").value

        self.goal_x = float(self.get_parameter("goal_x").value)
        self.goal_y = float(self.get_parameter("goal_y").value)

        self.k_dist = float(self.get_parameter("k_dist").value)
        self.k_yaw = float(self.get_parameter("k_yaw").value)

        self.v_max = float(self.get_parameter("v_max").value)
        self.w_max = float(self.get_parameter("w_max").value)
        self.goal_tolerance = float(self.get_parameter("goal_tolerance").value)
        self.yaw_align_threshold = math.radians(
            float(self.get_parameter("yaw_align_threshold_deg").value)
        )
        self.vicon_timeout = float(self.get_parameter("vicon_timeout").value)

        self.actuator_v_real_max = float(self.get_parameter("actuator_v_real_max").value)
        self.actuator_omega_real_max = float(self.get_parameter("actuator_omega_real_max").value)
        self.actuator_motor_total_max = float(self.get_parameter("actuator_motor_total_max").value)

        # Latest state
        self.have_pose = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_vicon_time = 0.0

        self.sub = self.create_subscription(
            Position,
            self.vicon_topic,
            self.vicon_cb,
            10,
        )

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)

        # Control loop at 20 Hz
        self.timer = self.create_timer(0.05, self.control_loop)

        # Read in obstacles from ros2 topic
        self.declare_parameter("obstacle_topic", "/obstacles")
        self.obstacle_topic = self.get_parameter("obstacle_topic").value

        self.obstacles = []
        self.have_obstacles = False
        self.last_obstacle_time = 0.0

        self.obstacle_sub = self.create_subscription(
            CircleObstacleArray,
            self.obstacle_topic,
            self.obstacles_cb,
            10,
        )

        # CBF parameters
        self.declare_parameter("enable_cbf", True)
        self.declare_parameter("robot_radius", 0.28)
        self.declare_parameter("safety_margin", 0.15)  # slightly larger than before for real-world buffer
        self.declare_parameter("lookahead", 0.12)      # slightly smaller than before to reduce over-conservatism
        self.declare_parameter("cbf_alpha", 1.0)       # softer than 2.0, less aggressive near boundary

        # Soft-CBF parameters
        self.declare_parameter("soft_cbf_slack_weight", 1000.0)
        self.declare_parameter("soft_cbf_omega_weight", 0.01)

        # Fallback/recovery parameters
        self.declare_parameter("enable_fallback", True)
        self.declare_parameter("fallback_duration", 0.75)           # seconds
        self.declare_parameter("fallback_turn_speed", 0.50)         # rad/s before clamping
        self.declare_parameter("fallback_slack_threshold", 0.02)    # m^2/s-like CBF violation allowance
        self.declare_parameter("fallback_h_threshold", -0.01)       # m^2, inside CBF boundary

        # Real-rover deadzone compensation.
        # QP outputs are mathematical target velocities. On the real rover,
        # small angular commands may not overcome static friction / PWM deadband.
        # This layer boosts small nonzero turn commands into a command that the
        # rover can physically execute. Keep this OUTSIDE the QP because
        # |omega| >= omega_deadzone_min is non-convex if encoded directly.
        self.declare_parameter("enable_omega_deadzone_compensation", True)
        self.declare_parameter("omega_deadzone_min", 0.28)              # rad/s, tune on real rover
        self.declare_parameter("omega_deadzone_activation", 0.03)       # rad/s, below this treat as zero/noise
        self.declare_parameter("omega_deadzone_apply_when_v_below", 0.03)  # m/s

        self.enable_cbf = bool(self.get_parameter("enable_cbf").value)
        self.robot_radius = float(self.get_parameter("robot_radius").value)
        self.safety_margin = float(self.get_parameter("safety_margin").value)
        self.lookahead = float(self.get_parameter("lookahead").value)
        self.cbf_alpha = float(self.get_parameter("cbf_alpha").value)

        self.soft_cbf_slack_weight = float(self.get_parameter("soft_cbf_slack_weight").value)
        self.soft_cbf_omega_weight = float(self.get_parameter("soft_cbf_omega_weight").value)

        self.enable_fallback = bool(self.get_parameter("enable_fallback").value)
        self.fallback_duration = float(self.get_parameter("fallback_duration").value)
        self.fallback_turn_speed = float(self.get_parameter("fallback_turn_speed").value)
        self.fallback_slack_threshold = float(self.get_parameter("fallback_slack_threshold").value)
        self.fallback_h_threshold = float(self.get_parameter("fallback_h_threshold").value)

        self.enable_omega_deadzone_compensation = bool(
            self.get_parameter("enable_omega_deadzone_compensation").value
        )
        self.omega_deadzone_min = float(self.get_parameter("omega_deadzone_min").value)
        self.omega_deadzone_activation = float(self.get_parameter("omega_deadzone_activation").value)
        self.omega_deadzone_apply_when_v_below = float(
            self.get_parameter("omega_deadzone_apply_when_v_below").value
        )

        self.fallback_until = 0.0
        self.fallback_omega = 0.0
        self.fallback_reason = ""

        self.get_logger().info("Go-to-point controller with soft CBF + fallback started.")
        self.get_logger().info(f"Subscribing Vicon: {self.vicon_topic}")
        self.get_logger().info(f"Subscribing obstacles: {self.obstacle_topic}")
        self.get_logger().info(f"Publishing velocity target: {self.cmd_vel_topic}")
        self.get_logger().info(f"Goal: x={self.goal_x:.3f}, y={self.goal_y:.3f}")
        self.get_logger().info(
            "CBF params: "
            f"robot_radius={self.robot_radius:.3f}, "
            f"safety_margin={self.safety_margin:.3f}, "
            f"lookahead={self.lookahead:.3f}, "
            f"alpha={self.cbf_alpha:.3f}, "
            f"slack_weight={self.soft_cbf_slack_weight:.1f}"
        )
        self.get_logger().info(
            "Actuator QP constraints: "
            f"v_real_max={self.actuator_v_real_max:.3f}, "
            f"omega_real_max={self.actuator_omega_real_max:.3f}, "
            f"motor_total_max={self.actuator_motor_total_max:.3f}"
        )
        self.get_logger().info(
            "Deadzone compensation: "
            f"enabled={self.enable_omega_deadzone_compensation}, "
            f"omega_deadzone_min={self.omega_deadzone_min:.3f}, "
            f"activation={self.omega_deadzone_activation:.3f}, "
            f"apply_when_v_below={self.omega_deadzone_apply_when_v_below:.3f}"
        )

    def vicon_cb(self, msg: Position):
        # Vicon position is in mm, convert to meter
        self.x = msg.x_trans / 1000.0
        self.y = msg.y_trans / 1000.0

        self.yaw = yaw_from_quat(
            msg.x_rot,
            msg.y_rot,
            msg.z_rot,
            msg.w,
        )

        self.have_pose = True
        self.last_vicon_time = time.time()

    def obstacles_cb(self, msg: CircleObstacleArray):
        obstacles = []

        for i, obs in enumerate(msg.obstacles):
            if obs.radius <= 0.0:
                continue

            name = obs.name if obs.name else f"obstacle_{i}"

            obstacles.append({
                "name": name,
                "pos": (float(obs.center.x), float(obs.center.y)),
                "vel": (float(obs.velocity.x), float(obs.velocity.y)),
                "radius": float(obs.radius),
            })

        self.obstacles = obstacles
        self.have_obstacles = True
        self.last_obstacle_time = time.time()

        self.get_logger().info(
            f"Received {len(self.obstacles)} obstacles from {self.obstacle_topic}",
            throttle_duration_sec=1.0,
        )

    def publish_stop(self):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)

    def publish_cmd(self, v_cmd: float, w_cmd: float):
        cmd = Twist()
        cmd.linear.x = float(clamp(v_cmd, 0.0, self.v_max))
        cmd.angular.z = float(clamp(w_cmd, -self.w_max, self.w_max))
        self.cmd_pub.publish(cmd)
        return cmd.linear.x, cmd.angular.z

    def nearest_obstacle(self) -> Optional[Dict]:
        if not self.obstacles:
            return None

        best_obs = None
        best_dist = float("inf")
        for obs in self.obstacles:
            ox, oy = obs["pos"]
            dist = math.hypot(ox - self.x, oy - self.y)
            if dist < best_dist:
                best_dist = dist
                best_obs = obs
        return best_obs

    def compute_fallback_omega(self) -> float:
        """
        Rotate away from the nearest obstacle.

        If the nearest obstacle is on robot-left, rotate right.
        If it is on robot-right, rotate left.
        This is deliberately simple and robust for real-world recovery.
        """
        obs = self.nearest_obstacle()
        # Fallback must also exceed the real rover's turning deadzone.
        requested_turn_speed = max(abs(self.fallback_turn_speed), abs(self.omega_deadzone_min))
        turn_speed = min(requested_turn_speed, self.w_max)

        if obs is None:
            # No obstacle data; rotate in the direction of the goal yaw error.
            target_yaw = math.atan2(self.goal_y - self.y, self.goal_x - self.x)
            yaw_error = normalize_angle(target_yaw - self.yaw)
            return turn_speed if yaw_error >= 0.0 else -turn_speed

        ox, oy = obs["pos"]
        obs_bearing_world = math.atan2(oy - self.y, ox - self.x)
        obs_bearing_body = normalize_angle(obs_bearing_world - self.yaw)

        # Obstacle on left/front-left => turn right. Otherwise turn left.
        if obs_bearing_body >= 0.0:
            return -turn_speed
        else:
            return turn_speed

    def compensate_omega_deadzone(self, v_cmd: float, w_cmd: float):
        """
        Boost small nonzero angular commands that are below the real rover's
        static-friction / motor deadzone.

        This is intentionally a post-QP actuator command shaping layer. Encoding
        "if omega is nonzero, then |omega| must be at least omega_deadzone_min"
        directly inside a convex QP is not clean because it is a disjunctive / nonconvex constraint.
        """
        if not self.enable_omega_deadzone_compensation:
            return v_cmd, w_cmd, ""

        abs_w = abs(w_cmd)
        if abs_w < self.omega_deadzone_activation:
            return v_cmd, w_cmd, ""

        if abs_w >= self.omega_deadzone_min:
            return v_cmd, w_cmd, ""

        # Do not distort normal forward driving too much. This layer mainly fixes
        # in-place or near-in-place turns, which is exactly where static friction hurts.
        if abs(v_cmd) > self.omega_deadzone_apply_when_v_below:
            return v_cmd, w_cmd, ""

        boosted_w = math.copysign(min(self.omega_deadzone_min, self.w_max), w_cmd)
        info = f"omega_deadzone_boost {w_cmd:.3f}->{boosted_w:.3f}"
        return v_cmd, boosted_w, info

    def start_fallback(self, reason: str):
        if not self.enable_fallback:
            self.publish_stop()
            return

        self.fallback_omega = self.compute_fallback_omega()
        self.fallback_until = time.time() + self.fallback_duration
        self.fallback_reason = reason

        self.get_logger().warn(
            f"Start fallback: {reason}. "
            f"v=0.000, w={self.fallback_omega:.3f}, "
            f"duration={self.fallback_duration:.2f}s"
        )

    def nominal_pid_control(self, dist_error: float, yaw_error: float):
        if abs(yaw_error) > self.yaw_align_threshold:
            v_cmd = 0.0
            w_cmd = self.k_yaw * yaw_error
        else:
            v_cmd = self.k_dist * dist_error
            w_cmd = self.k_yaw * yaw_error

        v_cmd = clamp(v_cmd, 0.0, self.v_max)
        w_cmd = clamp(w_cmd, -self.w_max, self.w_max)
        return v_cmd, w_cmd

    def control_loop(self):
        if not self.have_pose:
            self.publish_stop()
            return

        if time.time() - self.last_vicon_time > self.vicon_timeout:
            self.get_logger().warn("Vicon timeout. Stop rover.")
            self.publish_stop()
            return

        dx = self.goal_x - self.x
        dy = self.goal_y - self.y
        dist_error = math.hypot(dx, dy)

        target_yaw = math.atan2(dy, dx)
        yaw_error = normalize_angle(target_yaw - self.yaw)

        # Arrived
        if dist_error < self.goal_tolerance:
            self.publish_stop()
            self.get_logger().info(
                f"Arrived. dist={dist_error:.3f}, "
                f"x={self.x:.3f}, y={self.y:.3f}",
                throttle_duration_sec=1.0,
            )
            return

        # If a fallback recovery was triggered recently, keep rotating for a short window.
        now = time.time()
        if now < self.fallback_until:
            raw_v, raw_w = 0.0, self.fallback_omega
            shaped_v, shaped_w, dz_info = self.compensate_omega_deadzone(raw_v, raw_w)
            v_cmd, w_cmd = self.publish_cmd(shaped_v, shaped_w)
            extra = f" | {dz_info}" if dz_info else ""
            self.get_logger().warn(
                f"Fallback active: reason={self.fallback_reason} | "
                f"raw v={raw_v:.3f}, w={raw_w:.3f} | "
                f"cmd v={v_cmd:.3f}, w={w_cmd:.3f}{extra}",
                throttle_duration_sec=0.25,
            )
            return

        cbf_info = "cbf disabled"

        if self.enable_cbf:
            try:
                result = solve_unicycle_soft_cbf_qp(
                    robot_pos=(self.x, self.y),
                    robot_yaw=self.yaw,
                    goal_pos=(self.goal_x, self.goal_y),
                    obstacles=self.obstacles,
                    robot_radius=self.robot_radius,
                    safety_margin=self.safety_margin,
                    lookahead=self.lookahead,
                    cbf_alpha=self.cbf_alpha,
                    v_min=0.0,
                    v_max=self.v_max,
                    omega_max=self.w_max,
                    k_v=self.k_dist,
                    slack_weight=self.soft_cbf_slack_weight,
                    omega_weight=self.soft_cbf_omega_weight,
                    actuator_v_real_max=self.actuator_v_real_max,
                    actuator_omega_real_max=self.actuator_omega_real_max,
                    actuator_motor_total_max=self.actuator_motor_total_max,
                )
                v_cmd = result.v
                w_cmd = result.omega

                cbf_info = (
                    f"cbf mode={result.mode}, status={result.status}, "
                    f"h_min={result.h_min:.3f}, "
                    f"slack_max={result.slack_max:.4f}, "
                    f"slack_sum={result.slack_sum:.4f}, "
                    f"closest={result.closest_obstacle}"
                )

                # Recovery trigger: if even soft CBF needs too much slack while already
                # inside/near the CBF boundary, do not keep pushing forward. Rotate away.
                if (
                    self.enable_fallback
                    and result.h_min < self.fallback_h_threshold
                    and result.slack_max > self.fallback_slack_threshold
                ):
                    self.start_fallback(
                        f"large soft-CBF violation: "
                        f"h_min={result.h_min:.3f}, slack_max={result.slack_max:.4f}"
                    )
                    raw_v, raw_w = 0.0, self.fallback_omega
                    shaped_v, shaped_w, _ = self.compensate_omega_deadzone(raw_v, raw_w)
                    v_cmd, w_cmd = self.publish_cmd(shaped_v, shaped_w)
                    return

            except RuntimeError as exc:
                self.get_logger().warn(f"Soft CBF-QP failed. Use fallback instead of hard stop. {exc}")
                self.start_fallback(f"QP failure: {exc}")
                raw_v, raw_w = 0.0, self.fallback_omega
                shaped_v, shaped_w, _ = self.compensate_omega_deadzone(raw_v, raw_w)
                v_cmd, w_cmd = self.publish_cmd(shaped_v, shaped_w)
                return

        else:
            v_cmd, w_cmd = self.nominal_pid_control(dist_error, yaw_error)

        raw_v = clamp(v_cmd, 0.0, self.v_max)
        raw_w = clamp(w_cmd, -self.w_max, self.w_max)

        shaped_v, shaped_w, dz_info = self.compensate_omega_deadzone(raw_v, raw_w)
        cmd_v, cmd_w = self.publish_cmd(shaped_v, shaped_w)

        dz_log = f" | {dz_info}" if dz_info else ""
        self.get_logger().info(
            f"x={self.x:.3f}, y={self.y:.3f}, yaw={math.degrees(self.yaw):.1f} deg | "
            f"dist={dist_error:.3f}, yaw_err={math.degrees(yaw_error):.1f} deg | "
            f"raw v={raw_v:.3f}, w={raw_w:.3f} | "
            f"cmd v={cmd_v:.3f}, w={cmd_w:.3f}{dz_log} | "
            f"{cbf_info}",
            throttle_duration_sec=0.5,
        )


def main():
    rclpy.init()
    node = GoToPointController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
