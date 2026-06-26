# pid controller for go to point behavior
# author: Shihan Tang
# 

#!/usr/bin/env python3

# Source before running:
#cd ~/ros2-vicon-receiver
#source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash
#source install/setup.bash

import math
import time

import rclpy
from rclpy.node import Node

from vicon_receiver.msg import Position
from geometry_msgs.msg import Twist

from rover_cbf_msgs.msg import CircleObstacleArray
from cbf_core import solve_unicycle_cbf_qp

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


class GoToPointController(Node):
    def __init__(self):
        super().__init__("go_to_point_controller")

        # --- Parameters ---
        self.declare_parameter("vicon_topic", "/vicon/shihanRover6_10/shihanRover6_10")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")

        # Goal point in Vicon/RViz map frame, unit: meter
        self.declare_parameter("goal_x", 1.0)
        self.declare_parameter("goal_y", -2.0)

        # Controller gains
        self.declare_parameter("k_dist", 0.35)
        self.declare_parameter("k_yaw", 1.2)

        # Limits
        self.declare_parameter("v_max", 0.08)      # m/s, very slow for first test
        self.declare_parameter("w_max", 0.6)    # rad/s
        self.declare_parameter("goal_tolerance", 0.20)  # meter
        self.declare_parameter("yaw_align_threshold_deg", 15.0)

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

        self.get_logger().info("Go-to-point controller started.")
        self.get_logger().info(f"Subscribing Vicon: {self.vicon_topic}")
        self.get_logger().info(f"Publishing cmd_vel: {self.cmd_vel_topic}")
        self.get_logger().info(f"Goal: x={self.goal_x:.3f}, y={self.goal_y:.3f}")

        # read in obstacles from ros2 topic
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

        # cbf parameters
        self.declare_parameter("enable_cbf", True)
        self.declare_parameter("robot_radius", 0.28)
        self.declare_parameter("safety_margin", 0.10)
        self.declare_parameter("lookahead", 0.15)
        self.declare_parameter("cbf_alpha", 2.0)

        self.enable_cbf = bool(self.get_parameter("enable_cbf").value)
        self.robot_radius = float(self.get_parameter("robot_radius").value)
        self.safety_margin = float(self.get_parameter("safety_margin").value)
        self.lookahead = float(self.get_parameter("lookahead").value)
        self.cbf_alpha = float(self.get_parameter("cbf_alpha").value)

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

        cmd = Twist()

        # Arrived
        if dist_error < self.goal_tolerance:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)

            self.get_logger().info(
                f"Arrived. dist={dist_error:.3f}, "
                f"x={self.x:.3f}, y={self.y:.3f}",
                throttle_duration_sec=1.0,
            )
            return
        ## Core control logic:
        # If heading error is large, rotate first
        # if abs(yaw_error) > self.yaw_align_threshold:
        #     v_cmd = 0.0
        #     w_cmd = self.k_yaw * yaw_error
        # else: # else we use proportional control to go to the point
        #     v_cmd = self.k_dist * dist_error
        #     w_cmd = self.k_yaw * yaw_error

        # v_cmd = clamp(v_cmd, 0.0, self.v_max)
        # w_cmd = clamp(w_cmd, -self.w_max, self.w_max)

        # cbf core control logic
        if self.enable_cbf:
            try:
                result = solve_unicycle_cbf_qp(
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
                )
                v_cmd = result.v
                w_cmd = result.omega

                cbf_info = (
                    f"cbf status={result.status}, "
                    f"h_min={result.h_min:.3f}, "
                    f"closest={result.closest_obstacle}"
                )

            except RuntimeError as exc:
                self.get_logger().warn(f"CBF-QP failed. Stop rover. {exc}")
                self.publish_stop()
                return

        else:
            if abs(yaw_error) > self.yaw_align_threshold:
                v_cmd = 0.0
                w_cmd = self.k_yaw * yaw_error
            else:
                v_cmd = self.k_dist * dist_error
                w_cmd = self.k_yaw * yaw_error

            cbf_info = "cbf disabled"

        # protection, but i think it is not necessary for now.
        # if self.enable_cbf and not self.have_obstacles:
        #     self.get_logger().warn("Waiting for obstacles. Stop rover.", throttle_duration_sec=1.0)
        #     self.publish_stop()
        #     return
        v_cmd = clamp(v_cmd, 0.0, self.v_max)
        w_cmd = clamp(w_cmd, -self.w_max, self.w_max)


        cmd.linear.x = float(v_cmd)
        cmd.angular.z = float(w_cmd)

        self.cmd_pub.publish(cmd)
        self.get_logger().info(
            f"x={self.x:.3f}, y={self.y:.3f}, yaw={math.degrees(self.yaw):.1f} deg | "
            f"dist={dist_error:.3f}, yaw_err={math.degrees(yaw_error):.1f} deg | "
            f"cmd v={v_cmd:.3f}, w={w_cmd:.3f} | "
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