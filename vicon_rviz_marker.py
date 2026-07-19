#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from vicon_receiver.msg import Position

from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster

from rover_cbf_msgs.msg import CircleObstacleArray

def yaw_from_quat(x, y, z, w):
    """Quaternion -> yaw around z axis."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class ViconRvizMarker(Node):
    def __init__(self):
        super().__init__("vicon_rviz_marker")

        self.vicon_topic = "/vicon/shihanRover6_10/shihanRover6_10"

        self.sub = self.create_subscription(
            Position,
            self.vicon_topic,
            self.vicon_cb,
            10
        )

        self.marker_pub = self.create_publisher(Marker, "/visualization_marker", 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Initial goal in meters. RViz 2D Goal Pose updates it through /goal_pose.
        self.goal_x = 1.0
        self.goal_y = -2.0

        self.current_x = None
        self.current_y = None

        # 先随便设场地边界，后面拿 Vicon 实测四角再改
        self.xmin = -4.0
        self.xmax = 4.0
        self.ymin = -4.0
        self.ymax = 4.0

        # read obstacles from ros topic
        self.declare_parameter("obstacle_topic", "/obstacles")
        self.declare_parameter("goal_topic", "/goal_pose")
        self.declare_parameter("safety_margin", 0.20)
        self.declare_parameter("robot_radius", 0.28)
        self.declare_parameter("lookahead", 0.12)

        self.obstacle_topic = self.get_parameter("obstacle_topic").value
        self.goal_topic = self.get_parameter("goal_topic").value
        self.safety_margin = float(self.get_parameter("safety_margin").value)
        self.robot_radius = float(self.get_parameter("robot_radius").value)
        self.lookahead = float(self.get_parameter("lookahead").value)

        self.obstacles = []

        self.obstacle_sub = self.create_subscription(
            CircleObstacleArray,
            self.obstacle_topic,
            self.obstacles_cb,
            10,
        )
        self.goal_sub = self.create_subscription(
            PoseStamped,
            self.goal_topic,
            self.goal_cb,
            10,
        )

        self.timer = self.create_timer(0.3, self.publish_static_markers)
        self.get_logger().info(
            f"Vicon RViz marker node started. Listening for goals on {self.goal_topic}"
        )

    def vicon_cb(self, msg: Position):
        # Vicon output is likely in mm, convert to meters
        x = msg.x_trans / 1000.0
        y = msg.y_trans / 1000.0
        z = msg.z_trans / 1000.0

        self.current_x = x
        self.current_y = y

        qx = msg.x_rot
        qy = msg.y_rot
        qz = msg.z_rot
        qw = msg.w

        yaw = yaw_from_quat(qx, qy, qz, qw)

        self.publish_tf(x, y, z, qx, qy, qz, qw)
        self.publish_rover_body(x, y, qx, qy, qz, qw)
        self.publish_heading_arrow(x, y, yaw)
        self.publish_lookahead_point(x, y, yaw)

    def goal_cb(self, msg: PoseStamped):
        self.goal_x = float(msg.pose.position.x)
        self.goal_y = float(msg.pose.position.y)
        self.get_logger().info(
            f"RViz goal updated: x={self.goal_x:.3f}, y={self.goal_y:.3f}"
        )
        
    def obstacles_cb(self, msg: CircleObstacleArray):
        obstacles = []

        if msg.header.frame_id and msg.header.frame_id != "map":
            self.get_logger().warn(
                f"Obstacle frame is {msg.header.frame_id}, expected map.",
                throttle_duration_sec=2.0,
            )

        for i, obs in enumerate(msg.obstacles):
            if obs.radius <= 0.0:
                continue

            obstacles.append({
                "name": obs.name if obs.name else f"obstacle_{i}",
                "x": float(obs.center.x),
                "y": float(obs.center.y),
                "radius": float(obs.radius),
            })

        self.obstacles = obstacles

    def publish_lookahead_point(self, x, y, yaw):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "lookahead"
        marker.id = 8
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = float(x + self.lookahead * math.cos(yaw))
        marker.pose.position.y = float(y + self.lookahead * math.sin(yaw))
        marker.pose.position.z = 0.18
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.12
        marker.scale.y = 0.12
        marker.scale.z = 0.12

        marker.color.a = 1.0
        marker.color.r = 0.0
        marker.color.g = 0.8
        marker.color.b = 1.0

        marker.lifetime.sec = 1
        self.marker_pub.publish(marker)


    def publish_tf(self, x, y, z, qx, qy, qz, qw):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map"
        t.child_frame_id = "base_link"

        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.translation.z = float(z)

        t.transform.rotation.x = float(qx)
        t.transform.rotation.y = float(qy)
        t.transform.rotation.z = float(qz)
        t.transform.rotation.w = float(qw)

        self.tf_broadcaster.sendTransform(t)

    def publish_rover_body(self, x, y, qx, qy, qz, qw):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "rover"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = 0.12

        marker.pose.orientation.x = float(qx)
        marker.pose.orientation.y = float(qy)
        marker.pose.orientation.z = float(qz)
        marker.pose.orientation.w = float(qw)

        # 先估一个小车尺寸，单位 meter
        marker.scale.x = 0.45
        marker.scale.y = 0.30
        marker.scale.z = 0.15

        marker.color.a = 1.0
        marker.color.r = 0.1
        marker.color.g = 0.8
        marker.color.b = 0.1

        self.marker_pub.publish(marker)

    def publish_heading_arrow(self, x, y, yaw):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "heading"
        marker.id = 1
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        marker.scale.x = 0.04
        marker.scale.y = 0.08
        marker.scale.z = 0.08

        marker.color.a = 1.0
        marker.color.r = 1.0
        marker.color.g = 0.8
        marker.color.b = 0.0

        p0 = Point()
        p0.x = float(x)
        p0.y = float(y)
        p0.z = 0.25

        p1 = Point()
        p1.x = float(x + 0.6 * math.cos(yaw))
        p1.y = float(y + 0.6 * math.sin(yaw))
        p1.z = 0.25

        marker.points.append(p0)
        marker.points.append(p1)

        self.marker_pub.publish(marker)

    def publish_static_markers(self):
        self.publish_goal_marker()
        self.publish_goal_text_marker()
        self.publish_goal_line_marker()
        self.publish_obstacle_markers()
        self.publish_boundary_marker()

    def publish_goal_marker(self):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "goal"
        marker.id = 2
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = float(self.goal_x)
        marker.pose.position.y = float(self.goal_y)
        marker.pose.position.z = 0.08
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.20
        marker.scale.y = 0.20
        marker.scale.z = 0.20

        marker.color.a = 1.0
        marker.color.r = 1.0
        marker.color.g = 0.1
        marker.color.b = 0.1

        self.marker_pub.publish(marker)

    def publish_boundary_marker(self):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "boundary"
        marker.id = 3
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD

        marker.scale.x = 0.03

        marker.color.a = 1.0
        marker.color.r = 0.1
        marker.color.g = 0.2
        marker.color.b = 1.0

        corners = [
            (self.xmin, self.ymin, 0.02),
            (self.xmax, self.ymin, 0.02),
            (self.xmax, self.ymax, 0.02),
            (self.xmin, self.ymax, 0.02),
            (self.xmin, self.ymin, 0.02),
        ]

        for cx, cy, cz in corners:
            p = Point()
            p.x = float(cx)
            p.y = float(cy)
            p.z = float(cz)
            marker.points.append(p)

        self.marker_pub.publish(marker)

    def publish_goal_text_marker(self):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "goal_text"
        marker.id = 4
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        marker.pose.position.x = float(self.goal_x)
        marker.pose.position.y = float(self.goal_y)
        marker.pose.position.z = 0.45
        marker.pose.orientation.w = 1.0

        marker.scale.z = 0.25

        marker.color.a = 1.0
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0

        text = f"Goal\nx={self.goal_x:.2f}\ny={self.goal_y:.2f}"

        if self.current_x is not None and self.current_y is not None:
            dx = self.goal_x - self.current_x
            dy = self.goal_y - self.current_y
            dist = math.hypot(dx, dy)
            text += f"\ndist={dist:.2f}m"

        marker.text = text
        self.marker_pub.publish(marker)


    def publish_goal_line_marker(self):
        if self.current_x is None or self.current_y is None:
            return

        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "goal_line"
        marker.id = 5
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD

        marker.scale.x = 0.025

        marker.color.a = 1.0
        marker.color.r = 0.8
        marker.color.g = 0.2
        marker.color.b = 1.0

        p0 = Point()
        p0.x = float(self.current_x)
        p0.y = float(self.current_y)
        p0.z = 0.05

        p1 = Point()
        p1.x = float(self.goal_x)
        p1.y = float(self.goal_y)
        p1.z = 0.05

        marker.points.append(p0)
        marker.points.append(p1)

        self.marker_pub.publish(marker)

    def publish_obstacle_markers(self):
        for i, obs in enumerate(self.obstacles):
            x = obs["x"]
            y = obs["y"]
            radius = obs["radius"]

            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "obstacle"
            marker.id = 100 + i
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD

            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.12
            marker.pose.orientation.w = 1.0

            diameter = 2.0 * radius
            marker.scale.x = diameter
            marker.scale.y = diameter
            marker.scale.z = 0.24

            marker.color.a = 0.85
            marker.color.r = 1.0
            marker.color.g = 0.2
            marker.color.b = 0.1

            marker.lifetime.sec = 1
            self.marker_pub.publish(marker)

            safety = Marker()
            safety.header.frame_id = "map"
            safety.header.stamp = self.get_clock().now().to_msg()
            safety.ns = "obstacle_safety"
            safety.id = 200 + i
            safety.type = Marker.CYLINDER
            safety.action = Marker.ADD

            safety.pose.position.x = x
            safety.pose.position.y = y
            safety.pose.position.z = 0.02
            safety.pose.orientation.w = 1.0

            safe_radius = radius + self.safety_margin
            safety.scale.x = 2.0 * safe_radius
            safety.scale.y = 2.0 * safe_radius
            safety.scale.z = 0.02

            safety.color.a = 0.25
            safety.color.r = 1.0
            safety.color.g = 0.8
            safety.color.b = 0.0

            safety.lifetime.sec = 1
            self.marker_pub.publish(safety)

            cbf_boundary = Marker()
            cbf_boundary.header.frame_id = "map"
            cbf_boundary.header.stamp = self.get_clock().now().to_msg()
            cbf_boundary.ns = "cbf_boundary"
            cbf_boundary.id = 300 + i
            cbf_boundary.type = Marker.LINE_STRIP
            cbf_boundary.action = Marker.ADD

            cbf_boundary.pose.orientation.w = 1.0
            cbf_boundary.scale.x = 0.035

            cbf_boundary.color.a = 0.95
            cbf_boundary.color.r = 1.0
            cbf_boundary.color.g = 0.15
            cbf_boundary.color.b = 0.0

            cbf_radius = (
                self.robot_radius + radius
                + self.safety_margin + self.lookahead
            )
            for k in range(49):
                angle = 2.0 * math.pi * k / 48.0
                p = Point()
                p.x = float(x + cbf_radius * math.cos(angle))
                p.y = float(y + cbf_radius * math.sin(angle))
                p.z = 0.055
                cbf_boundary.points.append(p)

            cbf_boundary.lifetime.sec = 1
            self.marker_pub.publish(cbf_boundary)


def main():
    rclpy.init()
    node = ViconRvizMarker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
