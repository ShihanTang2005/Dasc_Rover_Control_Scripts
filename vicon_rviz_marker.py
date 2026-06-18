#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from vicon_receiver.msg import Position

from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, TransformStamped
from tf2_ros import TransformBroadcaster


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

        # 先随便设一个目标点，单位是 meter，后面可以改
        self.goal_x = 1.0
        self.goal_y = -2.0

        self.current_x = None
        self.current_y = None

        # 先随便设场地边界，后面拿 Vicon 实测四角再改
        self.xmin = -4.0
        self.xmax = 4.0
        self.ymin = -4.0
        self.ymax = 4.0

        self.timer = self.create_timer(0.3, self.publish_static_markers)
        self.get_logger().info("Vicon RViz marker node started.")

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


def main():
    rclpy.init()
    node = ViconRvizMarker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()