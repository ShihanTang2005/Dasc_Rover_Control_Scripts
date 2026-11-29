#!/usr/bin/env python3
import json
import math
import os
import socket

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from vicon_receiver.msg import Position
from geometry_msgs.msg import Twist


class UdpStateBridge(Node):
    def __init__(self):
        super().__init__("udp_state_bridge_galactic")

        self.host_ip = os.environ.get("DIFF_CVAR_HOST_IP", "192.168.1.100")
        self.host_port = int(os.environ.get("DIFF_CVAR_HOST_PORT", "41000"))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.robot = None
        self.obstacles = {}
        self.last_obs = {}

        self.create_subscription(Odometry, "/rover/ekf_odom", self.on_robot, 10)
        self.cmd_listen_ip = os.environ.get("DIFF_CVAR_CMD_LISTEN_IP", "0.0.0.0")
        
        self.cmd_listen_port = int(os.environ.get("DIFF_CVAR_CMD_LISTEN_PORT", "41001"))
        self.cmd_topic = os.environ.get("DIFF_CVAR_CMD_TOPIC", "/cmd_vel_target")

        self.cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cmd_sock.bind((self.cmd_listen_ip, self.cmd_listen_port))
        self.cmd_sock.setblocking(False)

        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.create_timer(0.002, self.poll_cmd)

        self.get_logger().info(
            "UDP cmd bridge listening on %s:%d, publishing %s"
            % (self.cmd_listen_ip, self.cmd_listen_port, self.cmd_topic)
        )
        topics = [
            ("human0", "/vicon/obstacle_1/obstacle_1"),
            ("human1", "/vicon/obstacle_2/obstacle_2"),
            ("human2", "/vicon/obstacle_3/obstacle_3"),
        ]
        for obs_id, topic in topics:
            self.create_subscription(
                Position,
                topic,
                lambda msg, oid=obs_id: self.on_obstacle(oid, msg),
                10,
            )

        self.create_timer(1.0 / 30.0, self.send_packet)
        self.get_logger().info(
            "UDP state bridge sending to %s:%d" % (self.host_ip, self.host_port)
        )

    def on_robot(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t = msg.twist.twist

        self.robot = {
            "x": float(p.x),
            "y": float(p.y),
            "z": float(p.z),
            "qx": float(q.x),
            "qy": float(q.y),
            "qz": float(q.z),
            "qw": float(q.w),
            "v": float(t.linear.x),
            "w": float(t.angular.z),
        }

    def on_obstacle(self, obs_id, msg):
        now = self.get_clock().now().nanoseconds * 1.0e-9

        x = float(msg.x_trans) * 0.001
        y = float(msg.y_trans) * 0.001
        z = float(msg.z_trans) * 0.001

        vx = 0.0
        vy = 0.0
        old = self.last_obs.get(obs_id)
        if old is not None:
            dt = now - old["t"]
            if dt > 1.0e-4:
                vx = (x - old["x"]) / dt
                vy = (y - old["y"]) / dt
                speed = math.hypot(vx, vy)
                if speed > 3.0:
                    vx *= 3.0 / speed
                    vy *= 3.0 / speed

        self.last_obs[obs_id] = {"x": x, "y": y, "t": now}

        self.obstacles[obs_id] = {
            "id": obs_id,
            "x": x,
            "y": y,
            "z": z,
            "qx": float(msg.x_rot),
            "qy": float(msg.y_rot),
            "qz": float(msg.z_rot),
            "qw": float(msg.w),
            "vx": vx,
            "vy": vy,
        }

    def send_packet(self):
        if self.robot is None:
            return

        packet = {
            "stamp": self.get_clock().now().nanoseconds * 1.0e-9,
            "robot": self.robot,
            "obstacles": [
                self.obstacles[k]
                for k in ["human0", "human1", "human2"]
                if k in self.obstacles
            ],
        }

        data = json.dumps(packet).encode("utf-8")
        self.sock.sendto(data, (self.host_ip, self.host_port))
    
    def poll_cmd(self):
        for _ in range(32):
            try:
                data, _addr = self.cmd_sock.recvfrom(4096)
            except BlockingIOError:
                return

            try:
                packet = json.loads(data.decode("utf-8"))
            except Exception as exc:
                self.get_logger().warn("Bad UDP cmd packet: %s" % exc)
                continue

            msg = Twist()
            msg.linear.x = float(packet.get("v", 0.0))
            msg.angular.z = float(packet.get("w", 0.0))
            self.cmd_pub.publish(msg)


def main():
    rclpy.init()
    node = UdpStateBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()