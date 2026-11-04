#!/usr/bin/env python3
"""Receive Mesh UDP commands on one rover and publish local ROS /cmd_vel."""

import argparse
import ipaddress
import socket
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from protocol import NAME_BYTES, unpack_command


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class MeshCmdVelReceiver(Node):
    def __init__(self, args):
        super().__init__(f"{args.rover}_mesh_cmd_vel_receiver")
        self.rover = args.rover
        self.allowed_sender_ip = args.allowed_sender_ip
        self.timeout_sec = args.timeout_sec
        self.max_linear = args.max_linear
        self.max_angular = args.max_angular
        self.last_receive_time = None
        self.last_session = None
        self.last_sequence = None
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.timed_out = True

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((args.bind_ip, args.port))
        self.sock.setblocking(False)

        self.publisher = self.create_publisher(Twist, args.output_topic, 10)
        self.create_timer(0.005, self.poll_udp)
        self.create_timer(1.0 / args.publish_rate_hz, self.publish_command)

        self.get_logger().info(
            f"Listening udp://{args.bind_ip}:{args.port} for {self.rover}; "
            f"publishing {args.output_topic}; timeout={self.timeout_sec:.3f}s"
        )
        if self.allowed_sender_ip:
            self.get_logger().info(
                f"Only accepting laptop source IP {self.allowed_sender_ip}"
            )

    def is_new_packet(self, session: int, sequence: int) -> bool:
        if session != self.last_session or self.last_sequence is None:
            return True
        difference = (sequence - self.last_sequence) & 0xFFFFFFFF
        return 0 < difference < 0x80000000

    def poll_udp(self):
        for _ in range(32):
            try:
                data, address = self.sock.recvfrom(256)
            except BlockingIOError:
                return
            except OSError as exc:
                self.get_logger().error(f"UDP receive failed: {exc}")
                return

            if self.allowed_sender_ip and address[0] != self.allowed_sender_ip:
                continue
            try:
                packet = unpack_command(data)
            except ValueError as exc:
                self.get_logger().warn(f"Dropping malformed UDP command: {exc}")
                continue
            if packet.rover != self.rover:
                continue
            if not self.is_new_packet(packet.session, packet.sequence):
                continue

            self.last_session = packet.session
            self.last_sequence = packet.sequence
            self.last_receive_time = time.monotonic()
            self.linear_x = clamp(packet.linear_x, self.max_linear)
            self.angular_z = clamp(packet.angular_z, self.max_angular)
            if self.timed_out:
                self.get_logger().info("Mesh command stream connected")
            self.timed_out = False

    def publish_values(self, linear_x: float, angular_z: float):
        message = Twist()
        message.linear.x = float(linear_x)
        message.angular.z = float(angular_z)
        self.publisher.publish(message)

    def publish_command(self):
        now = time.monotonic()
        fresh = (
            self.last_receive_time is not None
            and now - self.last_receive_time <= self.timeout_sec
        )
        if fresh:
            self.publish_values(self.linear_x, self.angular_z)
            return

        self.publish_values(0.0, 0.0)
        if not self.timed_out and self.last_receive_time is not None:
            self.get_logger().warn("Mesh command timeout; publishing zero cmd_vel")
        self.timed_out = True

    def close(self):
        self.publish_values(0.0, 0.0)
        self.sock.close()


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rover", required=True)
    parser.add_argument("--bind-ip", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=42000)
    parser.add_argument("--allowed-sender-ip", default="")
    parser.add_argument("--output-topic", default="/cmd_vel")
    parser.add_argument("--timeout-sec", type=float, default=0.25)
    parser.add_argument("--publish-rate-hz", type=float, default=30.0)
    parser.add_argument("--max-linear", type=float, default=1.25)
    parser.add_argument("--max-angular", type=float, default=3.30)
    args, ros_args = parser.parse_known_args()

    try:
        rover_name = args.rover.encode("ascii")
    except UnicodeEncodeError as exc:
        parser.error(f"invalid --rover: {exc}")
    if not rover_name or len(rover_name) > NAME_BYTES:
        parser.error(f"--rover must contain 1..{NAME_BYTES} ASCII bytes")

    for label, value in (
        ("--bind-ip", args.bind_ip),
        ("--allowed-sender-ip", args.allowed_sender_ip),
    ):
        if not value:
            continue
        try:
            ipaddress.IPv4Address(value)
        except ipaddress.AddressValueError as exc:
            parser.error(f"invalid {label}: {exc}")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be in 1..65535")
    if args.timeout_sec <= 0.0 or args.publish_rate_hz <= 0.0:
        parser.error("timeout and publish rate must be positive")
    if args.max_linear <= 0.0 or args.max_angular <= 0.0:
        parser.error("velocity limits must be positive")
    return args, ros_args


def main():
    args, ros_args = parse_args()
    rclpy.init(args=ros_args)
    node = MeshCmdVelReceiver(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
