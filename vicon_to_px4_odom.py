#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from vicon_receiver.msg import Position
from px4_msgs.msg import VehicleOdometry


class ViconToPX4Odom(Node):
    def __init__(self):
        super().__init__('vicon_to_px4_odom')

        self.sub = self.create_subscription(
            Position,
            '/vicon/shihanRover6_10/shihanRover6_10',
            self.cb,
            10
        )

        self.pub = self.create_publisher(
            VehicleOdometry,
            '/px4_1/fmu/in/vehicle_visual_odometry',
            10
        )
        self.last_t = None
        self.last_pos = None
        self.get_logger().info('Vicon -> PX4 odometry bridge started')

    def cb(self, msg: Position):
        odom = VehicleOdometry()

        now_us = int(self.get_clock().now().nanoseconds / 1000)
        odom.timestamp = now_us
        odom.timestamp_sample = now_us

        # 先按 Kaleb README 里的 ENU/Vicon -> PX4 NED 经验转换：
        # x = vicon_y, y = vicon_x, z = -vicon_z
        px4_x = msg.x_trans / 1000.0
        px4_y = msg.y_trans / 1000.0
        px4_z = msg.z_trans / 1000.0
        odom.position = [float(px4_x), float(px4_y), float(px4_z)]

        # 先暂时直接塞 quaternion；后面再校正 yaw / 坐标系
        odom.q = [
            float(msg.w),
            float(msg.x_rot),
            float(msg.y_rot),
            float(msg.z_rot),
        ]

        odom.pose_frame = VehicleOdometry.POSE_FRAME_NED
        
        odom.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED

        pos = odom.position
        t = now_us / 1e6

        if self.last_t is not None:
            dt = t - self.last_t
            if dt > 0.001:
                odom.velocity = [
                    float((pos[0] - self.last_pos[0]) / dt),
                    float((pos[1] - self.last_pos[1]) / dt),
                    float((pos[2] - self.last_pos[2]) / dt),
                ]
            else:
                odom.velocity = [float('nan'), float('nan'), float('nan')]
        else:
            odom.velocity = [float('nan'), float('nan'), float('nan')]

        self.last_t = t
        self.last_pos = list(pos)


        odom.angular_velocity = [float('nan'), float('nan'), float('nan')]

        odom.position_variance = [0.01, 0.01, 0.01]
        odom.orientation_variance = [0.01, 0.01, 0.01]
        odom.velocity_variance = [0.05, 0.05, 0.05]

        self.pub.publish(odom)


def main():
    rclpy.init()
    node = ViconToPX4Odom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
