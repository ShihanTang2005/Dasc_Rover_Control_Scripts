#!/usr/bin/env python3
"""Publish virtual circular obstacles on a shared obstacle topic.

This node is intentionally separate from the controller. Today it can
describe hand-placed RViz/test obstacles; later a perception node can
publish the same `CircleObstacleArray` message without changing the
CBF controller.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.qos import ReliabilityPolicy
from rover_cbf_msgs.msg import CircleObstacle, CircleObstacleArray


class VirtualObstaclePublisher(Node):
    def __init__(self):
        super().__init__('virtual_obstacle_publisher')

        self.declare_parameter('obstacle_topic', '/obstacles')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('publish_rate_hz', 5.0)
        # Optional compact CLI form:
        #   obs0:x,y,r[,vx,vy]; obs1:x,y,r[,vx,vy]
        # Example:
        #   obs0:0.0,-1.0,0.25; obs1:1.0,-0.5,0.30
        self.declare_parameter('obstacles', '')
        self.declare_parameter('obstacle_names', ['virtual_obstacle_0'])
        self.declare_parameter('obstacle_xs', [0.0])
        self.declare_parameter('obstacle_ys', [-1.0])
        self.declare_parameter('obstacle_radii', [0.25])
        self.declare_parameter('obstacle_vxs', [0.0])
        self.declare_parameter('obstacle_vys', [0.0])

        self.topic = str(self.get_parameter('obstacle_topic').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        rate_hz = float(self.get_parameter('publish_rate_hz').value)

        obstacle_spec = str(self.get_parameter('obstacles').value).strip()
        if obstacle_spec:
            (self.names, self.xs, self.ys, self.radii,
             self.vxs, self.vys) = self._parse_obstacle_spec(obstacle_spec)
        else:
            self.names = [
                str(v) for v in self.get_parameter('obstacle_names').value]
            self.xs = self._float_list('obstacle_xs')
            self.ys = self._float_list('obstacle_ys')
            self.radii = self._float_list('obstacle_radii')
            self.vxs = self._match_len(
                self._float_list('obstacle_vxs'), 'vxs')
            self.vys = self._match_len(
                self._float_list('obstacle_vys'), 'vys')

        n = len(self.xs)
        if len(self.ys) != n or len(self.radii) != n:
            raise ValueError(
                'obstacle_xs, obstacle_ys, and obstacle_radii must match')
        if len(self.names) != n:
            if self.names == ['virtual_obstacle_0']:
                self.names = [f'virtual_obstacle_{i}' for i in range(n)]
            else:
                raise ValueError(
                    'obstacle_names must match obstacle_xs length')
        if any(r <= 0.0 for r in self.radii):
            raise ValueError('obstacle_radii must all be positive')

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(
            CircleObstacleArray, self.topic, qos)
        self.create_timer(1.0 / max(rate_hz, 1e-6), self._publish)

        self.get_logger().info(
            f'publishing {n} virtual obstacles on {self.topic!r} '
            f'in frame {self.frame_id!r}')

    def _float_list(self, param_name):
        return [float(v) for v in self.get_parameter(param_name).value]

    def _match_len(self, values, label):
        n = len(self.xs)
        if len(values) == n:
            return values
        if len(values) == 1:
            return values * n
        raise ValueError(f'obstacle_{label} must have length 1 or {n}')
    
    # parse the compact obstacle specification string, which is in the format of:
    #   obs0:x,y,r[,vx,vy]; obs1:x,y,r[,vx,vy]; ...
    def _parse_obstacle_spec(self, spec):
        names, xs, ys, radii, vxs, vys = [], [], [], [], [], []
        for i, raw_item in enumerate(spec.split(';')):
            item = raw_item.strip()
            if not item:
                continue

            if ':' in item:
                name, values_text = item.split(':', 1)
                name = name.strip() or f'virtual_obstacle_{i}'
            else:
                name = f'virtual_obstacle_{i}'
                values_text = item

            values = [float(v.strip()) for v in values_text.split(',')]
            if len(values) not in (3, 5):
                raise ValueError(
                    'obstacles entries must be name:x,y,r[,vx,vy]')

            names.append(name)
            xs.append(values[0])
            ys.append(values[1])
            radii.append(values[2])
            vxs.append(values[3] if len(values) == 5 else 0.0)
            vys.append(values[4] if len(values) == 5 else 0.0)

        if not xs:
            raise ValueError('obstacles parameter did not define any obstacle')
        return names, xs, ys, radii, vxs, vys


    def _publish(self):
        msg = CircleObstacleArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        for name, x, y, radius, vx, vy in zip(
                self.names, self.xs, self.ys, self.radii, self.vxs, self.vys):
            obs = CircleObstacle()
            obs.name = name
            obs.center.x = float(x)
            obs.center.y = float(y)
            obs.center.z = 0.0
            obs.velocity.x = float(vx)
            obs.velocity.y = float(vy)
            obs.velocity.z = 0.0
            obs.radius = float(radius)
            msg.obstacles.append(obs)

        self.pub.publish(msg)


def main():
    rclpy.init()
    node = VirtualObstaclePublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
