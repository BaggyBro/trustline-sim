#!/usr/bin/env python3

import json
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32, String


class PipeFollowerController:
    """Convert fitted cross-section lateral error into a safe velocity command."""

    def __init__(self, cruise_speed=0.08, angular_gain=1.0, max_angular_speed=1.0):
        self.cruise_speed = float(cruise_speed)
        self.angular_gain = float(angular_gain)
        self.max_angular_speed = abs(float(max_angular_speed))

    def command(self, cy, speed_override=1.0):
        # Override in [-1, 1]: 1 = cruise, 0 = stop, negative = reverse (RETREAT).
        speed_factor = max(-1.0, min(1.0, float(speed_override)))
        linear_x = self.cruise_speed * speed_factor
        # Driving backwards, the same turn moves the rover the opposite way
        # sideways, so the steering correction has to flip sign.
        direction = -1.0 if linear_x < 0.0 else 1.0
        angular_z = -self.angular_gain * float(cy) * direction
        angular_z = max(-self.max_angular_speed, min(self.max_angular_speed, angular_z))
        return linear_x, angular_z


class PipeFollowerNode(Node):
    def __init__(self):
        super().__init__('pipe_follower')
        self.declare_parameter('cruise_speed', 0.08)
        self.declare_parameter('angular_gain', 1.0)
        self.declare_parameter('max_angular_speed', 1.0)
        self.declare_parameter('geometry_timeout', 0.5)
        self.declare_parameter('geometry_topic', '/lidar_geometry')

        self.controller = PipeFollowerController(
            self.get_parameter('cruise_speed').value,
            self.get_parameter('angular_gain').value,
            self.get_parameter('max_angular_speed').value,
        )
        self.geometry_timeout = float(self.get_parameter('geometry_timeout').value)
        geometry_topic = self.get_parameter('geometry_topic').value
        self.last_geometry_received = None
        self.latest_cy = 0.0
        self.speed_override = 1.0

        self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.geometry_subscription = self.create_subscription(
            String, geometry_topic, self.geometry_callback, 10)
        self.override_subscription = self.create_subscription(
            Float32, '/nav/speed_override', self.override_callback, 10)
        self.timer = self.create_timer(0.05, self.control_callback)
        self.get_logger().info('Pipe follower started; waiting for LiDAR geometry.')

    def geometry_callback(self, message):
        try:
            geometry = json.loads(message.data)
            self.latest_cy = float(geometry['cy_m'])
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as error:
            self.get_logger().error(f'Invalid LiDAR geometry message: {error}')
            return
        self.last_geometry_received = time.monotonic()

    def override_callback(self, message):
        self.speed_override = max(-1.0, min(1.0, float(message.data)))

    def control_callback(self):
        geometry_age = None
        if self.last_geometry_received is not None:
            geometry_age = time.monotonic() - self.last_geometry_received

        if geometry_age is None or geometry_age > self.geometry_timeout:
            self.publish_command(0.0, 0.0)
            return

        linear_x, angular_z = self.controller.command(
            self.latest_cy,
            self.speed_override,
        )
        self.publish_command(linear_x, angular_z)

    def publish_command(self, linear_x, angular_z):
        command = Twist()
        command.linear.x = linear_x
        command.angular.z = angular_z
        self.cmd_publisher.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = PipeFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_command(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
