#!/usr/bin/env python3

import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node


class CmdVelToTwistStamped(Node):
    """Arbitrate Nav2 and manual commands for the Ackermann controller."""

    def __init__(self):
        super().__init__('cmd_vel_to_twist_stamped')
        self.publisher = self.create_publisher(
            TwistStamped,
            '/ackermann_steering_controller/reference',
            10,
        )
        self.nav_command = Twist()
        self.nav_command_until = 0.0
        self.manual_command = Twist()
        self.manual_command_until = 0.0
        self.create_subscription(Twist, '/cmd_vel', self.handle_nav_cmd, 10)
        self.create_subscription(Twist, '/manual_cmd_vel', self.handle_manual_cmd, 10)
        self.create_timer(0.02, self.publish_command)

    def handle_nav_cmd(self, message: Twist):
        self.nav_command = message
        self.nav_command_until = time.monotonic() + 0.30

    def handle_manual_cmd(self, message: Twist):
        self.manual_command = message
        self.manual_command_until = time.monotonic() + 0.30

    def publish_command(self):
        stamped = TwistStamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.header.frame_id = 'base_footprint'
        now = time.monotonic()
        if now < self.manual_command_until:
            stamped.twist = self.manual_command
        elif now < self.nav_command_until:
            stamped.twist = self.nav_command
        self.publisher.publish(stamped)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToTwistStamped()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
