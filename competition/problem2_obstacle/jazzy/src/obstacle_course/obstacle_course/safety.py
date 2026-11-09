"""Provided command watchdog. Obstacle detection and driving remain student tasks."""
import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from .nodes import fresh, seconds


class Safety(Node):
    def __init__(self):
        super().__init__('obstacle_safety')
        self.request = Twist()
        self.request_stamp = self.scan_stamp = self.odom_stamp = None
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(Twist, '/obstacle/drive_request', self.on_command, 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_command(self, message):
        self.request, self.request_stamp = message, self.now()

    def on_scan(self, message):
        self.scan_stamp = seconds(message.header.stamp)

    def on_odom(self, message):
        self.odom_stamp = seconds(message.header.stamp)

    def tick(self):
        output = Twist()
        valid = all(fresh(self.now(), stamp, .5) for stamp in
                    (self.request_stamp, self.scan_stamp, self.odom_stamp))
        speed, angular = self.request.linear.x, self.request.angular.z
        if valid and math.isfinite(speed) and math.isfinite(angular):
            output.linear.x = max(0.0, min(.5, speed))
            output.angular.z = max(-1.8, min(1.8, angular))
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = Safety()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
