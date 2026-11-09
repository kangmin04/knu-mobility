"""Gazebo adapter: physics in, camera/settings/status out, bounded commands back."""

import json
import math
from pathlib import Path
import time
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from .camera import render_camera
from .course import load_course, public_settings
from .dashboard import Dashboard
from .engine import Command, Race, limit_command


class Simulator(Node):
    def __init__(self):
        super().__init__("race_sim")
        backend = self.declare_parameter("backend", "gazebo").value
        if backend != "gazebo":
            raise ValueError("This simulator requires Gazebo")
        port = int(self.declare_parameter("port", 8090).value)
        self.output = Path(
            self.declare_parameter("result_path", "output/result.json").value
        ).expanduser()
        self.course = load_course(self.declare_parameter("course_path", "arena").value)
        self.race, self.bridge = Race(self.course), CvBridge()
        self.command = Command()
        self.last_command = self.last_odom = -100.0
        self.started = self.saved = False
        self.external_pose = None
        self.external_speed = 0.0
        self.previous_time = None
        self.frame_count = 0
        self.last_dashboard_wall = 0.0
        self.dashboard = Dashboard(port) if port else None
        if self.dashboard:
            self.create_subscription(
                CompressedImage,
                "/race/lane_debug/compressed",
                lambda msg: self.dashboard.update_lane(bytes(msg.data)),
                qos_profile_sensor_data,
            )
        settings_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.course_pub = self.create_publisher(String, "/race/course", settings_qos)
        self.image_pub = self.create_publisher(
            Image, "/race/camera/image_raw", qos_profile_sensor_data
        )
        self.status_pub = self.create_publisher(String, "/race/status", 5)
        self.gazebo_pub = self.create_publisher(Twist, "/race/internal/cmd_vel", 5)
        self.create_subscription(Twist, "/race/cmd_vel", self.on_command, 5)
        self.create_subscription(
            Odometry, "/race/internal/odometry", self.on_odometry, 10
        )
        self.create_timer(0.05, self.tick)
        self.publish_settings()
        self.get_logger().info(
            f"Gazebo arena: http://localhost:{port}; waiting for student commands"
        )

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_command(self, msg):
        self.command = limit_command(Command(msg.linear.x, msg.angular.z), self.course)
        self.last_command = self.now()
        self.started = True

    def on_odometry(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.external_pose = (
            p.x,
            p.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
        )
        self.external_speed = math.hypot(
            msg.twist.twist.linear.x, msg.twist.twist.linear.y
        )
        self.last_odom = self.now()

    def publish_settings(self):
        self.course_pub.publish(
            String(data=json.dumps(public_settings(self.course), ensure_ascii=False))
        )

    def _publish_camera(self):
        frame = render_camera(self.course, self.race.pose)
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "synthetic_camera_optical_frame"
        self.image_pub.publish(msg)
        if self.dashboard and time.monotonic() - self.last_dashboard_wall >= 0.1:
            self.dashboard.update(
                self.race.snapshot(),
                self.course,
                cv2.imencode(".jpg", frame)[1].tobytes(),
                "gazebo",
            )
            self.last_dashboard_wall = time.monotonic()

    def _publish_status(self):
        snapshot = self.race.snapshot()
        if self.race.status != "running" and not self.saved:
            self.output.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.output.with_suffix(self.output.suffix + ".tmp")
            temporary.write_text(
                json.dumps(
                    dict(snapshot, backend="gazebo"), indent=2, ensure_ascii=False
                )
                + "\n",
                encoding="utf-8",
            )
            temporary.replace(self.output)
            self.saved = True
            self.get_logger().info(
                f"RESULT {self.race.status}: {self.race.elapsed:.1f}s -> {self.output.resolve()}"
            )
        self.status_pub.publish(String(data=json.dumps(snapshot)))

    def tick(self):
        now = self.now()
        dt = 0.0 if self.previous_time is None else now - self.previous_time
        self.previous_time = now
        odom_ready = self.external_pose is not None and 0 <= now - self.last_odom < 0.5
        if odom_ready:
            if self.started and dt > 0:
                self.race.advance(
                    dt,
                    external_pose=self.external_pose,
                    external_speed=self.external_speed,
                )
            elif not self.started:
                self.race.pose = self.external_pose
        msg = Twist()
        if (
            odom_ready
            and self.race.status == "running"
            and 0 <= now - self.last_command < 0.5
        ):
            msg.linear.x, msg.angular.z = self.command.speed, self.command.yaw_rate
        self.gazebo_pub.publish(msg)
        if not odom_ready:
            return
        if self.frame_count % 2 == 0:
            self._publish_camera()
        if self.frame_count % 20 == 0:
            self.publish_settings()
        self.frame_count += 1
        self._publish_status()

    def close(self):
        if rclpy.ok():
            self.gazebo_pub.publish(Twist())
        if self.dashboard:
            self.dashboard.close()


def main(args=None):
    rclpy.init(args=args)
    node = Simulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
