"""Provided referee using Gazebo ground truth and physical contact sensors."""
import json
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String
from PIL import Image, ImageDraw

from .geometry import Geometry
from .layout import edges, walls
from .nodes import seconds


class Judge(Node):
    def __init__(self):
        super().__init__('obstacle_judge')
        self.geometry = Geometry(self.declare_parameter('map_path', '').value)
        self.output = Path(self.declare_parameter('result_path', 'output/result.json').value)
        self.limit = float(self.declare_parameter('time_limit', 240.0).value)
        self.boxes = json.loads(self.declare_parameter('boxes_json', '[]').value)
        self.case = self.declare_parameter('case', 'clear').value
        self.start = self.last_time = None
        self.last_contact = -10.0
        self.contacts = 0
        self.distance = self.parked = 0.0
        self.trace = []
        self.result = None
        self.publisher = self.create_publisher(String, '/obstacle/status', 1)
        self.create_subscription(Odometry, '/odom', self.on_pose, 10)
        self.create_subscription(Contacts, '/obstacle/internal/contacts', self.on_contact, 10)

    def on_contact(self, message):
        if self.start is None or self.result is not None:
            return
        now = seconds(message.header.stamp)
        # Only course walls and unknown boxes publish this topic; the floor does not.
        if now-self.last_contact >= .5 and message.contacts:
            self.contacts += 1
            self.last_contact = now

    def on_pose(self, message):
        if self.result is not None:
            return
        now = seconds(message.header.stamp)
        if self.start is None:
            self.start = self.last_time = now
        dt = max(0.0, now-self.last_time)
        self.last_time = now
        p = message.pose.pose.position
        point = (p.x, p.y)
        if self.trace:
            self.distance += math.dist(point, self.trace[-1])
        self.trace.append(point)
        speed = math.hypot(message.twist.twist.linear.x, message.twist.twist.linear.y)
        arrived = math.dist(point, self.geometry.goal) <= .22 and speed < .025
        self.parked = self.parked+dt if arrived else 0.0
        elapsed = now-self.start
        status = 'finished' if self.parked >= 1.0 else 'timeout' if elapsed >= self.limit else 'running'
        snapshot = dict(status=status, case=self.case, sim_seconds=round(elapsed, 3),
                        collision_count=self.contacts, distance_m=round(self.distance, 3))
        if status != 'running':
            self.result = snapshot
            self.output.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.output.with_suffix('.tmp')
            temporary.write_text(json.dumps(snapshot, indent=2)+'\n', encoding='utf-8')
            temporary.replace(self.output)
            self.draw_trace()
            self.get_logger().info(f'RESULT {json.dumps(snapshot)} -> {self.output}')
        self.publisher.publish(String(data=json.dumps(snapshot)))

    def draw_trace(self):
        image = Image.new('RGB', (900, 800), '#fafaf8')
        draw = ImageDraw.Draw(image)
        scale = self.geometry.scale
        zoom = 680/((self.geometry.layout['size']+1)*scale)

        def pixel(point):
            return 55+point[0]*zoom, 730-point[1]*zoom

        layout = self.geometry.layout
        for _, a, b in walls(layout['size'], edges(layout)):
            draw.line((pixel((a[0]*scale, a[1]*scale)), pixel((b[0]*scale, b[1]*scale))),
                      fill='#49627b', width=8)
        for x, y, width, depth in self.boxes:
            draw.rectangle((pixel((x-width/2, y+depth/2)), pixel((x+width/2, y-depth/2))), fill='#e78236')
        if len(self.trace) > 1:
            draw.line([pixel(point) for point in self.trace], fill='#078ccc', width=3)
        for point, color in ((self.geometry.start, '#148e77'), (self.geometry.goal, '#bc438e')):
            x, y = pixel(point)
            draw.ellipse((x-6, y-6, x+6, y+6), fill=color)
        draw.text((30, 20), f'Gazebo / {self.case} / {self.result["status"]} / contacts={self.contacts}', fill='#172d42')
        image.save(self.output.with_name(self.output.stem+'-trajectory.png'))


def main():
    rclpy.init()
    node = Judge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
