"""Provided data formats, timestamps and dispatch for three student ROS nodes."""
import importlib
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path

from .geometry import Geometry, OdomPose, wrap


def seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


def fresh(now, stamp, timeout=.7):
    return stamp is not None and -.1 <= now-stamp <= timeout


class OdomNode(Node):
    def __init__(self, name):
        super().__init__(name)
        self.geometry = Geometry(self.declare_parameter('map_path', '').value)
        self.odom_pose = OdomPose(self.geometry)
        self.pose = None
        self.pose_stamp = None
        self.pose_history = deque(maxlen=120)
        self.failed = False

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_odom(self, message):
        self.pose = self.odom_pose.update(message)
        self.pose_stamp = seconds(message.header.stamp)
        self.pose_history.append((self.pose_stamp, self.pose))

    def pose_at(self, stamp):
        if not self.pose_history or not self.pose_history[0][0] <= stamp <= self.pose_history[-1][0]:
            return None
        previous_stamp, previous_pose = self.pose_history[0]
        for next_stamp, next_pose in self.pose_history:
            if next_stamp >= stamp:
                fraction = 0.0 if next_stamp == previous_stamp else (stamp-previous_stamp)/(next_stamp-previous_stamp)
                return (previous_pose[0]+fraction*(next_pose[0]-previous_pose[0]),
                        previous_pose[1]+fraction*(next_pose[1]-previous_pose[1]),
                        wrap(previous_pose[2]+fraction*wrap(next_pose[2]-previous_pose[2])))
            previous_stamp, previous_pose = next_stamp, next_pose
        return None

    def report_error(self, exception):
        self.failed = True
        self.get_logger().error(f'Student code stopped: {exception}. Fix the file and restart.')


class PerceptionBase(OdomNode):
    def __init__(self):
        super().__init__('obstacle_perception')
        self.dynamic = np.zeros_like(self.geometry.static)
        self.pending_scan = None
        self.connect_topics()
        self.create_timer(.02, self.process_scan)

    def on_scan(self, scan):
        self.pending_scan = scan

    def process_scan(self):
        scan = self.pending_scan
        if scan is None:
            return
        if self.failed or not fresh(self.now(), self.pose_stamp) or not fresh(self.now(), seconds(scan.header.stamp)):
            return
        pose = self.pose_at(seconds(scan.header.stamp))
        if pose is None:
            return
        self.pending_scan = None
        try:
            grid = self.update_costmap(scan, pose)
            if grid is None:
                return
            grid = np.asarray(grid)
            if grid.shape != self.geometry.static.shape or not np.all(np.isin(grid, (-1, 0, 100))):
                raise ValueError('Costmap must have the public grid shape and values -1, 0 or 100')
            message = OccupancyGrid()
            message.header.stamp, message.header.frame_id = scan.header.stamp, 'map'
            message.info.resolution = self.geometry.resolution
            message.info.width, message.info.height = self.geometry.width, self.geometry.height
            message.info.origin.position.x, message.info.origin.position.y = self.geometry.origin
            message.info.origin.orientation.w = 1.0
            message.data = grid.astype(np.int8).ravel().tolist()
            self.publish_costmap(message)
        except Exception as exc:
            self.report_error(exc)


class PlannerBase(OdomNode):
    def __init__(self):
        super().__init__('obstacle_planner')
        self.grid = None
        self.grid_stamp = None
        self.previous_path = []
        self.plan_count = 0
        self.connect_topics()
        self.create_timer(.25, self.tick)

    def on_costmap(self, message):
        if (message.header.frame_id != 'map' or message.info.width != self.geometry.width or
                message.info.height != self.geometry.height or
                not math.isclose(message.info.resolution, self.geometry.resolution, rel_tol=1e-5) or
                len(message.data) != self.geometry.width*self.geometry.height):
            self.grid = None
            return
        self.grid = np.asarray(message.data, dtype=np.int8).reshape(self.geometry.static.shape)
        self.grid_stamp = seconds(message.header.stamp)

    def tick(self):
        if (self.failed or self.grid is None or not fresh(self.now(), self.pose_stamp) or
                not fresh(self.now(), self.grid_stamp)):
            return
        try:
            points = self.plan(self.grid, self.pose, self.previous_path)
            self.previous_path = list(points) if points is not None else []
            message = Path()
            message.header.frame_id, message.header.stamp = 'map', self.get_clock().now().to_msg()
            for x, y in self.previous_path:
                if not math.isfinite(x) or not math.isfinite(y):
                    raise ValueError('Path coordinates must be finite')
                point = PoseStamped()
                point.header = message.header
                point.pose.position.x, point.pose.position.y = float(x), float(y)
                point.pose.orientation.w = 1.0
                message.poses.append(point)
            self.publish_path(message)
        except Exception as exc:
            self.report_error(exc)


class ControllerBase(OdomNode):
    def __init__(self):
        super().__init__('obstacle_controller')
        self.path = []
        self.path_stamp = self.scan_stamp = None
        self.scan = None
        self.connect_topics()
        self.create_timer(.05, self.tick)

    def on_path(self, message):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in message.poses]
        self.path_stamp = seconds(message.header.stamp)

    def on_scan(self, message):
        self.scan, self.scan_stamp = message, seconds(message.header.stamp)

    def tick(self):
        command = Twist()
        if (not self.failed and self.path and self.scan is not None and
                all(fresh(self.now(), stamp) for stamp in (self.pose_stamp, self.path_stamp, self.scan_stamp))):
            try:
                result = self.drive(self.path, self.pose, self.scan)
                if result is not None:
                    command.linear.x, command.angular.z = map(float, result)
            except Exception as exc:
                self.report_error(exc)
        self.publish_request(command)


def run(role):
    rclpy.init()
    selector = Node('obstacle_mode_selector')
    mode = selector.declare_parameter('mode', 'student').value
    selector.destroy_node()
    if mode != 'student':
        raise ValueError('mode must be student')
    module = importlib.import_module(f'.{mode}.{role}', 'obstacle_course')
    node = module.StudentNode()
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


def perception_main():
    run('perception')


def planner_main():
    run('planner')


def controller_main():
    run('controller')
