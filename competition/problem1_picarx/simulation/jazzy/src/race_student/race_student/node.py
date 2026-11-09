"""ROS wiring for the shared participant controller."""
import json
import importlib
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float32, String
from cv_bridge import CvBridge
from .helpers import Observation
from .car import DriveProfile, drive_step, simulation_profile, to_twist


class StudentNode(Node):
    def __init__(self):
        super().__init__('race_student')
        mode = self.declare_parameter('controller', 'skeleton').value
        if mode not in ('skeleton', 'example'):
            raise ValueError('controller must be skeleton or example')
        module = importlib.import_module('.controller' if mode == 'skeleton' else '.example', 'race_student')
        vision_config = self.declare_parameter('vision_config', '').value
        self.controller = module.Controller(vision_config=vision_config) if vision_config else module.Controller()
        self.bridge = CvBridge()
        self.pose = self.image = self.route = self.distance = None
        self.settings = None
        backend = self.declare_parameter('backend', 'simulation').value
        if backend not in ('simulation', 'picarx'):
            raise ValueError('backend must be simulation or picarx')
        self.real = backend == 'picarx'
        self.vision_only = self.real or self.declare_parameter('vision_only', False).value
        self.image_header_stamp = self.sent_image_stamp = None
        self.image_stamp = None
        self.debug_stamp = None
        self.decision_count = 0
        self.stamps = {}
        self.running = True
        self.failed = False
        route_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.real:
            from picar_lane_interfaces.msg import DriveCommand
            self.drive_command_type = DriveCommand
            course = json.loads(self.declare_parameter('course_json', '{}').value)
            self.settings = course['settings']
            self.profile = DriveProfile(self.declare_parameter('speed_per_power', 0.0).value,
                                        self.declare_parameter('wheelbase', 0.0).value)
            self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
            self.publisher = self.create_publisher(DriveCommand, '/picar/race_command', 1)
        else:
            self.create_subscription(String, '/race/course', self.on_course, route_qos)
            self.create_subscription(Image, '/race/camera/image_raw', self.on_image, qos_profile_sensor_data)
            self.publisher = self.create_publisher(Twist, '/race/cmd_vel', 5)
            if not self.vision_only:
                self.create_subscription(PoseStamped, '/race/pose', self.on_pose, 5)
                self.create_subscription(Path, '/race/route', self.on_route, route_qos)
                self.create_subscription(Float32, '/race/stop_distance', self.on_distance, 5)
                self.create_subscription(String, '/race/status', self.on_status, 5)
        self.decision_pub = self.create_publisher(String, '/race/branch_decision', 10)
        self.debug_pub = self.create_publisher(CompressedImage, '/race/lane_debug/compressed', qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'Controller={mode}; edit race_student/controller.py; PiCar-X-style commands ({backend})')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_pose(self, msg):
        q = msg.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw)
        self.stamps['pose'] = self.now()

    def on_route(self, msg):
        self.route = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_course(self, msg):
        self.settings = json.loads(msg.data)

    def on_image(self, msg):
        self.image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.image_header_stamp = msg.header.stamp
        self.image_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
        self.stamps['image'] = self.now()

    def on_distance(self, msg):
        self.distance = msg.data
        self.stamps['distance'] = self.now()

    def on_status(self, msg):
        self.running = json.loads(msg.data)['status'] == 'running'

    def publish_decisions(self):
        decisions = getattr(self.controller, 'decisions', [])
        for index in range(self.decision_count, len(decisions)):
            data = {'lap': index+1, 'direction': decisions[index], 'source': 'automatic'}
            self.decision_pub.publish(String(data=json.dumps(data)))
            self.get_logger().info(f'Lap {index+1}: automatic -> {decisions[index]}')
        self.decision_count = len(decisions)

    def tick(self):
        required = ('image',) if self.vision_only else ('pose', 'image', 'distance')
        ready = (self.running and not self.failed and self.settings is not None
                 and (self.vision_only or (self.pose is not None and self.route))
                 and all(0 <= self.now()-self.stamps.get(k, -100) < 0.6 for k in required))
        if self.real:
            # Motor driver expires stale commands; preserve the camera acquisition stamp.
            if (not ready or self.image_stamp is None or self.image_stamp == self.sent_image_stamp
                    or not 0 <= self.now()-self.image_stamp < .35):
                return
            stamp = self.image_header_stamp
            self.sent_image_stamp = self.image_stamp

        car = None
        if ready:
            try:
                obs = Observation(self.pose, self.route, self.image,
                                  self.distance if self.distance is not None else -1,
                                  self.settings, self.image_stamp)
                profile = self.profile if self.real else simulation_profile(self.settings)
                car = drive_step(self.controller, obs, profile)
                self.publish_decisions()
            except Exception as exc:
                car = None
                self.failed = True
                self.get_logger().error(f'Controller stopped: {exc}; fix controller.py and restart')

        if self.real:
            msg = self.drive_command_type()
            msg.header.stamp = stamp
            msg.lane_valid = car is not None  # A zero-power result is a deliberate stop.
            if car is not None:
                msg.motor_power, msg.steering_angle_deg = car.power, car.angle
        else:
            msg = Twist()
            if car is not None:
                msg.linear.x, msg.angular.z = to_twist(car)
        self.publisher.publish(msg)
        render = getattr(self.controller, 'render_lane_debug', None)
        if (car is not None and render and self.debug_pub.get_subscription_count()
                and self.image_stamp != self.debug_stamp):
            frame = render()
            if frame is not None:
                self.debug_pub.publish(self.bridge.cv2_to_compressed_imgmsg(frame))
                self.debug_stamp = self.image_stamp


def main(args=None):
    rclpy.init(args=args)
    node = StudentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publisher.publish(node.drive_command_type() if node.real else Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
