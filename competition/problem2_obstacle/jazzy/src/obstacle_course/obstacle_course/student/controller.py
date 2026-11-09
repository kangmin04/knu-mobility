"""학생 구현. 경로를 추종하고 LiDAR로 주행 중 위험을 확인하세요."""
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

from ..nodes import ControllerBase


class StudentNode(ControllerBase):
    def connect_topics(self):
        # TODO C1. /obstacle/path -> self.on_path, /odom -> self.on_odom,
        # /scan -> self.on_scan을 구독하고 센서에는 qos_profile_sensor_data를 사용하세요.
        # /obstacle/drive_request 발행자(Twist, 큐 깊이 1)를 self.publisher에 저장하세요.
        pass

    def drive(self, path, pose, scan):
        # TODO C2. 현재 위치에서 앞쪽 경로 목표점을 골라 회전·전진 속도를 구하세요.
        # TODO C3. 커브·장애물 거리와 제동 여유를 고려해 감속·정지·재출발을 결정하세요.
        # 통로 옆 박스를 피할 때에는 칸 중앙 밖의 경로도 추종해야 합니다.
        # TODO C4. geometry.goal에 도달하면 정지하세요.
        # 반환값은 (전진 m/s, 회전 rad/s)입니다. None 또는 (0,0)은 정지입니다.
        return None

    def publish_request(self, message):
        # TODO C5. self.publisher로 명령을 발행하세요.
        # 제공 안전 노드가 신선도·유한값·출력 한도를 확인한 뒤 /cmd_vel로 전달합니다.
        pass
