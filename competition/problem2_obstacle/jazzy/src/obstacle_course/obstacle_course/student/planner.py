"""학생 구현. 인식 지도를 받아 주행 중에도 경로를 다시 계산하세요."""
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.qos import qos_profile_sensor_data

from ..nodes import PlannerBase


class StudentNode(PlannerBase):
    def connect_topics(self):
        # TODO G1. /obstacle/costmap -> self.on_costmap, /odom -> self.on_odom을 구독하세요.
        # 비용 지도는 큐 깊이 1, 오도메트리는 qos_profile_sensor_data를 사용하세요.
        # /obstacle/path 발행자(Path, 큐 깊이 1)를 self.publisher에 저장하세요.
        pass

    def plan(self, grid, pose, previous_path):
        # TODO G2. geometry.goal까지 경로를 계산하세요. A*를 사용해도 됩니다.
        # 팽창된 grid에서 0인 칸만 통과하세요. (column,row)와 배열 [row,column]을 구분하세요.
        # 대각선 이동 때는 벽 모서리를 가로질러 통과하지 않게 하세요.
        # TODO G3. 새 장애물로 기존 경로가 막혔는지 주행 중에도 판단하고 재계획하세요.
        # 매번 재계산하거나, 유효한 기존 경로를 재사용하는 방법 모두 가능합니다.
        # 반환값은 지도 좌표 (x,y)의 리스트입니다. 경로가 없으면 []를 반환하세요.
        return []

    def publish_path(self, message):
        # TODO G4. 준비된 Path를 self.publisher로 발행하세요.
        pass
