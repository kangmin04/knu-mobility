"""학생 구현. 공개 벽 지도와 LiDAR로 로봇이 통과 가능한 영역을 만드세요."""
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

from ..nodes import PerceptionBase


class StudentNode(PerceptionBase):
    def connect_topics(self):
        # TODO P1. /scan과 /odom을 각각 self.on_scan, self.on_odom에 연결하세요.
        # 센서 구독에는 qos_profile_sensor_data를 사용하세요.
        # /obstacle/costmap 발행자(OccupancyGrid, 큐 깊이 1)를 self.publisher에 저장하세요.
        pass

    def update_costmap(self, scan, pose):
        # TODO P2. NaN/Inf/유효 범위를 구분해 거리·각도를 지도의 좌표로 변환하세요.
        # pose는 스캔 취득 시각에 맞춘 공개 지도 기준 (x, y, yaw), 거리 m, 각도 rad입니다.
        # geometry.cell((x,y)), geometry.inside((column,row))를 사용할 수 있습니다.
        # TODO P3. self.dynamic에 장애물을 반영하고, 관측한 빈 공간은 갱신하세요.
        # TODO P4. geometry.static과 합친 뒤 robot_radius+safety_margin만큼 팽창시키세요.
        # 반경은 self.geometry.robot_radius + self.geometry.margin, 해상도는 .resolution입니다.
        # 반환 배열은 geometry.static과 같은 모양의 0(통과)/100(막힘)입니다.
        return None

    def publish_costmap(self, message):
        # TODO P5. 준비된 OccupancyGrid를 self.publisher로 발행하세요.
        pass
