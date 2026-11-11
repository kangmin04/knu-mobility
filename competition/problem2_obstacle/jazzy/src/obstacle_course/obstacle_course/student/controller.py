"""학생 구현. 경로를 추종하고 LiDAR로 주행 중 위험을 확인하세요."""
import math

import numpy as np
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

from ..nodes import ControllerBase
from ..geometry import wrap


# 주행 한도 (안전 노드 한도 0.5 m/s, 1.8 rad/s보다 여유 있게)
V_MAX = 0.4
W_MAX = 1.5
V_MIN = 0.05            # 감속 중에도 유지하는 최소 전진 속도
ACCEL_STEP = 0.03       # 20Hz 한 번에 늘릴 수 있는 전진 속도 (≈0.6 m/s²), 감속은 즉시
# 추종
LOOKAHEAD = 0.38        # 앞쪽 목표점 거리 (호 길이, m)
DENSIFY = 0.05          # 경로를 이 간격으로 촘촘히 보간
K_HEADING = 2.2         # w = K * heading_error
ROTATE_ENTER = 0.8      # 이보다 방향 오차가 크면 제자리 회전
ROTATE_EXIT = 0.45      # 회전 모드에서 빠져나오는 오차 (히스테리시스)
W_ROTATE_MIN = 0.5      # 제자리 회전 최소 각속도
# 커브 감속
CURVE_WINDOW = 0.8      # 앞쪽 이 거리 안의 방향 변화를 본다
CURVE_MIN_SCALE = 0.45  # 90° 이상 꺾이면 V_MAX의 이 비율까지 감속
# LiDAR 전방 콘
CONE_HALF = math.radians(25.0)
STOP_DIST = 0.25        # 이 이하이면 전진 정지(회전만)
SLOW_DIST = 0.85        # 이 거리부터 선형 감속
# 목표
GOAL_STOP = 0.09        # 목표 중심 이내면 정지·도착 고정
GOAL_REARM = 0.30       # 도착 후 이 이상 밀려나면 다시 접근
GOAL_SLOW_GAIN = 0.7    # 목표 근처 v ≤ gain * 거리


def densify(path, step=DENSIFY):
    """경로를 step 간격으로 보간한 (N,2) 배열과 누적 호 길이를 돌려준다."""
    points = np.asarray(path, dtype=float).reshape(-1, 2)
    out = [points[0]]
    for a, b in zip(points[:-1], points[1:]):
        length = float(np.hypot(*(b-a)))
        count = max(1, int(math.ceil(length/step)))
        for k in range(1, count+1):
            out.append(a + (b-a)*k/count)
    dense = np.asarray(out)
    steps = np.hypot(*np.diff(dense, axis=0).T) if len(dense) > 1 else np.zeros(0)
    return dense, np.concatenate(([0.0], np.cumsum(steps)))


def front_clearance(scan, half_angle=CONE_HALF):
    """로봇 진행 방향 ±half_angle 콘 안의 최소 유효 거리. 없으면 inf."""
    ranges = np.asarray(scan.ranges, dtype=float)
    if ranges.size == 0:
        return math.inf
    angles = scan.angle_min + np.arange(ranges.size)*scan.angle_increment
    angles = np.arctan2(np.sin(angles), np.cos(angles))
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    cone = valid & (np.abs(angles) <= half_angle)
    return float(ranges[cone].min()) if np.any(cone) else math.inf


class StudentNode(ControllerBase):
    def connect_topics(self):
        # TODO C1. /obstacle/path -> self.on_path, /odom -> self.on_odom,
        # /scan -> self.on_scan을 구독하고 센서에는 qos_profile_sensor_data를 사용하세요.
        # /obstacle/drive_request 발행자(Twist, 큐 깊이 1)를 self.publisher에 저장하세요.
        self.create_subscription(Path, '/obstacle/path', self.on_path, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.publisher = self.create_publisher(Twist, '/obstacle/drive_request', 1)
        self.arrived = False        # C4 도착 고정
        self.rotating = False       # C2 제자리 회전 히스테리시스
        self.blocked = False        # C3 전방 장애물로 전진 정지 중
        self.last_v = 0.0

    def drive(self, path, pose, scan):
        x, y, yaw = pose
        goal = self.geometry.goal
        goal_dist = math.hypot(goal[0]-x, goal[1]-y)

        # TODO C4. geometry.goal에 도달하면 정지하세요.
        # 한 번 도착하면 계속 정지, 0.3m 이상 밀려났을 때만 다시 접근한다.
        if self.arrived and goal_dist < GOAL_REARM:
            return self._stop()
        self.arrived = False
        if goal_dist <= GOAL_STOP:
            self.arrived = True
            return self._stop()

        # TODO C2. 현재 위치에서 앞쪽 경로 목표점을 골라 회전·전진 속도를 구하세요.
        dense, arc = densify(path)
        nearest = int(np.argmin(np.hypot(dense[:, 0]-x, dense[:, 1]-y)))
        target_index = int(np.searchsorted(arc, arc[nearest]+LOOKAHEAD))
        target_index = min(target_index, len(dense)-1)
        tx, ty = dense[target_index]
        if math.hypot(tx-x, ty-y) < 1e-6:     # 경로 끝 = 현재 위치이면 목표점으로
            tx, ty = goal
        error = wrap(math.atan2(ty-y, tx-x) - yaw)

        if self.rotating:
            self.rotating = abs(error) > ROTATE_EXIT
        else:
            self.rotating = abs(error) > ROTATE_ENTER
        if self.rotating:
            w = math.copysign(min(W_MAX, max(W_ROTATE_MIN, K_HEADING*abs(error))), error)
            self.last_v = 0.0
            return 0.0, w

        w = max(-W_MAX, min(W_MAX, K_HEADING*error))
        v = V_MAX * max(0.0, math.cos(error))**2

        # TODO C3. 커브·장애물 거리와 제동 여유를 고려해 감속·정지·재출발을 결정하세요.
        # 통로 옆 박스를 피할 때에는 칸 중앙 밖의 경로도 추종해야 합니다.
        v = min(v, V_MAX*self._curve_scale(dense, arc, nearest))
        clearance = front_clearance(scan)
        self.blocked = clearance <= STOP_DIST
        if self.blocked:
            # 전진만 막고 회전은 허용 → 새 경로가 다른 쪽을 가리키면 회전 후 콘이 비어 재출발
            self.last_v = 0.0
            return 0.0, w
        v = min(v, V_MAX*min(1.0, (clearance-STOP_DIST)/(SLOW_DIST-STOP_DIST)))
        v = min(v, GOAL_SLOW_GAIN*goal_dist)
        v = max(v, V_MIN)
        v = min(v, self.last_v + ACCEL_STEP)
        v = max(0.0, min(V_MAX, v))
        self.last_v = v
        return v, w

    def _curve_scale(self, dense, arc, nearest):
        """앞쪽 CURVE_WINDOW 안에서 경로 방향이 가장 크게 바뀐 각도로 감속 비율을 정한다."""
        end = int(np.searchsorted(arc, arc[nearest]+CURVE_WINDOW))
        segment = dense[nearest:min(end, len(dense)-1)+1]
        if len(segment) < 3:
            return 1.0
        diffs = np.diff(segment, axis=0)
        headings = np.arctan2(diffs[:, 1], diffs[:, 0])
        turn = np.abs(np.arctan2(np.sin(headings-headings[0]), np.cos(headings-headings[0]))).max()
        return 1.0 - (1.0-CURVE_MIN_SCALE)*min(1.0, turn/(math.pi/2))

    def _stop(self):
        self.last_v = 0.0
        self.rotating = False
        return 0.0, 0.0

    def publish_request(self, message):
        # TODO C5. self.publisher로 명령을 발행하세요.
        # 제공 안전 노드가 신선도·유한값·출력 한도를 확인한 뒤 /cmd_vel로 전달합니다.
        self.publisher.publish(message)
