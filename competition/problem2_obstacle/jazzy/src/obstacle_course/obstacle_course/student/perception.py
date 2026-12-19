"""학생 구현. 공개 벽 지도와 LiDAR로 로봇이 통과 가능한 영역을 만드세요."""
import math

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

from ..nodes import PerceptionBase

# --- log-odds 점유 격자 파라미터 (P3) ---
L_HIT = 0.85        # 끝점(장애물) 관측 1회당 증가
L_MISS = -0.4       # 광선이 지나간 칸 1회당 감소
L_MISS_OCC = -0.12  # 이미 장애물로 켜진 칸은 천천히만 비운다 (박스는 회차 중 고정)
MISS_CORE = 0.3     # 광선 샘플이 칸 중심에서 해상도의 이 비율 이내일 때만 '빈 칸' 증거로 쓴다
                    # (박스 모서리를 스치는 광선이 모서리 칸을 지워 틈이 열렸다 닫혔다 하는 것 방지)
L_MIN, L_MAX = -2.0, 3.5
L_ON = 1.2          # 이 값 이상이 되면 장애물로 켬 (노이즈 1회로는 안 켜짐)
L_OFF = 0.0         # 켜진 칸은 이 값 이하로 내려가야 꺼짐 (히스테리시스)
MAX_CLEAR_RANGE = 6.0   # 이보다 먼 구간은 비우지 않음 (먼 거리 스치는 광선의 박스 침식 방지)
STATIC_GUARD_CELLS = 1  # 정적 벽에서 이 칸 수 이내의 끝점은 벽으로 보고 dynamic 에 넣지 않음


def _dilate(mask, offsets):
    """bool 배열을 (dr, dc) 오프셋 목록으로 시프트-OR 팽창한다."""
    height, width = mask.shape
    out = mask.copy()
    for dr, dc in offsets:
        if dr == 0 and dc == 0:
            continue
        dst_r = slice(max(dr, 0), height + min(dr, 0))
        src_r = slice(max(-dr, 0), height + min(-dr, 0))
        dst_c = slice(max(dc, 0), width + min(dc, 0))
        src_c = slice(max(-dc, 0), width + min(-dc, 0))
        out[dst_r, dst_c] |= mask[src_r, src_c]
    return out


def _inflate_offsets(radius_m, resolution):
    """막힌 칸 '안의 가장 가까운 점'까지 거리가 radius_m 미만인 칸만 막는 오프셋.
    (기존 4칸 원판은 칸 중심끼리 잰 거리라 실제 팽창이 0.27 m가 아니라 약 0.36 m였고,
     그 때문에 실제로 지나갈 수 있는 0.6~0.75 m 틈이 지도에서 닫혔다.)"""
    r = int(math.ceil(radius_m / resolution)) + 1
    out = []
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            gap = math.hypot(max(0.0, abs(dr) - 0.5), max(0.0, abs(dc) - 0.5)) * resolution
            if gap < radius_m - 1e-9:
                out.append((dr, dc))
    return out


class StudentNode(PerceptionBase):
    def connect_topics(self):
        # TODO P1. /scan과 /odom을 각각 self.on_scan, self.on_odom에 연결하세요.
        # 센서 구독에는 qos_profile_sensor_data를 사용하세요.
        # /obstacle/costmap 발행자(OccupancyGrid, 큐 깊이 1)를 self.publisher에 저장하세요.
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.publisher = self.create_publisher(OccupancyGrid, '/obstacle/costmap', 1)
        self._prepare()

    # ------------------------------------------------------------------ helpers
    def _prepare(self):
        """지도 크기에 맞춘 내부 배열을 처음 한 번 만든다 (지도는 geometry 에서만 읽음)."""
        if getattr(self, '_ready_shape', None) == self.geometry.static.shape:
            return
        g = self.geometry
        shape = g.static.shape
        self._ready_shape = shape
        self._logodds = np.zeros(shape, dtype=np.float32)
        self._occupied = np.zeros(shape, dtype=bool)
        static = g.static > 0
        self._static = static
        k = STATIC_GUARD_CELLS   # 정사각 커널: 벽 끝 모서리의 대각 칸까지 포함
        self._static_guard = _dilate(static, [(dr, dc) for dr in range(-k, k+1) for dc in range(-k, k+1)])
        self._inflate_offsets = _inflate_offsets(g.robot_radius + g.margin, g.resolution)
        self._body_cells = max(0, int(math.floor(g.robot_radius * 0.8 / g.resolution)))

    def _to_cells(self, xs, ys):
        g = self.geometry
        cols = np.floor((xs - g.origin[0]) / g.resolution).astype(np.int64)
        rows = np.floor((ys - g.origin[1]) / g.resolution).astype(np.int64)
        return cols, rows

    def _inside(self, cols, rows):
        g = self.geometry
        return (cols >= 0) & (cols < g.width) & (rows >= 0) & (rows < g.height)

    # --------------------------------------------------------------- main step
    def update_costmap(self, scan, pose):
        # TODO P2. NaN/Inf/유효 범위를 구분해 거리·각도를 지도의 좌표로 변환하세요.
        # pose는 스캔 취득 시각에 맞춘 공개 지도 기준 (x, y, yaw), 거리 m, 각도 rad입니다.
        # geometry.cell((x,y)), geometry.inside((column,row))를 사용할 수 있습니다.
        self._prepare()
        g = self.geometry
        px, py, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        n = ranges.size
        if n == 0 or not (math.isfinite(px) and math.isfinite(py) and math.isfinite(yaw)):
            return self._compose()
        range_min = float(scan.range_min)
        range_max = float(scan.range_max)
        if not math.isfinite(range_max) or range_max <= 0:
            range_max = MAX_CLEAR_RANGE
        angles = float(scan.angle_min) + np.arange(n) * float(scan.angle_increment) + yaw

        nan = np.isnan(ranges)
        pos_inf = np.isposinf(ranges)
        too_close = ~nan & (ranges < range_min)            # 무시 (음의 inf 포함)
        far = pos_inf | (~nan & np.isfinite(ranges) & (ranges >= range_max))
        hit = ~nan & ~too_close & ~far & np.isfinite(ranges)

        # 빈 공간 광선 길이: 장애물 광선은 끝점 직전까지, 최대거리/inf 광선은 range_max 까지
        free_len = np.zeros(n)
        free_len[hit] = ranges[hit] - g.resolution
        free_len[far] = range_max
        free_len = np.clip(free_len, 0.0, min(range_max, MAX_CLEAR_RANGE))

        hit_x = px + ranges[hit] * np.cos(angles[hit])
        hit_y = py + ranges[hit] * np.sin(angles[hit])

        # TODO P3. self.dynamic에 장애물을 반영하고, 관측한 빈 공간은 갱신하세요.
        shape = g.static.shape
        width = g.width
        # (a) ray casting: 해상도 절반 간격으로 광선 위 점을 찍어 지나간 칸을 모은다
        step = g.resolution * 0.5
        max_steps = int(math.ceil(free_len.max() / step)) if free_len.size else 0
        miss_flat = np.zeros(0, dtype=np.int64)
        if max_steps > 0:
            t = (np.arange(max_steps) + 0.5) * step                     # (S,)
            valid = t[None, :] <= free_len[:, None]                       # (N,S)
            cos_a, sin_a = np.cos(angles), np.sin(angles)
            sx = px + t[None, :] * cos_a[:, None]
            sy = py + t[None, :] * sin_a[:, None]
            sx, sy = sx[valid], sy[valid]
            cols, rows = self._to_cells(sx, sy)
            # 칸 중심 근처를 지난 샘플만 사용 (스치는 광선은 빈 칸 증거로 쓰지 않음)
            off_x = sx - (g.origin[0] + (cols + 0.5) * g.resolution)
            off_y = sy - (g.origin[1] + (rows + 0.5) * g.resolution)
            core = (np.abs(off_x) <= MISS_CORE * g.resolution) & (np.abs(off_y) <= MISS_CORE * g.resolution)
            keep = self._inside(cols, rows) & core
            miss_flat = np.unique(rows[keep] * width + cols[keep])

        # (b) 끝점: 지도 안이고 정적 벽 근처가 아닌 점만 장애물 관측으로 사용
        hit_flat = np.zeros(0, dtype=np.int64)
        if hit_x.size:
            cols, rows = self._to_cells(hit_x, hit_y)
            keep = self._inside(cols, rows)
            cols, rows = cols[keep], rows[keep]
            if cols.size:
                keep = ~self._static_guard[rows, cols]
                hit_flat = np.unique(rows[keep] * width + cols[keep])

        # 이번 스캔에서 장애물로 본 칸은 비우지 않는다
        if hit_flat.size and miss_flat.size:
            miss_flat = miss_flat[~np.isin(miss_flat, hit_flat)]

        logodds = self._logodds.reshape(-1)
        occupied_flat = self._occupied.reshape(-1)
        logodds[miss_flat] += np.where(occupied_flat[miss_flat], L_MISS_OCC, L_MISS)
        logodds[hit_flat] += L_HIT

        # 로봇 몸체가 있는 칸에는 장애물이 있을 수 없다
        if self._body_cells > 0:
            c0, r0 = self._to_cells(np.array([px]), np.array([py]))
            c0, r0 = int(c0[0]), int(r0[0])
            b = self._body_cells
            r_lo, r_hi = max(r0 - b, 0), min(r0 + b + 1, shape[0])
            c_lo, c_hi = max(c0 - b, 0), min(c0 + b + 1, shape[1])
            if r_lo < r_hi and c_lo < c_hi:
                rr, cc = np.ogrid[r_lo:r_hi, c_lo:c_hi]
                body = (rr - r0) ** 2 + (cc - c0) ** 2 <= b * b
                patch = self._logodds[r_lo:r_hi, c_lo:c_hi]
                patch[body] = np.minimum(patch[body], L_MIN)

        np.clip(self._logodds, L_MIN, L_MAX, out=self._logodds)
        # 히스테리시스: 켜짐 L_ON 이상, 꺼짐 L_OFF 이하, 그 사이는 이전 상태 유지
        self._occupied = (self._logodds >= L_ON) | (self._occupied & (self._logodds > L_OFF))
        self._occupied &= ~self._static
        self.dynamic = np.where(self._occupied, 100, 0).astype(np.uint8)
        return self._compose()

    def _compose(self):
        # TODO P4. geometry.static과 합친 뒤 robot_radius+safety_margin만큼 팽창시키세요.
        # 반경은 self.geometry.robot_radius + self.geometry.margin, 해상도는 .resolution입니다.
        # 반환 배열은 geometry.static과 같은 모양의 0(통과)/100(막힘)입니다.
        blocked = (self.geometry.static > 0) | (np.asarray(self.dynamic) > 0)
        inflated = _dilate(blocked, self._inflate_offsets)
        return np.where(inflated, 100, 0).astype(np.uint8)

    def publish_costmap(self, message):
        # TODO P5. 준비된 OccupancyGrid를 self.publisher로 발행하세요.
        self.publisher.publish(message)
