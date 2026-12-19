"""학생 구현. 인식 지도를 받아 주행 중에도 경로를 다시 계산하세요."""
import heapq
import math

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.qos import qos_profile_sensor_data

from ..nodes import PlannerBase

# 튜닝 값 (지도 크기·좌표와 무관한 값만 둔다. 지도 정보는 모두 self.geometry 에서 읽는다)
STEP_M = 0.15            # 재샘플링 간격
# 근접 페널티: 팽창 경계 바로 옆만 살짝 피하게 한다. (기존 0.50 m·3.0배는 통로 한가운데만
# 고집해서 코너를 못 자르고 경로가 길어졌다.)
CLEARANCE_M = 0.24       # 팽창 경계에서 이 거리 안쪽이면 근접 페널티
PENALTY_WEIGHT = 1.2     # 팽창 경계에 붙은 칸의 추가 비용 배수
REUSE_RADIUS_M = 0.5     # 로봇이 기존 경로에서 이 거리 이내일 때만 재사용
SWITCH_GAIN_M = 0.25     # 매 주기 새로 계산한 경로가 이만큼 더 짧으면 교체 (떨림 방지 여유)
# 좁은 틈 대비 단계: 팽창 지도에서 경로가 없으면 장애물을 1칸 깎은 지도에서 다시 찾는다.
# LiDAR 끝점의 칸 양자화 때문에 실제로는 지나갈 수 있는 좁은 틈이 지도에서 닫히는 경우가 있다.
# 그때 경로를 []로 내면 로봇이 멈추고, 멈추면 지도도 안 바뀌어 영원히 갇힌다.
ERODE_TIERS = (0, 1)
TIGHT_STEP_COST = 6.0    # 깎아서 생긴 칸을 지날 때 추가 비용 (꼭 필요할 때만 쓰게)
SQRT2 = math.sqrt(2.0)


# ---------------------------------------------------------------- G2 도우미
def clearance_cells(blocked, radius):
    """막힌 칸까지의 유클리드 거리(칸 단위). radius+1 로 상한. numpy 시프트로 계산."""
    height, width = blocked.shape
    dist = np.full(blocked.shape, float(radius + 1))
    dist[blocked] = 0.0
    offsets = sorted(((dr, dc, math.hypot(dr, dc))
                      for dr in range(-radius, radius + 1)
                      for dc in range(-radius, radius + 1)
                      if 0 < math.hypot(dr, dc) <= radius), key=lambda o: o[2])
    for dr, dc, d in offsets:
        shifted = np.zeros_like(blocked)
        shifted[max(dr, 0):height + min(dr, 0), max(dc, 0):width + min(dc, 0)] = \
            blocked[max(-dr, 0):height + min(-dr, 0), max(-dc, 0):width + min(-dc, 0)]
        np.minimum(dist, np.where(shifted, d, np.inf), out=dist)
    return dist


def nearest_free(free, cell):
    """(row, col) 에서 가장 가까운 자유 칸. 없으면 None."""
    rows, cols = np.nonzero(free)
    if rows.size == 0:
        return None
    k = int(np.argmin((rows - cell[0]) ** 2 + (cols - cell[1]) ** 2))
    return int(rows[k]), int(cols[k])


def astar(free, step_factor, start, goal):
    """8방향 A*. free/step_factor 는 [row, col] 배열, start/goal 은 (row, col).
    대각선은 인접한 두 직교 칸이 모두 비었을 때만 허용. 칸 목록 또는 [] 반환."""
    height, width = free.shape
    stride = width + 2                       # 가장자리를 막힌 칸으로 패딩해 경계 검사 생략
    padded = np.zeros((height + 2, stride), dtype=bool)
    padded[1:-1, 1:-1] = free
    factor = np.ones((height + 2, stride))
    factor[1:-1, 1:-1] = step_factor
    is_free = padded.ravel().tolist()
    cost_in = factor.ravel().tolist()
    s = (start[0] + 1) * stride + start[1] + 1
    g = (goal[0] + 1) * stride + goal[1] + 1
    if not (is_free[s] and is_free[g]):
        return []
    goal_r, goal_c = divmod(g, stride)
    orth = (1, -1, stride, -stride)
    diag = ((stride + 1, stride, 1), (stride - 1, stride, -1),
            (-stride + 1, -stride, 1), (-stride - 1, -stride, -1))
    best = {s: 0.0}
    parent = {s: -1}
    closed = set()
    heap = [(0.0, 0.0, s)]
    while heap:
        _, cost, here = heapq.heappop(heap)
        if here in closed:
            continue
        if here == g:
            cells = []
            while here != -1:
                r, c = divmod(here, stride)
                cells.append((r - 1, c - 1))
                here = parent[here]
            return cells[::-1]
        closed.add(here)
        moves = [(here + o, 1.0) for o in orth if is_free[here + o]]
        moves += [(here + o, SQRT2) for o, a, b in diag
                  if is_free[here + o] and is_free[here + a] and is_free[here + b]]
        for nxt, length in moves:
            if nxt in closed:
                continue
            new_cost = cost + length * cost_in[nxt]
            if new_cost < best.get(nxt, math.inf):
                best[nxt] = new_cost
                parent[nxt] = here
                r, c = divmod(nxt, stride)
                dr, dc = abs(r - goal_r), abs(c - goal_c)
                heuristic = max(dr, dc) + (SQRT2 - 1.0) * min(dr, dc)   # 옥타일 거리
                heapq.heappush(heap, (new_cost + heuristic, new_cost, nxt))
    return []


def line_cells(a, b):
    """(row, col) 두 칸 중심을 잇는 선분이 지나는 칸들 (0.2칸 간격 샘플)."""
    n = int(math.ceil(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 5)) + 1
    t = np.linspace(0.0, 1.0, n)
    rows = np.rint(a[0] + (b[0] - a[0]) * t).astype(int)
    cols = np.rint(a[1] + (b[1] - a[1]) * t).astype(int)
    return rows, cols


def simplify(cells, free, step_factor, tolerance=1.02):
    """line-of-sight 단순화. 지름길은 자유 칸만 지나고, 같은 근접 페널티 비용으로 따져
    원래 A* 구간보다 비싸지 않을 때만 쓴다 (통로 가운데·박스 먼 쪽 선호를 유지)."""
    if len(cells) <= 2:
        return list(cells)
    raw = [0.0]
    for (r0, c0), (r1, c1) in zip(cells, cells[1:]):
        raw.append(raw[-1] + math.hypot(r1 - r0, c1 - c0) * float(step_factor[r1, c1]))
    out = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = i + 1
        while j + 1 < len(cells):
            a, b = cells[i], cells[j + 1]
            rows, cols = line_cells(a, b)
            if not free[rows, cols].all():
                break
            length = math.hypot(b[0] - a[0], b[1] - a[1])
            line_cost = float(step_factor[rows[1:], cols[1:]].mean()) * length
            if line_cost > (raw[j + 1] - raw[i]) * tolerance + 1e-6:
                break
            j += 1
        out.append(cells[j])
        i = j
    return out


def resample(points, step):
    """폴리라인을 step 간격으로 다시 찍는다. 마지막 점은 입력의 마지막 점 그대로."""
    out = [points[0]]
    carry = 0.0                                  # 직전 샘플 이후 이동한 거리
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        length = math.hypot(bx - ax, by - ay)
        s = step - carry
        while s < length - 1e-9:
            out.append((ax + (bx - ax) * s / length, ay + (by - ay) * s / length))
            s += step
        carry = length - (s - step)
    end = points[-1]
    if math.hypot(out[-1][0] - end[0], out[-1][1] - end[1]) < step / 3 and len(out) > 1:
        out[-1] = end
    elif out[-1] != end:
        out.append(end)
    return [(float(x), float(y)) for x, y in out]


def path_length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def grow_free(free, cells):
    """자유 영역을 cells 칸(4방향)만큼 넓힌다 = 막힌 영역을 그만큼 깎는다."""
    out = free.copy()
    for _ in range(cells):
        grown = out.copy()
        grown[1:, :] |= out[:-1, :]
        grown[:-1, :] |= out[1:, :]
        grown[:, 1:] |= out[:, :-1]
        grown[:, :-1] |= out[:, 1:]
        out = grown
    return out


class StudentNode(PlannerBase):
    def connect_topics(self):
        # TODO G1. /obstacle/costmap -> self.on_costmap, /odom -> self.on_odom을 구독하세요.
        # 비용 지도는 큐 깊이 1, 오도메트리는 qos_profile_sensor_data를 사용하세요.
        # /obstacle/path 발행자(Path, 큐 깊이 1)를 self.publisher에 저장하세요.
        self.create_subscription(OccupancyGrid, '/obstacle/costmap', self.on_costmap, 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.publisher = self.create_publisher(Path, '/obstacle/path', 1)

    def plan(self, grid, pose, previous_path):
        # TODO G2. geometry.goal까지 경로를 계산하세요. A*를 사용해도 됩니다.
        # 팽창된 grid에서 0인 칸만 통과하세요. (column,row)와 배열 [row,column]을 구분하세요.
        # 대각선 이동 때는 벽 모서리를 가로질러 통과하지 않게 하세요.
        # TODO G3. 새 장애물로 기존 경로가 막혔는지 주행 중에도 판단하고 재계획하세요.
        # 매번 재계산하거나, 유효한 기존 경로를 재사용하는 방법 모두 가능합니다.
        # 반환값은 지도 좌표 (x,y)의 리스트입니다. 경로가 없으면 []를 반환하세요.
        self.plan_count = getattr(self, 'plan_count', 0) + 1
        free = np.asarray(grid) == 0

        # G3. 매 주기(4Hz) 새 최단 경로를 계산한다. 기존 경로가 아직 막히지 않았고 새 경로가
        # SWITCH_GAIN_M 이상 짧지 않으면 기존 경로를 유지해 경로가 떨리지 않게 한다.
        # (기존 코드는 2초에 한 번만 비교해서, 새로 보인 박스 때문에 더 짧은 길이 생겨도
        #  최대 2초 동안 먼 길을 계속 달렸다.)
        reusable = self.reusable_path(free, pose, previous_path)
        fresh_path = self.compute_path(free, pose)
        if reusable and (not fresh_path or
                         path_length(fresh_path) > path_length(reusable) - SWITCH_GAIN_M):
            return reusable
        if fresh_path:
            return fresh_path
        # 어떤 단계로도 경로가 없을 때: []를 내면 제어 노드가 멈추고, 멈추면 지도가 바뀌지 않아
        # 영원히 갇힌다. 직전 경로를 로봇 근처부터 이어서 주고(전방 LiDAR 정지는 제어에서 유지),
        # 가까이 가서 다시 관측하게 한다.
        return self.trim_previous(pose, previous_path)

    # ------------------------------------------------------------ G2
    def compute_path(self, free, pose):
        """팽창 지도에서 먼저 찾고, 없으면 장애물을 1칸 깎은 지도에서 다시 찾는다."""
        geometry = self.geometry
        resolution = geometry.resolution
        radius = int(math.ceil(CLEARANCE_M / resolution))
        for tier in ERODE_TIERS:
            tier_free = free if tier == 0 else grow_free(free, tier)
            # 근접 페널티는 그 단계 지도 기준으로 계산 → 좁은 틈에서도 틈 한가운데로 지난다
            dist = clearance_cells(~tier_free, radius)
            step_factor = 1.0 + PENALTY_WEIGHT * np.clip(1.0 - dist / (radius + 1), 0.0, 1.0) ** 2
            if tier:
                step_factor = step_factor + TIGHT_STEP_COST * (tier_free & ~free)
            points = self.search(tier_free, step_factor, pose)
            if points:
                return points
        return []

    def search(self, free, step_factor, pose):
        geometry = self.geometry
        robot_xy = (float(pose[0]), float(pose[1]))
        goal_xy = (float(geometry.goal[0]), float(geometry.goal[1]))

        def to_rc(point):
            column, row = geometry.cell(point)
            return row, column

        def usable(rc):
            return geometry.inside((rc[1], rc[0])) and free[rc]

        start_rc, goal_rc = to_rc(robot_xy), to_rc(goal_xy)
        start = start_rc if usable(start_rc) else nearest_free(free, start_rc)  # 팽창 영역 안이면 탈출
        goal = goal_rc if usable(goal_rc) else nearest_free(free, goal_rc)
        if start is None or goal is None:
            return []
        cells = astar(free, step_factor, start, goal)
        if not cells:
            return []
        cells = simplify(cells, free, step_factor)
        first = 1 if start == start_rc else 0   # 탈출 중이면 첫 자유 칸도 경유
        points = [robot_xy] + [geometry.point((c, r)) for r, c in cells[first:]]
        if goal == goal_rc and len(points) > 1:
            points[-1] = goal_xy                 # 목표 칸 중심 대신 정확한 목표점
        elif points[-1] != goal_xy:
            points.append(goal_xy)
        points = [p for k, p in enumerate(points) if k == 0 or p != points[k - 1]]
        if len(points) == 1:
            points.append(goal_xy)
        return resample(points, STEP_M)

    def trim_previous(self, pose, previous_path):
        if not previous_path or len(previous_path) < 2:
            return []
        points = np.asarray(previous_path, dtype=float)
        k = int(np.argmin(np.hypot(points[:, 0] - pose[0], points[:, 1] - pose[1])))
        rest = [(float(x), float(y)) for x, y in previous_path[k:]]
        return rest if len(rest) >= 2 else []

    # ------------------------------------------------------------ G3
    def reusable_path(self, free, pose, previous_path):
        """유효하면 로봇 근처부터 잘라낸 기존 경로, 아니면 None."""
        if not previous_path or len(previous_path) < 2:
            return None
        goal = (float(self.geometry.goal[0]), float(self.geometry.goal[1]))
        last = previous_path[-1]
        if math.hypot(last[0] - goal[0], last[1] - goal[1]) > 1e-6:
            return None
        points = np.asarray(previous_path, dtype=float)
        gaps = np.hypot(points[:, 0] - pose[0], points[:, 1] - pose[1])
        k = int(np.argmin(gaps))
        if gaps[k] > REUSE_RADIUS_M:
            return None
        goal_column, goal_row = self.geometry.cell(goal)
        goal_free = self.geometry.inside((goal_column, goal_row)) and free[goal_row, goal_column]
        slack = 0.0
        if not goal_free:                       # 목표가 팽창 영역 안: 가장 가까운 자유 칸까지는 검사 생략
            near = nearest_free(free, (goal_row, goal_column))
            if near is None:
                return None
            nx, ny = self.geometry.point((near[1], near[0]))
            slack = math.hypot(nx - goal[0], ny - goal[1]) + self.geometry.resolution
        for a, b in zip(previous_path[k:], previous_path[k + 1:]):
            n = int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.geometry.resolution / 4))) + 1
            for t in np.linspace(0.0, 1.0, n):
                x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
                if math.hypot(x - goal[0], y - goal[1]) < slack:
                    continue
                column, row = self.geometry.cell((x, y))
                if not self.geometry.inside((column, row)) or not free[row, column]:
                    return None
        return [(float(x), float(y)) for x, y in previous_path[k:]]

    def publish_path(self, message):
        # TODO G4. 준비된 Path를 self.publisher로 발행하세요.
        self.publisher.publish(message)
