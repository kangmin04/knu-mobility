import math

import cv2
import numpy as np

from .calibration import load_vision_config


# ---------------------------------------------------------------------------
# 튜닝 상수 (시뮬레이션 기준값. 실차에서는 이 값과 figure_eight.json을 다시 맞춘다)
# ---------------------------------------------------------------------------
# 경계 추적 (sliding window)
N_WINDOWS = 12            # BEV 세로를 몇 칸으로 나눠 아래에서 위로 추적할지
WINDOW_MARGIN_PX = 36     # 각 창의 좌우 반폭(px). 너무 크면 다른 선에 붙고, 작으면 곡선을 놓침
WINDOW_MIN_PIX = 12       # 창 안에 검은 픽셀이 이만큼 있어야 '경계가 있다'고 인정
TRACK_MAX_FORWARD_M = 0.5 # 이 거리보다 먼 곳은 추적하지 않음 (먼 곳의 다른 선에 붙는 것 방지)
BASE_SEARCH_RATIO = 0.25  # 시작점 히스토그램에 쓸 BEV 하단 비율 (가까운 곳이 가장 정확)
BASE_SMOOTH_PX = 15       # 시작점 히스토그램을 이 폭(px)으로 합쳐서 본다
MAX_LOST_FRAMES = 5       # 검출 실패 시 직전 목표점을 몇 프레임까지 재사용할지

# 속도
POWER_STRAIGHT = 60.0     # 직선 출력 (시뮬레이션 0.005 m/s/power -> 0.30 m/s)
POWER_MIN = 35.0          # 급커브 최소 출력
POWER_PER_DEG = 1.5       # 조향 1도당 줄일 출력
POWER_LOST_SCALE = 0.6    # 경계를 놓쳐 직전 목표를 재사용하는 동안의 감속 비율
POWER_RAMP_UP = 6.0       # 프레임당 최대 가속량 (갑작스런 출발·가속으로 차선 이탈 방지)

# 빨간 출발·복귀선
RED_BAND_TOP_RATIO = 0.72   # 원본 영상에서 이 비율 아래(하단)만 본다 (= 차 바로 앞 약 10cm 이내)
RED_MIN_AREA_RATIO = 0.04   # 하단 띠 면적 대비 빨간 픽셀 비율 하한
RED_MIN_WIDTH_RATIO = 0.40  # 빨간 덩어리 가로 폭이 영상 폭의 이 비율 이상이어야 '가로선'
RED_SEEN_FRAMES = 2         # 연속 몇 프레임 보여야 '접근'으로 인정 (노이즈 한 프레임 무시)
RED_GONE_FRAMES = 3         # 연속 몇 프레임 안 보여야 '지나갔다'로 인정 (한 프레임 누락 허용)
RED_CLEAR_FRAMES = 5        # 출발 직후/계수 직후 선이 완전히 사라졌다고 볼 프레임 수
RED_PASS_DELAY_S = 0.6      # 선이 화면 아래로 사라진 뒤 차체가 실제로 선을 넘을 때까지 기다릴 시간
LAP_COOLDOWN_S = 4.0        # 한 번 계수한 뒤 이 시간 안에는 다시 세지 않음 (한 바퀴는 10초 이상)
FRAME_DT_FALLBACK = 0.1     # 영상 시각(stamp)이 없을 때 프레임 하나를 몇 초로 볼지


class Controller:
    def __init__(self, vision_config=None):
        self.calibration = load_vision_config(vision_config)
        self.direction = None
        self.decisions = []
        self.completed_laps = 0
        self.return_pending = False
        self.last_image_stamp = None
        self.last_command = None
        self.debug_frame = None

        # ---- 보정값으로부터 BEV 변환 행렬을 한 번만 계산해 둔다 ----
        w, h = self.calibration['image_size']
        lane = self.calibration['lane']
        view = self.calibration['ground_view']
        self.img_w, self.img_h = int(w), int(h)
        self.black_max = lane['black_max']
        self.far_m, self.near_m = view['far_m'], view['near_m']
        self.half_width_m = view['half_width_m']
        self.lookahead_m = self.calibration.get('lookahead_m', 0.2)
        # 경계를 추적할 최대 전방 거리. 실차는 카메라가 낮아 경계가 멀리서만 보여서 json 으로 늘린다.
        self.track_max_m = self.calibration.get('track_max_forward_m', TRACK_MAX_FORWARD_M)
        self.lane_half_m = lane['lane_width_cm'] / 100.0 / 2.0  # 경계 -> 차로 중앙 거리 (0.15 m)

        # ---- 카메라 roll(광축 기준 기울어짐) 보정 ----
        # 실차 카메라가 시계 방향으로 약 4도 기울어 장착돼 수평선이 오른쪽으로 내려가 보인다.
        # 서보로는 고칠 수 없어서, resize 직후 영상을 반시계로 camera_roll_deg 만큼 돌려 바로 세운다.
        # 값이 없거나 0이면 회전하지 않는다(sim 은 그대로).
        roll = float(self.calibration.get('camera_roll_deg', 0.0))
        self.roll_matrix = None
        if abs(roll) > 1e-6:
            self.roll_matrix = cv2.getRotationMatrix2D((self.img_w / 2.0, self.img_h / 2.0), roll, 1.0)

        # 원본 영상의 사다리꼴(지면의 직사각형 영역이 원근 때문에 사다리꼴로 보임)
        #   bev_top / bev_bottom          : 사다리꼴 윗변/아랫변의 y 위치 (영상 높이 비율)
        #   bev_*_half_width              : 윗변/아랫변의 반폭 (영상 폭 비율)
        # 이 사다리꼴 네 꼭짓점이 지면의 (far, ±half_width), (near, ±half_width) 직사각형과 대응한다.
        cx = self.img_w / 2.0
        top_y, bot_y = lane['bev_top'] * self.img_h, lane['bev_bottom'] * self.img_h
        top_hw = lane['bev_top_half_width'] * self.img_w
        bot_hw = lane['bev_bottom_half_width'] * self.img_w
        src = np.float32([[cx - top_hw, top_y], [cx + top_hw, top_y],
                          [cx + bot_hw, bot_y], [cx - bot_hw, bot_y]])
        # 실차처럼 카메라가 차 중심선에서 비켜 있거나 기울어 대칭 사다리꼴로 표현이 안 되면,
        # 바닥 직사각형 (far,-hw) (far,+hw) (near,+hw) (near,-hw) 이 원본에 찍힌 4점을 직접 준다.
        # 값은 영상 폭/높이 비율이며, 영상 밖(음수, 1 초과)이어도 된다.
        if 'bev_src_points' in lane:
            src = np.float32([[x * self.img_w, y * self.img_h] for x, y in lane['bev_src_points']])
        # BEV 출력 영상의 네 모서리. (W, H)를 끝점으로 써서 x=W/2가 정확히 차체 중심선이 되게 한다.
        dst = np.float32([[0, 0], [self.img_w, 0],
                          [self.img_w, self.img_h], [0, self.img_h]])
        self.src_quad = src
        self.bev_matrix = cv2.getPerspectiveTransform(src, dst)
        # 지면 평면 -> 영상은 호모그래피이므로, 이렇게 펼친 BEV는 가로·세로 모두 거리에 '선형'이다.
        # (단, 가로/세로 px당 m 비율은 서로 다름 -> 기울기·법선 계산은 반드시 m 단위로 한다)

        # ---- 차선 추적 상태 ----
        self._tracked_direction = None  # 마지막으로 추적한 방향 (바뀌면 이전 시작점 기억을 버린다)
        self._prev_base_x = None        # 직전 프레임에서 찾은 경계의 BEV 하단 x (시작점 탐색 힌트)
        self._last_target_px = None     # 직전 프레임의 목표점 (검출 실패 시 잠시 재사용)
        self._lost_frames = 0           # 연속 검출 실패 프레임 수
        self._last_power = 0.0          # 가속 제한용 직전 출력

        # ---- 빨간선 상태 머신 ----
        # 'leaving' : 출발선 위/근처. 선이 RED_CLEAR_FRAMES 동안 안 보여야 'armed'
        # 'armed'   : 루프 주행 중. 하단에 선이 RED_SEEN_FRAMES 연속 보이면 'over'
        # 'over'    : 선이 차 바로 앞 하단에 있음. RED_GONE_FRAMES 연속 사라지면 'passing'
        # 'passing' : 선이 카메라 시야 아래로 사라짐. RED_PASS_DELAY_S 지나면 통과 확정(True 1회) -> 'leaving'
        self._red_state = 'leaving'
        self._red_seen = 0
        self._red_gone = 0
        self._red_clear = 0
        self._passing_since = None
        self._last_lap_time = None
        self._frame_index = 0

    # =====================================================================
    # 좌표 변환 도우미
    # =====================================================================
    def _bev_to_ground(self, x, y):
        """BEV 픽셀 (x, y) -> (전방 m, 우측 m). BEV 맨 위(y=0)=far, 맨 아래(y=H)=near."""
        forward = self.far_m - (y / self.img_h) * (self.far_m - self.near_m)
        right = (x / self.img_w - 0.5) * 2.0 * self.half_width_m
        return forward, right

    def _ground_to_bev(self, forward, right):
        """(전방 m, 우측 m) -> BEV 픽셀 (x, y). _bev_to_ground의 역함수."""
        y = (self.far_m - forward) / (self.far_m - self.near_m) * self.img_h
        x = (right / (2.0 * self.half_width_m) + 0.5) * self.img_w
        return x, y

    def _now(self):
        """상태 머신용 시각(초). 영상 stamp가 있으면 그것을, 없으면 프레임 수로 근사한다."""
        if self.last_image_stamp is not None:
            return float(self.last_image_stamp)
        return self._frame_index * FRAME_DT_FALLBACK

    # =====================================================================
    # TODO 1. 차선 검출 + BEV + 목표점
    # =====================================================================
    def find_lane_center(self, image, direction):
        """BEV 영상의 주행 목표점 (x, y)을 반환하고, 검출 실패 시 None을 반환합니다."""
        W, H = self.img_w, self.img_h

        # 방향이 바뀌면(바퀴가 바뀌면) 반대쪽 경계 위치를 기억하고 있으면 안 되므로 초기화
        if direction != self._tracked_direction:
            self._tracked_direction = direction
            self._prev_base_x = None

        # --- (1) 검은 경계선 이진화 ---------------------------------------
        # 회색조(gray) 대신 B,G,R 중 '최댓값'을 쓴다.
        #   빨간 출발선(0,0,255)은 gray로 바꾸면 약 76이라 black_max(130)보다 어두워 차선으로 오인된다.
        #   max(B,G,R)은 빨강=255, 흰 바닥≈238, 검은 테이프≈18 이므로 검정만 깔끔하게 남는다.
        brightness = image.max(axis=2)
        # 원본을 먼저 BEV로 펼친 뒤 이진화. 사다리꼴 밖은 흰색(255)으로 채워 경계로 오인하지 않게 한다.
        bev = cv2.warpPerspective(brightness, self.bev_matrix, (W, H),
                                  flags=cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_CONSTANT, borderValue=255)
        mask = (bev < self.black_max).astype(np.uint8)

        # --- (2) 추적할 경계의 시작점 찾기 (BEV 하단 히스토그램) -----------
        # 'right'면 차체 오른쪽 절반, 'left'면 왼쪽 절반에서만 찾는다.
        sign = 1.0 if direction == 'right' else -1.0
        base_rows = mask[int(H * (1.0 - BASE_SEARCH_RATIO)):, :]
        hist = base_rows.sum(axis=0).astype(np.float32)
        # 커브에서는 경계가 비스듬히 지나가 한 열(column)에 걸리는 픽셀이 적다.
        # 이웃 열을 합쳐(박스 필터) '이 근처에 선이 있는가'로 판단해야 커브 진입에서 놓치지 않는다.
        hist = np.convolve(hist, np.ones(BASE_SMOOTH_PX, np.float32), mode='same')
        if direction == 'right':
            lo, hi = W // 2, W
        else:
            lo, hi = 0, W // 2
        # 이전 프레임 위치가 있으면 그 근처를, 없으면 '차로 중앙에 있을 때 경계가 보일 자리'를 우선 탐색
        default_x = self._ground_to_bev(0.0, sign * self.lane_half_m)[0]
        expect_x = self._prev_base_x if self._prev_base_x is not None else default_x
        near_lo = int(max(lo, expect_x - 2 * WINDOW_MARGIN_PX))
        near_hi = int(min(hi, expect_x + 2 * WINDOW_MARGIN_PX))
        base_x = None
        if near_hi > near_lo and hist[near_lo:near_hi].max() >= WINDOW_MIN_PIX:
            base_x = near_lo + int(np.argmax(hist[near_lo:near_hi]))
        elif hist[lo:hi].max() >= WINDOW_MIN_PIX:
            base_x = lo + int(np.argmax(hist[lo:hi]))

        # --- (3) sliding window로 경계를 아래 -> 위로 추적 ------------------
        points = []      # 각 창에서 찾은 경계 중심 (BEV x, y) - 디버그 표시용
        px_x, px_y = [], []  # 채택된 창 안의 모든 경계 픽셀 - 곡선 피팅용
        windows = []     # 디버그용 창 사각형
        if base_x is not None:
            ys, xs = np.nonzero(mask)
            win_h = H / N_WINDOWS
            x_cur = float(base_x)
            stop_y = self._ground_to_bev(self.track_max_m, 0.0)[1]
            for i in range(N_WINDOWS):
                y_hi = H - i * win_h          # 창 아래쪽 (가까운 쪽)
                y_lo = y_hi - win_h           # 창 위쪽 (먼 쪽)
                if y_hi < stop_y:
                    break                     # 너무 먼 영역은 다른 선이 섞이므로 추적 중단
                x_lo, x_hi = x_cur - WINDOW_MARGIN_PX, x_cur + WINDOW_MARGIN_PX
                windows.append((int(x_lo), int(y_lo), int(x_hi), int(y_hi)))
                inside = (ys >= y_lo) & (ys < y_hi) & (xs >= x_lo) & (xs < x_hi)
                if inside.sum() < WINDOW_MIN_PIX:
                    break                     # 경계가 끊김(시야 밖으로 나감) -> 여기까지만 사용
                px_x.append(xs[inside]); px_y.append(ys[inside])
                x_cur = float(xs[inside].mean())
                points.append((x_cur, float(ys[inside].mean())))
                # 경계가 영상 좌우 끝에 닿으면 이후 창은 반쯤 잘려 오검출 위험 -> 중단
                if x_cur < WINDOW_MARGIN_PX / 2 or x_cur > W - WINDOW_MARGIN_PX / 2:
                    break

        # --- (4) 경계 곡선을 m 단위로 맞추고, 법선 방향으로 차로 반폭만큼 이동 ---
        target_px = None
        boundary_fit = None
        # 창 중심점이 아니라 '창 안의 모든 픽셀'로 피팅한다. 급커브에서 경계가 금방 시야 밖으로
        # 나가 창이 1~2개만 남아도, 그 안의 픽셀들로 기울기까지 안정적으로 구할 수 있다.
        if points:
            f, r = self._bev_to_ground(np.concatenate(px_x).astype(np.float64),
                                       np.concatenate(px_y).astype(np.float64))
            # 전방으로 충분히 길게 보일 때만 2차(곡선), 짧으면 1차(직선)로 과적합 방지
            degree = 2 if (f.max() - f.min()) > 0.15 else 1
            coeffs = np.polyfit(f, r, degree)          # r = g(f) : 경계의 우측 거리를 전방 거리의 함수로
            boundary_fit = coeffs
            f_la = self.lookahead_m
            r_b = float(np.polyval(coeffs, f_la))       # 전방 lookahead 지점의 경계 위치
            slope = float(np.polyval(np.polyder(coeffs), f_la))  # dr/df (경계의 기울기)
            norm = math.hypot(1.0, slope)
            # 접선 (1, slope)에 수직인 단위벡터 중 '차로 안쪽'을 향하는 것:
            #   오른쪽 경계 -> 왼쪽(우측거리 감소) 방향  n = ( slope, -1)/norm
            #   왼쪽 경계   -> 오른쪽(우측거리 증가) 방향 n = (-slope,  1)/norm
            n_f, n_r = (sign * slope / norm, -sign / norm)
            # 직선(slope=0)이면 그냥 경계에서 옆으로 15cm, 곡선이면 경계에 수직으로 15cm 안쪽
            t_f = f_la + self.lane_half_m * n_f
            t_r = r_b + self.lane_half_m * n_r
            t_f = min(max(t_f, self.near_m + 0.01), self.far_m)  # BEV 범위 밖으로 나가지 않게
            tx, ty = self._ground_to_bev(t_f, t_r)
            target_px = (float(tx), float(ty))
            self._prev_base_x = points[0][0]

        # --- (5) 실패 처리: 몇 프레임은 직전 목표점 유지, 그 이상이면 None(정지) ---
        if target_px is not None:
            self._lost_frames = 0
            self._last_target_px = target_px
        elif self._last_target_px is not None and self._lost_frames < MAX_LOST_FRAMES:
            self._lost_frames += 1
            target_px = self._last_target_px
        else:
            self._lost_frames += 1

        # --- (6) 디버그 화면: [원본 + ROI | BEV + 추적결과] 를 나란히 ---------
        self._draw_lane_debug(mask, windows, points, boundary_fit, target_px, direction)
        return target_px

    def _draw_lane_debug(self, mask, windows, points, fit, target_px, direction):
        W, H = self.img_w, self.img_h
        raw = self.debug_frame if self.debug_frame is not None else np.zeros((H, W, 3), np.uint8)
        cv2.polylines(raw, [self.src_quad.astype(np.int32)], True, (255, 160, 0), 1)
        vis = cv2.cvtColor(mask * 255, cv2.COLOR_GRAY2BGR)
        for x0, y0, x1, y1 in windows:
            cv2.rectangle(vis, (x0, y0), (x1, y1), (0, 200, 0), 1)
        for x, y in points:
            cv2.circle(vis, (int(x), int(y)), 3, (255, 0, 255), -1)
        if fit is not None:                          # 맞춘 경계 곡선 (하늘색)
            fs = np.linspace(self.near_m, self.track_max_m, 20)
            pts = [self._ground_to_bev(f, float(np.polyval(fit, f))) for f in fs]
            cv2.polylines(vis, [np.int32(pts)], False, (255, 255, 0), 1)
        la_y = int(self._ground_to_bev(self.lookahead_m, 0)[1])
        cv2.line(vis, (0, la_y), (W, la_y), (80, 80, 80), 1)  # lookahead 거리 표시
        cv2.line(vis, (W // 2, H), (W // 2, H - 20), (0, 255, 255), 1)  # 차체 중심선
        if target_px is not None:
            color = (0, 0, 255) if self._lost_frames == 0 else (0, 165, 255)  # 빨강=정상, 주황=재사용
            cv2.circle(vis, (int(target_px[0]), int(target_px[1])), 6, color, 2)
        cv2.putText(vis, f'{direction} lap={self.completed_laps} lost={self._lost_frames}',
                    (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
        self.debug_frame = np.hstack([raw, vis])

    # =====================================================================
    # TODO 2. BEV 픽셀 -> 지면 좌표
    # =====================================================================
    def target_on_ground(self, target_pixel):
        """BEV 목표점을 지면의 (전방 거리 m, 우측 거리 m)로 변환합니다."""
        if target_pixel is None:
            return None
        x, y = target_pixel
        forward, right = self._bev_to_ground(x, y)
        # BEV는 near_m ~ far_m 사이만 담고 있으므로 전방 거리는 항상 양수여야 정상
        if not (math.isfinite(forward) and math.isfinite(right)) or forward <= 0:
            return None
        return forward, right

    # =====================================================================
    # TODO 3. Pure Pursuit 조향
    # =====================================================================
    def steering_angle(self, target, wheelbase):
        """조향각을 도 단위로 반환합니다. 오른쪽 조향은 양수입니다."""
        if target is None:
            return None
        forward, right = target
        # Pure Pursuit: 차(후륜축)에서 목표점까지 지나는 원호의 곡률
        #   ld^2 = forward^2 + right^2  (목표점까지 직선거리 제곱)
        #   sin(alpha) = right / ld      (차 진행방향과 목표점 사이 각)
        #   곡률 k = 2 sin(alpha) / ld = 2 * right / ld^2
        #   자전거 모델 조향각 delta = atan(wheelbase * k)
        ld_sq = forward * forward + right * right
        if ld_sq < 1e-6:
            return 0.0
        curvature = 2.0 * right / ld_sq
        angle = math.degrees(math.atan(wheelbase * curvature))
        # 오른쪽 목표(right>0) -> 양수 각 -> 오른쪽 조향. PiCar-X 서보 한계 ±25도로 제한.
        return max(-25.0, min(25.0, angle))

    # =====================================================================
    # TODO 4. 전진 출력
    # =====================================================================
    def motor_power(self, target, angle):
        # 조향이 클수록(=곡률이 클수록) 감속: 커브에서 바깥으로 밀려 차선 이탈하는 것을 막는다.
        power = POWER_STRAIGHT - POWER_PER_DEG * abs(angle)
        power = max(POWER_MIN, power)
        # 경계를 못 찾아 직전 목표를 재사용하는 중이면 더 감속 (맹목 주행 거리 최소화)
        if self._lost_frames > 0:
            power *= POWER_LOST_SCALE
        # 가속은 천천히, 감속은 즉시: 출발 직후 급가속으로 인한 흔들림 방지
        power = min(power, self._last_power + POWER_RAMP_UP)
        power = max(0.0, min(100.0, power))
        self._last_power = power
        return power

    # =====================================================================
    # TODO 5. 분기 선택
    # =====================================================================
    def choose_branch(self, lap_index):
        # 0,1바퀴째 -> 오른쪽 루프 2회, 2,3바퀴째 -> 왼쪽 루프 2회 (순서 자유, 각 2회 정확히)
        # 심판은 같은 쪽을 3번 쓰면 즉시 실패 처리하므로 반드시 2/2로 나눈다.
        return 'right' if lap_index < 2 else 'left'

    # =====================================================================
    # TODO 6. 빨간 출발·복귀선 통과 감지
    # =====================================================================
    def _red_line_visible(self, image):
        """원본 BGR 하단 띠에 '가로로 긴 빨간 덩어리'가 있는지 판단 (+디버그 표시)."""
        H, W = image.shape[:2]
        top = int(H * RED_BAND_TOP_RATIO)
        band = image[top:, :]
        hsv = cv2.cvtColor(band, cv2.COLOR_BGR2HSV)
        # OpenCV Hue는 0~179. 빨강은 0 근처와 179 근처 양 끝에 걸쳐 있으므로 두 범위를 OR 한다.
        low = cv2.inRange(hsv, (0, 100, 80), (10, 255, 255))
        high = cv2.inRange(hsv, (170, 100, 80), (179, 255, 255))
        red = cv2.bitwise_or(low, high)
        red = cv2.morphologyEx(red, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))  # 점 노이즈 제거

        visible = False
        area_ratio = red.mean() / 255.0
        if area_ratio >= RED_MIN_AREA_RATIO:
            contours, _ = cv2.findContours(red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                x, y, w, h = cv2.boundingRect(max(contours, key=cv2.contourArea))
                cx = x + w / 2.0
                # 가로 폭이 충분히 넓고(가로선), 중심이 화면 가운데 근처(내 차로 위의 선)일 때만 인정
                visible = (w >= RED_MIN_WIDTH_RATIO * W and abs(cx - W / 2.0) < W * 0.3)
                if self.debug_frame is not None:
                    cv2.rectangle(self.debug_frame, (x, top + y), (x + w, top + y + h),
                                  (0, 255, 0) if visible else (0, 128, 255), 2)
        if self.debug_frame is not None:
            cv2.line(self.debug_frame, (0, top), (W, top), (0, 0, 200), 1)
        return visible

    def returned_to_center(self, image):
        # "멀리서 보이기 시작" 이 아니라 "차 바로 앞 하단에 들어왔다가 시야 아래로 빠져나감" 을
        # 통과로 본다. 카메라는 차체보다 앞을 보므로, 사라진 뒤 RED_PASS_DELAY_S 만큼 더 기다려
        # 차체가 실제로 선을 넘은 뒤에 True를 돌려준다. (마지막 바퀴에서 선 앞에 서버리는 것 방지)
        self._frame_index += 1
        now = self._now()
        visible = self._red_line_visible(image)

        if visible:
            self._red_seen += 1
            self._red_gone = 0
            self._red_clear = 0
        else:
            self._red_seen = 0
            self._red_gone += 1
            self._red_clear += 1

        passed = False
        state = self._red_state
        if state == 'leaving':
            # 출발선 위 또는 방금 계수한 선 위. 선이 한동안 안 보여야 다음 접근을 받을 준비가 됨.
            if self._red_clear >= RED_CLEAR_FRAMES:
                state = 'armed'
        elif state == 'armed':
            cooled = self._last_lap_time is None or now - self._last_lap_time >= LAP_COOLDOWN_S
            if self._red_seen >= RED_SEEN_FRAMES and cooled:
                state = 'over'
        elif state == 'over':
            # 한 프레임 누락은 RED_GONE_FRAMES로 흡수. 연속으로 사라져야 '아래로 지나감'.
            if self._red_gone >= RED_GONE_FRAMES:
                state = 'passing'
                self._passing_since = now
        elif state == 'passing':
            if visible:
                state = 'over'                 # 다시 보이면 아직 안 지나간 것 (흔들림/후진)
            elif now - self._passing_since >= RED_PASS_DELAY_S:
                passed = True                  # 통과 확정. 여기서 딱 한 번만 True
                self._last_lap_time = now
                self._red_clear = 0
                state = 'leaving'              # 정지 중 재검출/연속 프레임으로 중복 계수 불가

        self._red_state = state
        if self.debug_frame is not None:
            cv2.putText(self.debug_frame, f'red:{state}', (5, 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        return passed

    # =====================================================================
    # TODO 7. 바퀴 수 누적
    # =====================================================================
    def count_completed_lap(self):
        # returned_to_center()가 통과 1회당 True를 딱 한 번만 내므로 여기서는 +1만 한다.
        # drive()가 이 값을 self.completed_laps에 저장하고 direction을 None으로 돌려
        # 다음 프레임에 choose_branch(새 바퀴 수)가 호출된다.
        return self.completed_laps + 1

    # =====================================================================
    # TODO 8. 정지 판단
    # =====================================================================
    def should_stop(self, lap_count):
        # lap_count = 코스 설정의 목표 바퀴 수(4). 이미 채웠으면 계속 정지.
        if not lap_count:
            return False
        return self.completed_laps >= lap_count

    def render_lane_debug(self):
        return self.debug_frame

    def drive(self, car, observation):
            settings = observation.settings or {}
            if not settings.get('lap_count'):
                return car.stop()
            if observation.image is None or self.should_stop(settings['lap_count']):
                self.last_command = None
                return car.stop()
            stamp = observation.image_stamp
            if stamp is not None and stamp == self.last_image_stamp:
                if self.last_command is None:
                    return car.stop()
                angle, power = self.last_command
                car.set_dir_servo_angle(angle)
                return car.forward(power)
            self.last_image_stamp = stamp
            self.last_command = None
            size = tuple(self.calibration['image_size'])
            frame = cv2.resize(observation.image, size)
            if self.roll_matrix is not None:
                # 회전으로 생기는 모서리는 가장자리 픽셀을 복제해 채운다(검정으로 채우면 차선으로 오인).
                frame = cv2.warpAffine(frame, self.roll_matrix, size, flags=cv2.INTER_LINEAR,
                                       borderMode=cv2.BORDER_REPLICATE)
            self.debug_frame = frame.copy()
            self.return_pending = self.return_pending or self.returned_to_center(frame)
            if self.return_pending:
                total = self.count_completed_lap()
                if total is None:
                    return car.stop()
                self.completed_laps = total
                self.return_pending = False
                self.direction = None
                if self.should_stop(settings['lap_count']):
                    return car.stop()
            if self.direction is None:
                direction = self.choose_branch(self.completed_laps)
                if direction not in ('left', 'right'):
                    return car.stop()
                self.direction = direction
                self.decisions.append(direction)
            pixel = self.find_lane_center(frame, self.direction)
            if pixel is None:
                return car.stop()
            target = self.target_on_ground(pixel)
            if target is None:
                return car.stop()
            angle = self.steering_angle(target, car.profile.wheelbase)
            if angle is None:
                return car.stop()
            power = self.motor_power(target, angle)
            car.set_dir_servo_angle(angle)
            car.forward(power)
            self.last_command = (car.angle, car.power)
