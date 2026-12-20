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
BASE_SEARCH_STEPS = (0.25, 0.5, 0.75, 1.0)  # 시작점 히스토그램에 쓸 BEV 하단 비율. 없으면 위로 넓힌다
BASE_SMOOTH_PX = 15       # 시작점 히스토그램을 이 폭(px)으로 합쳐서 본다
MAX_LOST_FRAMES = 5       # 검출 실패 시 직전 목표점을 몇 프레임까지 재사용할지
BRANCH_SPLIT_PX = 24      # 창 안 경계 픽셀의 x 폭이 이보다 넓으면 두 갈래인지 본다
BRANCH_GAP_PX = 6         # 두 갈래로 나눌 최소 빈틈(px)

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
        # 좌루프에서만 쓰는 lookahead. 실차는 왼쪽 조향이 -25도 부근에서 기계적으로 막혀 최소 회전 반경이
        # 커서, 커브를 더 멀리서 보고 일찍 꺾어야 바깥으로 밀리지 않는다. 없으면 lookahead_m.
        self.lookahead_left_m = float(self.calibration.get('lookahead_left_m', self.lookahead_m))
        # 경계를 추적할 최대 전방 거리. 실차는 카메라가 낮아 경계가 멀리서만 보여서 json 으로 늘린다.
        self.track_max_m = self.calibration.get('track_max_forward_m', TRACK_MAX_FORWARD_M)
        self.lane_half_m = lane['lane_width_cm'] / 100.0 / 2.0  # 경계 -> 차로 중앙 거리 (0.15 m)

        # ---- json으로 덮어쓰는 주행 설정 (값이 없으면 기존 상수 그대로 -> sim 동작 불변) ----
        self.power_straight = float(self.calibration.get('power_straight', POWER_STRAIGHT))
        self.power_min = float(self.calibration.get('power_min', POWER_MIN))
        # 좌루프에서만 쓰는 커브 최소 출력 / 복구 출력. 실차는 왼쪽으로 크게 꺾을 때 출력이 낮으면
        # 앞바퀴가 끌려 바깥으로 밀린다(출력 23 이하에서 -25도 포화가 급증). 없으면 공통 값.
        self.power_min_left = float(self.calibration.get('power_min_left', self.power_min))
        # 실차는 카메라가 0.5 m 앞부터 보여 목표점이 멀다. pure pursuit 각이 작게 나와 커브에서
        # 덜 꺾이므로 배율을 곱한다. 1.0 이면 원래 pure pursuit.
        self.steering_gain = float(self.calibration.get('steering_gain', 1.0))
        # 왼쪽 조향만 따로 배율 (실차는 기계적으로 왼쪽 회전이 덜 돌아 좌루프에서 바깥 선을 넘는다)
        self.steering_gain_left = float(self.calibration.get('steering_gain_left', self.steering_gain))
        # 반대쪽(바깥) 경계를 따라갈 때의 왼쪽 조향 배율. 좌루프 커브에서 바깥 선 기준으로 바뀌면
        # 조향이 천천히 커져 차가 바깥으로 밀리므로 이 모드에서만 더 빨리 꺾는다. 없으면 steering_gain_left.
        self.steering_gain_left_opp = float(self.calibration.get('steering_gain_left_opposite',
                                                                 self.steering_gain_left))
        # 경계 놓침 복구: 추적하던 경계가 '루프 쪽으로 휘면서' 시야 밖으로 나가 사라지면,
        # 정지하는 대신 그쪽으로 크게 꺾어 경계를 다시 찾는다. 0 이면 끔.
        self.recover_frames = int(self.calibration.get('lost_recover_frames', 0))
        self.recover_angle = float(self.calibration.get('lost_recover_angle_deg', 25.0))
        # 조향 명령 한계(도). 기본 25 = PiCar-X 서보 한계. 실차 조향이 왼쪽으로 덜 꺾여 늘릴 때만 바꾼다
        # (드라이버 max_angle도 같이 올려야 함: 넘으면 command_gate가 시동을 끈다).
        self.max_steer = float(self.calibration.get('max_steer_deg', 25.0))
        self.recover_power = float(self.calibration.get('lost_recover_power', 30.0))
        self.recover_power_left = float(self.calibration.get('lost_recover_power_left', self.recover_power))
        self.recover_min_slope = float(self.calibration.get('lost_recover_min_slope', 0.0))
        # 반대쪽 경계 대체: 루프 쪽 경계가 안 보일 때 루프 쪽으로 휘는 반대쪽 경계로 차로 중앙을 잡는다.
        self.opposite_fallback = bool(self.calibration.get('opposite_fallback', False))
        self.opposite_min_slope = float(self.calibration.get('opposite_min_slope', 0.3))
        # 루프 쪽 경계가 반대 방향으로 이만큼(dr/df) 넘게 휘면 다른 루프의 선으로 보고 버린다
        self.max_away_slope = float(self.calibration.get('boundary_max_away_slope', 0.5))
        # 루프 쪽 경계는 차 중심선에서 루프 쪽으로 이만큼(m) 이상 떨어져 보여야 한다
        self.min_side_m = float(self.calibration.get('boundary_min_side_m', 0.05))
        # 커브를 도는 중(최근 조향이 루프 쪽으로 turning_deg 이상)에는 더 큰 최소 거리를 쓴다.
        # 합류점에서 차 옆에 바짝 보이는 선은 따라갈 경계가 아니라 돌던 각도를 유지해야 하는 경우다.
        self.min_side_turning_m = float(self.calibration.get('boundary_min_side_turning_m', self.min_side_m))
        self.turning_deg = float(self.calibration.get('turning_deg', 10.0))
        # 방향 전환 직후(switch_follow 동안)에는 루프 쪽 경계가 차 가까이(BEV 하단 near_m + 이 값 이내)부터
        # 보여야 한다. 화면 중간에서야 시작하는 선은 분기점 V 꼭짓점이다. 평소에는 경계가 0.5 m 앞부터만
        # 보이는 경우가 많아 적용하지 않는다. 없으면 끔.
        v = self.calibration.get('boundary_max_start_m')
        self.max_start_m = None if v is None else float(v)
        # 굵은 덩어리 제거: 매트 밖 어두운 바닥처럼 테이프보다 훨씬 넓은 검은 영역을 지운다.
        # 이 크기(px)의 정사각형이 통째로 들어가는 영역만 덩어리로 본다. 0 이면 끔(sim 동작 불변).
        k = int(self.calibration.get('blob_kernel_px', 0))
        self.blob_kernel = np.ones((k, k), np.uint8) if k > 0 else None
        # 가는 선 제거: 매트 이음새처럼 테이프보다 훨씬 가는 어두운 선을 opening으로 지운다. 0 이면 끔.
        k = int(self.calibration.get('thin_kernel_px', 0))
        self.thin_kernel = np.ones((k, k), np.uint8) if k > 0 else None
        # 꺾임(꼭짓점) 끊기: 분기·합류점에서 두 경계가 '<' 모양으로 만나면, 창이 꼭짓점을 넘어
        # 다른 선으로 넘어간다. 창 사이 x 이동 방향이 이 값(px) 이상으로 뒤집히면 거기서 추적을 끊고
        # 차에 가까운 쪽 선만 쓴다. 0 이면 끔(sim 동작 불변).
        self.cusp_px = float(self.calibration.get('cusp_break_px', 0))
        # 빨간 선 검출 영역·조건 (값이 없으면 기존 상수 -> sim 동작 불변).
        # 실차는 선이 하단 띠를 0.2~0.3초 만에 지나가고 비스듬히 걸쳐 연속 프레임을 못 채워서 넓힌다.
        cal = self.calibration
        # 경계로 인정할 최소 픽셀 수. 차가 선에 바짝 붙으면 BEV 하단에 선 끝이나 잡티만 조금 잡혀
        # 엉뚱한 쪽 목표가 나온다. 0 이면 끔(sim 동작 불변).
        self.min_track_pixels = int(cal.get('min_track_pixels', 0))
        # 복구 조향을 고정각 대신 '최근 정상 조향의 평균'으로 (루프 쪽으로 최소 recover_angle 보장).
        # 커브를 돌다 경계를 놓치면 돌던 각도 그대로 계속 돈다. 0 이면 끔(기존 고정각).
        self.recover_hold_n = int(cal.get('lost_recover_hold_frames', 0))
        # 방향 전환(바퀴 계수) 직후 이 프레임 수 동안은, 새 루프 쪽 경계가 한 번 잡히기 전까지
        # 반대쪽 경계를 직선이어도 따라간다 (중앙 직선에서 차로 중앙 유지). 0 이면 끔.
        self.switch_follow_n = int(cal.get('switch_follow_frames', 0))
        # 방향 전환 직후 경계를 놓쳤을 때 복구 조향의 최소각(도). 새 루프 입구는 곧바로 커브라 일반 복구각
        # (lost_recover_angle_deg)으로는 덜 돈다. 없으면 일반 복구각과 같다.
        self.switch_recover_angle = float(cal.get('switch_recover_angle_deg', self.recover_angle))
        # 왼쪽 루프에서 복구할 때의 최소각(도). 없으면 lost_recover_angle_deg 와 같다.
        self.recover_angle_left = float(cal.get('lost_recover_angle_left_deg', self.recover_angle))
        # 작은 조각에 막혀 추적이 끝나면 조각을 지우고 다시 찾기. 기본 끔.
        self.retry_fragment = bool(cal.get('retry_small_fragment', False))
        # 복구(곡률 유지) 직후 이 프레임 수 동안은, 반대쪽 경계로 얻은 조향이 복구 때 곡률보다 덜 꺾이면
        # 복구 곡률을 유지한다. 커브에서 바깥 선이 정면을 가로질러 보이는 순간 목표가 직진 쪽으로 튀어
        # 차가 펴졌다가 다시 꺾으며 넘어가는 것을 막는다. 루프 쪽 경계를 잡으면 즉시 해제. 0 이면 끔.
        # 이보다 크게 휜(|평균 기울기|) 경계는 쓰지 않는다 (합류점 꼭짓점 근처 선). 방향 전환 중에는 적용 안 함.
        v = cal.get('max_track_slope')
        self.max_track_slope = None if v is None else float(v)
        # 복구(곡률 유지) 직후 이 프레임 수 동안은 루프 쪽 경계의 '반대로 휨' 허용치를 낮춘다.
        # 급커브에서 선을 놓친 뒤 매트 이음새처럼 반대로 기운 흐린 선을 루프 쪽 경계로 잡아
        # 차가 곧게 펴지는 것을 막는다. 키가 없으면 끔.
        v = cal.get('post_recover_away_slope')
        self.post_recover_away_slope = None if v is None else float(v)
        self.post_recover_n = int(cal.get('post_recover_frames', 0))
        self._post_recover = 0
        self.recover_commit_n = int(cal.get('recover_commit_frames', 0))
        # 곡률 유지를 적용할 방향 ('left'/'right'). 없으면 양쪽 모두.
        self.recover_commit_dir = cal.get('recover_commit_direction')
        self._commit_left = 0
        self._commit_angle = 0.0
        # 분기/합류점(V자 꼭짓점)을 본 뒤 이 프레임 수 동안을 '교차 구간'으로 본다. 교차 구간에서는 복구 후
        # 곡률 유지를 하지 않고(직선으로 펴야 하는 곳), 복구 주행 길이도 junction_recover_frames 로 줄인다.
        self.junction_n = int(cal.get('junction_hold_frames', 0))
        self.junction_recover_n = int(cal.get('junction_recover_frames', 0))
        self._junction_left = 0
        # 방향 전환 직후 반대쪽 경계로 달릴 때 그 경계에서 떨어지는 거리(m). 0.15(차로 절반)보다 크면
        # 새 루프 쪽으로 붙어 가서 새 루프 쪽 경계가 빨리 시야에 들어온다. 없으면 opposite_lane_half_m.
        v = cal.get('switch_opposite_half_m')
        self._switch_opp_half_raw = v
        # 방향 전환 중 반대쪽 경계로 인정하는 최소 기울기(루프 쪽 +). 새 루프의 반대쪽 경계는 직선이거나
        # 새 루프 쪽으로 휜다. 이보다 반대로 크게 휜 선은 이전 루프 쪽 갈래다. 없으면 끔.
        v = cal.get('switch_opposite_min_slope')
        self.switch_opp_min_slope = None if v is None else float(v)
        # 루프 쪽 경계가 차 바로 밑(루프 쪽으로 이 값 m 미만)에 있으면, 최소 거리 조건으로 버리지 않고
        # 그 선을 루프 쪽 경계로 써서 반대쪽으로 비켜 간다 (선을 밟은 상태에서 정지/복구로 더 넘어가는 것 방지).
        v = cal.get('on_line_fallback_m')
        self.on_line_m = None if v is None else float(v)
        # 반대쪽(바깥) 경계를 따라갈 때 목표점까지의 간격(m). 실차 BEV 좌우 배율 오차로 바깥 경계 기준
        # 15 cm가 실제로는 더 멀어 차가 안쪽으로 붙는다. 값이 없으면 차로 반폭 그대로(sim 동작 불변).
        self.opp_half_m = float(cal.get('opposite_lane_half_m', self.lane_half_m))
        # 좌루프에서 루프 쪽(안쪽) 경계를 따라갈 때의 거리. 크게 하면 직선에서 바깥쪽에 붙어 달려
        # 커브에 바깥에서 들어간다(왼쪽 최소 회전 반경이 커서). 없으면 차로 절반(lane_half_m).
        self.lane_half_left_m = float(cal.get('lane_half_left_m', self.lane_half_m))
        self.switch_opp_half_m = (self.opp_half_m if self._switch_opp_half_raw is None
                                  else float(self._switch_opp_half_raw))
        # 오른쪽 루프에서 반대쪽(왼쪽=바깥) 경계로 달릴 때의 거리. opposite_lane_half_m 은 왼쪽 루프에서
        # 바깥(오른쪽) 선에 붙어 안쪽을 덜 파고들게 하려는 값이라, 오른쪽 루프에 쓰면 바깥 선을 넘는다.
        self.opp_half_right_m = float(cal.get('opposite_lane_half_right_m', self.opp_half_m))
        # 반대쪽(바깥) 경계로 쓸 선은 차 중심선보다 루프 쪽으로 이 거리(m) 이상 들어와 있으면 안 된다.
        # 루프 쪽 경계에 바짝 붙었을 때 그 선을 바깥 경계로 착각해 더 안쪽으로 꺾는 것을 막는다. 없으면 끔.
        v = cal.get('opposite_max_loopside_m')
        self.opp_max_loopside = None if v is None else float(v)
        self._switch_left = 0
        self._recent_angles = []
        self.red_band_top = float(cal.get('red_band_top_ratio', RED_BAND_TOP_RATIO))
        self.red_min_area = float(cal.get('red_min_area_ratio', RED_MIN_AREA_RATIO))
        self.red_min_width = float(cal.get('red_min_width_ratio', RED_MIN_WIDTH_RATIO))
        self.red_center = float(cal.get('red_center_ratio', 0.3))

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
        self._last_slope = None         # 직전 검출 경계의 lookahead 지점 기울기 dr/df (복구 방향 판단)
        self._recovering = False        # 이번 프레임이 복구 조향 중인지
        self._used_opposite = False     # 이번 프레임에 반대쪽 경계를 썼는지 (디버그 표시)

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
        self._cusp_hit = False

        # 방향이 바뀌면(바퀴가 바뀌면) 반대쪽 경계 위치를 기억하고 있으면 안 되므로 초기화
        if direction != self._tracked_direction:
            if self._tracked_direction is not None:
                self._switch_left = self.switch_follow_n   # 첫 방향(출발)이 아닌 '전환'일 때만
            self._tracked_direction = direction
            self._prev_base_x = None
            self._last_slope = None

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
        if self.blob_kernel is not None:
            # opening(침식 후 팽창)은 kernel보다 가는 선(테이프)은 지우고 넓은 덩어리만 남긴다.
            # 그 덩어리(+가장자리 여유)를 원래 mask에서 빼면 가는 테이프만 남는다.
            fat = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.blob_kernel)
            if fat.any():
                mask[cv2.dilate(fat, np.ones((7, 7), np.uint8)) > 0] = 0
        if self.thin_kernel is not None:
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.thin_kernel)

        # --- (2)~(4) 경계 추적 -> 목표점 -------------------------------------
        sign = 1.0 if direction == 'right' else -1.0
        track = self._track_boundary(mask, sign, self._prev_base_x)
        used_sign = sign
        min_side = self.min_side_m
        recent = getattr(self, '_recent_angles', None)
        if recent and sign * sum(recent) / len(recent) > self.turning_deg:
            min_side = self.min_side_turning_m
        rejected = None
        steep = self.max_track_slope is not None and self._switch_left == 0
        if steep and track['target'] is not None and abs(track['mean_slope']) > self.max_track_slope:
            # 합류점 꼭짓점 근처에서만 보이는 아주 크게 휜 선: 이 선 기준 목표는 직진(루프 쪽 선)이나
            # 과회전(반대쪽 선)을 만든다. 버리고 복구(직전 곡률 유지)로 넘긴다.
            track = dict(track, target=None, fit=None)
        away_thr = self.max_away_slope
        if self.post_recover_away_slope is not None and self._post_recover > 0:
            away_thr = min(away_thr, self.post_recover_away_slope)
        if (track['target'] is not None and self.opposite_fallback
                and (-sign * track['mean_slope'] > away_thr
                     or sign * track['near_r'] < min_side
                     or (self.max_start_m is not None and self._switch_left > 0
                         and track['near_f'] > self.near_m + self.max_start_m))):
            # 루프의 안쪽 경계는 (a) 직선이거나 루프 쪽으로만 휘고 (b) 차의 루프 쪽 옆에 있다.
            # 반대로 크게 휘거나 차 정면에 있는 선은 분기점 V자(두 루프의 바깥 경계가 만나는 곳)
            # 같은 다른 선이므로 루프 쪽 경계로 인정하지 않는다.
            if (self.on_line_m is not None and sign * track['near_r'] < self.on_line_m
                    and -sign * track['mean_slope'] <= self.max_away_slope
                    and track['near_f'] < self.near_m + 0.10):
                rejected = track            # 차 바로 밑의 루프 쪽 선: 복구가 끝나면 이걸로 비켜 간다
            track = dict(track, target=None, fit=None)
        if track['target'] is None and self.opposite_fallback:
            # 루프 쪽 경계가 안 보이면 반대쪽 경계를 본다. 급커브에서는 안쪽 경계가 시야(0.45 m 이후)에
            # 들어오지 않고 바깥 경계만 앞을 가로질러 보인다. 단, 그 경계가 '루프 쪽으로 휘고' 있을 때만
            # 쓴다. 분기점에서 반대 루프의 경계(반대로 휨)를 따라가 버리는 것을 막기 위해서다.
            # 화면 전체 폭에서 찾고, 선이 두 갈래(분기점 V자)면 루프 쪽 갈래를 따라간다.
            alt = self._track_boundary(mask, -sign, None, prefer=sign)
            switching = self._switch_left > 0
            if steep and alt['target'] is not None and abs(alt['mean_slope']) > self.max_track_slope:
                alt = dict(alt, target=None)     # 아주 크게 휜 반대쪽 선도 같은 이유로 버림
            if (alt['target'] is not None and self.opp_max_loopside is not None
                    and sign * alt['near_r'] > self.opp_max_loopside
                    and alt['near_f'] < self.near_m + 0.10):
                alt = dict(alt, target=None)     # 루프 쪽에 있는 선 = 바깥 경계가 아님
            if (switching and alt['target'] is not None and self.switch_opp_min_slope is not None
                    and sign * alt['mean_slope'] < self.switch_opp_min_slope):
                alt = dict(alt, target=None)     # 전환 중: 새 루프 반대쪽으로 크게 휘는 선 = 이전 루프의 경계
            if alt['target'] is not None and (switching or sign * alt['mean_slope'] > self.opposite_min_slope):
                track, used_sign = alt, -sign
            elif (rejected is None and alt['target'] is not None and self.on_line_m is not None
                    and abs(alt['near_r']) < self.on_line_m + 0.02
                    and alt['near_f'] < self.near_m + 0.10):
                rejected = alt              # 차 바로 밑의 반대쪽 선: 복구가 끝나면 이걸로 비켜 간다
        elif track['target'] is not None:
            self._switch_left = 0          # 새 루프 쪽 경계를 잡았다 -> 전환 모드 끝
        if self._switch_left > 0:
            self._switch_left -= 1
        target_px, boundary_fit = track['target'], track['fit']
        points, windows = track['points'], track['windows']
        self._used_opposite = target_px is not None and used_sign != sign
        if target_px is not None:
            if used_sign == sign:
                self._prev_base_x = points[0][0]
            self._last_slope = track['slope']

        if self._cusp_hit and self.junction_n > 0:
            self._junction_left = self.junction_n
        elif self._junction_left > 0:
            self._junction_left -= 1

        # --- (5) 실패 처리: 몇 프레임은 직전 목표점 유지, 그 이상이면 None(정지) ---
        self._recovering = False
        if target_px is not None:
            self._lost_frames = 0
            self._last_target_px = target_px
        elif self._can_recover(sign):
            # 경계가 루프 쪽(sign 방향)으로 휘다가 사라짐 -> 직전 목표(덜 꺾인 값) 재사용은 오히려
            # 차를 바깥으로 보내므로 쓰지 않고, drive()에서 그쪽으로 크게 꺾는다.
            self._lost_frames += 1
            self._recovering = True
        elif self._last_target_px is not None and self._lost_frames < MAX_LOST_FRAMES:
            self._lost_frames += 1
            target_px = self._last_target_px
        elif rejected is not None:
            # 복구 주행도 끝났는데 선이 차 바로 밑에 있다 = 선을 밟은 상태. 정지 대신 그 선에서 비켜 간다.
            self._lost_frames += 1
            target_px = rejected['target']
        else:
            self._lost_frames += 1
        if self._recovering:
            self._post_recover = self.post_recover_n
        elif self._post_recover > 0:
            self._post_recover -= 1

        # --- (6) 디버그 화면: [원본 + ROI | BEV + 추적결과] 를 나란히 ---------
        self._draw_lane_debug(mask, windows, points, boundary_fit, target_px, direction)
        return target_px

    def _track_boundary(self, mask, sign, prev_x, prefer=None):
        '''_track_once 를 부르고, 시작점이 작은 조각(min_track_pixels 미만)이라 버려졌으면
        그 조각을 지운 mask로 한 번 더 찾는다 (조각에 막혀 앞쪽의 진짜 선을 못 보는 것 방지).'''
        out = self._track_once(mask, sign, prev_x, prefer)
        if (out['target'] is None and out['windows'] and self.min_track_pixels > 0
                and self.retry_fragment):
            m2 = mask.copy()
            for x0, y0, x1, y1 in out['windows']:
                m2[max(0, y0):max(0, y1), max(0, x0):max(0, x1)] = 0
            out2 = self._track_once(m2, sign, None, prefer)
            if out2['target'] is not None:
                return out2
        return out

    def _track_once(self, mask, sign, prev_x, prefer=None):
        """sign 쪽(+1 오른쪽, -1 왼쪽) 경계를 sliding window로 추적하고 목표점을 만든다.

        prefer(+1/-1)를 주면 화면 전체 폭에서 찾고, 창 안에서 선이 두 갈래로 갈라지면
        prefer 쪽 갈래만 따라간다 (분기점 V자에서 루프 쪽 팔을 고르기 위해).
        반환: dict(points, windows, fit, target, slope, mean_slope). 못 찾으면 target=None.
        """
        W, H = self.img_w, self.img_h
        if prefer is not None:
            lo, hi = 0, W
        else:
            lo, hi = (W // 2, W) if sign > 0 else (0, W // 2)
        # 이전 프레임 위치가 있으면 그 근처를, 없으면 '차로 중앙에 있을 때 경계가 보일 자리'를 우선 탐색
        default_x = self._ground_to_bev(0.0, sign * self.lane_half_m)[0]
        expect_x = prev_x if prev_x is not None else default_x
        near_lo = int(max(lo, expect_x - 2 * WINDOW_MARGIN_PX))
        near_hi = int(min(hi, expect_x + 2 * WINDOW_MARGIN_PX))
        # --- 시작점: BEV 하단 히스토그램. 하단에 없으면 범위를 위로 넓혀 간다 ---
        # (실차는 가까운 곳의 시야가 좁아 경계가 BEV 중간부터 시작하는 경우가 많다)
        base_x = None
        for ratio in BASE_SEARCH_STEPS:
            hist = mask[int(H * (1.0 - ratio)):, :].sum(axis=0).astype(np.float32)
            # 커브에서는 경계가 비스듬히 지나가 한 열에 걸리는 픽셀이 적으므로 이웃 열을 합쳐 본다
            hist = np.convolve(hist, np.ones(BASE_SMOOTH_PX, np.float32), mode='same')
            if near_hi > near_lo and hist[near_lo:near_hi].max() >= WINDOW_MIN_PIX:
                base_x = near_lo + int(np.argmax(hist[near_lo:near_hi]))
            elif hist[lo:hi].max() >= WINDOW_MIN_PIX:
                base_x = lo + int(np.argmax(hist[lo:hi]))
            if base_x is not None:
                break

        # --- sliding window로 경계를 아래 -> 위로 추적 ---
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
                    if points:
                        break                 # 경계가 끊김(시야 밖으로 나감) -> 여기까지만 사용
                    continue                  # 아직 경계 시작 전 (하단이 시야 밖) -> 위로 계속
                wx, wy = xs[inside], ys[inside]
                if prefer is not None and wx.max() - wx.min() > BRANCH_SPLIT_PX:
                    # 창 안에 선이 두 갈래 -> x 정렬 후 가장 큰 빈틈에서 나눠 prefer 쪽만 남긴다
                    ux = np.unique(wx)
                    gaps = np.diff(ux)
                    if gaps.size and gaps.max() >= BRANCH_GAP_PX:
                        cut = ux[int(np.argmax(gaps))]
                        keep = (wx <= cut) if prefer < 0 else (wx > cut)
                        if keep.sum() >= WINDOW_MIN_PIX:
                            wx, wy = wx[keep], wy[keep]
                new_x = float(wx.mean())
                if self.cusp_px > 0 and len(points) >= 2:
                    dx_prev = points[-1][0] - points[-2][0]
                    dx_new = new_x - points[-1][0]
                    if (dx_prev * dx_new < 0 and abs(dx_prev) >= self.cusp_px
                            and abs(dx_new) >= self.cusp_px):
                        self._cusp_hit = True  # 분기/합류점 V자 표시 (복구 곡률 유지 해제에 씀)
                        break                 # 꼭짓점을 넘어 다른 선으로 꺾임 -> 여기까지만 사용
                px_x.append(wx); px_y.append(wy)
                x_cur = new_x
                points.append((x_cur, float(wy.mean())))
                # 경계가 영상 좌우 끝에 닿으면 이후 창은 반쯤 잘려 오검출 위험 -> 중단
                if x_cur < WINDOW_MARGIN_PX / 2 or x_cur > W - WINDOW_MARGIN_PX / 2:
                    break

        # --- 경계 곡선을 m 단위로 맞추고, 법선 방향으로 차로 반폭만큼 이동 ---
        out = dict(points=points, windows=windows, fit=None, target=None, slope=None, mean_slope=0.0,
                   near_r=0.0, near_f=0.0)
        if not points or sum(len(v) for v in px_x) < self.min_track_pixels:
            return out
        # 창 중심점이 아니라 '창 안의 모든 픽셀'로 피팅한다 (창이 1~2개만 남아도 기울기가 안정적)
        f, r = self._bev_to_ground(np.concatenate(px_x).astype(np.float64),
                                   np.concatenate(px_y).astype(np.float64))
        # 전방으로 충분히 길게 보일 때만 2차(곡선), 짧으면 1차(직선)로 과적합 방지
        degree = 2 if (f.max() - f.min()) > 0.15 else 1
        coeffs = np.polyfit(f, r, degree)          # r = g(f) : 경계의 우측 거리를 전방 거리의 함수로
        # lookahead가 실제로 보인 범위보다 멀면 보인 가장 먼 곳을 쓴다 (2차식 외삽은 커브에서 크게 틀린다)
        la = self.lookahead_left_m if self._tracked_direction == 'left' else self.lookahead_m
        f_la = min(la, float(f.max()))
        r_b = float(np.polyval(coeffs, f_la))       # 전방 lookahead 지점의 경계 위치
        slope = float(np.polyval(np.polyder(coeffs), f_la))  # dr/df (경계의 기울기)
        norm = math.hypot(1.0, slope)
        # 접선 (1, slope)에 수직인 단위벡터 중 '차로 안쪽'을 향하는 것:
        #   오른쪽 경계 -> 왼쪽(우측거리 감소) 방향  n = ( slope, -1)/norm
        #   왼쪽 경계   -> 오른쪽(우측거리 증가) 방향 n = (-slope,  1)/norm
        n_f, n_r = (sign * slope / norm, -sign / norm)
        # 직선(slope=0)이면 그냥 경계에서 옆으로 15cm, 곡선이면 경계에 수직으로 15cm 안쪽
        half = ((self.switch_opp_half_m if self._switch_left > 0
                 else (self.opp_half_right_m if prefer > 0 else self.opp_half_m))
                if prefer is not None
                else (self.lane_half_left_m if sign < 0 else self.lane_half_m))  # prefer 있음 = 반대쪽 경계 추적
        t_f = f_la + half * n_f
        t_r = r_b + half * n_r
        t_f = min(max(t_f, self.near_m + 0.01), self.far_m)  # BEV 범위 밖으로 나가지 않게
        tx, ty = self._ground_to_bev(t_f, t_r)
        span = float(f.max() - f.min())
        mean_slope = (float(np.polyval(coeffs, f.max()) - np.polyval(coeffs, f.min())) / span
                      if span > 0.03 else slope)
        near_r = float(np.polyval(coeffs, f.min()))   # 보인 가장 가까운 지점의 좌우 위치
        out.update(fit=coeffs, target=(float(tx), float(ty)), slope=slope, mean_slope=mean_slope,
                   near_r=near_r, near_f=float(f.min()))
        return out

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
        cv2.putText(vis, f'{direction} lap={self.completed_laps} lost={self._lost_frames}'
                         + (' RECOVER' if self._recovering else '')
                         + (' OPP' if self._used_opposite else ''),
                    (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
        self.debug_frame = np.hstack([raw, vis])

    def _can_recover(self, sign):
        """복구 조향을 할지: 켜져 있고, 직전 경계가 루프 쪽으로 휘어 있었고, 아직 허용 프레임 이내."""
        return (self.recover_frames > 0 and self._last_slope is not None
                and sign * self._last_slope > self.recover_min_slope
                and self._lost_frames < (self.junction_recover_n if self._junction_left > 0
                                         and self.junction_recover_n > 0 else self.recover_frames))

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
        if angle < 0:
            angle *= self.steering_gain_left_opp if getattr(self, '_used_opposite', False) else self.steering_gain_left
        else:
            angle *= self.steering_gain
        # 오른쪽 목표(right>0) -> 양수 각 -> 오른쪽 조향. PiCar-X 서보 한계 ±25도로 제한.
        return max(-self.max_steer, min(self.max_steer, angle))

    # =====================================================================
    # TODO 4. 전진 출력
    # =====================================================================
    def motor_power(self, target, angle):
        # 조향이 클수록(=곡률이 클수록) 감속: 커브에서 바깥으로 밀려 차선 이탈하는 것을 막는다.
        power = self.power_straight - POWER_PER_DEG * abs(angle)
        power = max(self.power_min_left if self.direction == 'left' else self.power_min, power)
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
        # 0,1바퀴째 -> 왼쪽 루프 2회, 2,3바퀴째 -> 오른쪽 루프 2회 (순서 자유, 각 2회 정확히)
        # 심판은 같은 쪽을 3번 쓰면 즉시 실패 처리하므로 반드시 2/2로 나눈다.
        return 'left' if lap_index < 2 else 'right'

    # =====================================================================
    # TODO 6. 빨간 출발·복귀선 통과 감지
    # =====================================================================
    def _red_line_visible(self, image):
        """원본 BGR 하단 띠에 '가로로 긴 빨간 덩어리'가 있는지 판단 (+디버그 표시)."""
        H, W = image.shape[:2]
        top = int(H * self.red_band_top)
        band = image[top:, :]
        hsv = cv2.cvtColor(band, cv2.COLOR_BGR2HSV)
        # OpenCV Hue는 0~179. 빨강은 0 근처와 179 근처 양 끝에 걸쳐 있으므로 두 범위를 OR 한다.
        low = cv2.inRange(hsv, (0, 100, 80), (10, 255, 255))
        high = cv2.inRange(hsv, (170, 100, 80), (179, 255, 255))
        red = cv2.bitwise_or(low, high)
        red = cv2.morphologyEx(red, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))  # 점 노이즈 제거

        visible = False
        area_ratio = red.mean() / 255.0
        if area_ratio >= self.red_min_area:
            contours, _ = cv2.findContours(red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                x, y, w, h = cv2.boundingRect(max(contours, key=cv2.contourArea))
                cx = x + w / 2.0
                # 가로 폭이 충분히 넓고(가로선), 중심이 화면 가운데 근처(내 차로 위의 선)일 때만 인정
                visible = (w >= self.red_min_width * W and abs(cx - W / 2.0) < W * self.red_center)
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
                self._commit_left = 0
                if self.should_stop(settings['lap_count']):
                    return car.stop()
            if self.direction is None:
                direction = self.choose_branch(self.completed_laps)
                if direction not in ('left', 'right'):
                    return car.stop()
                self.direction = direction
                self.decisions.append(direction)
            pixel = self.find_lane_center(frame, self.direction)
            if pixel is None and self._recovering:
                sign = 1.0 if self.direction == 'right' else -1.0
                power = min(self.recover_power_left if self.direction == 'left' else self.recover_power,
                            self._last_power + POWER_RAMP_UP)
                self._last_power = power
                min_angle = (self.switch_recover_angle if self._switch_left > 0
                             else self.recover_angle_left if self.direction == 'left'
                             else self.recover_angle)
                angle = sign * min_angle
                if self.recover_hold_n > 0 and self._recent_angles:
                    held = sum(self._recent_angles) / len(self._recent_angles)
                    angle = sign * max(min_angle, min(self.max_steer, sign * held))
                if (self.recover_commit_n > 0 and sign * angle >= self.turning_deg
                        and self._junction_left == 0
                        and self.recover_commit_dir in (None, self.direction)):
                    self._commit_left = self.recover_commit_n
                    self._commit_angle = angle
                car.set_dir_servo_angle(angle)
                car.forward(power)
                self.last_command = (car.angle, car.power)
                return
            if pixel is None:
                return car.stop()
            target = self.target_on_ground(pixel)
            if target is None:
                return car.stop()
            angle = self.steering_angle(target, car.profile.wheelbase)
            if angle is None:
                return car.stop()
            if self._commit_left > 0:
                sign = 1.0 if self.direction == 'right' else -1.0
                if self._used_opposite and self._switch_left == 0 and self._junction_left == 0:
                    angle = sign * max(sign * angle, sign * self._commit_angle)
                    self._commit_left -= 1
                else:
                    self._commit_left = 0        # 루프 쪽 경계를 잡음(또는 방향 전환 중) -> 유지 해제
            power = self.motor_power(target, angle)
            if self.recover_hold_n > 0 and self._lost_frames == 0:
                self._recent_angles = (self._recent_angles + [angle])[-self.recover_hold_n:]
            car.set_dir_servo_angle(angle)
            car.forward(power)
            self.last_command = (car.angle, car.power)
