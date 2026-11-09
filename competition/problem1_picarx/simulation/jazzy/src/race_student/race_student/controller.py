"""8자 주행 참가자 스켈레톤. 한국어 TODO 여덟 곳을 구현하세요."""
import cv2

from .calibration import load_vision_config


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

    def find_lane_center(self, image, direction):
        """BEV 영상의 주행 목표점 (x, y)을 반환하고, 검출 실패 시 None을 반환합니다."""
        # TODO 1. 밝기나 색으로 차선을 고르고, 보정값을 사용해 BEV로 변환하세요.
        # direction에 맞는 경계를 추적해 차로 중앙의 전방 목표점을 선택하세요.
        # image는 보정 파일의 image_size로 조정한 BGR 영상입니다.
        # self.debug_frame에 검출한 경계와 목표점을 그리면 모니터에 표시됩니다.
        return None

    def target_on_ground(self, target_pixel):
        """BEV 목표점을 지면의 (전방 거리 m, 우측 거리 m)로 변환합니다."""
        # TODO 2. self.calibration의 image_size와 ground_view를 사용하세요.
        # 전방 거리는 양수이고, 목표가 차체 오른쪽에 있으면 우측 거리는 양수입니다.
        return None

    def steering_angle(self, target, wheelbase):
        """조향각을 도 단위로 반환합니다. 오른쪽 조향은 양수입니다."""
        # TODO 3. 지면 목표점과 실측 휠베이스(m)로 조향각을 계산하세요.
        # Pure Pursuit 등 원하는 추종 방법을 구현하세요.
        return None

    def motor_power(self, target, angle):
        # TODO 4. 곡률과 인식 상태를 고려해 전진 출력을 정하세요.
        # 출력 단위는 PiCar-X power입니다. 허용 범위는 0~100입니다.
        return 0.0

    def choose_branch(self, lap_index):
        # TODO 5. 완료한 바퀴 수를 보고 'left' 또는 'right'를 반환하세요.
        # 우회전 2바퀴·좌회전 2바퀴를 채우세요. 순서는 자유입니다.
        return None

    def returned_to_center(self, image):
        # TODO 6. 원본 BGR 영상 하단에서 빨간 출발·복귀선을 검출하세요.
        # HSV의 빨강은 Hue 양끝 두 범위를 합치며, 면적·가로 폭·위치를 확인하세요.
        # 출발 시에는 세지 말고 선을 벗어난 뒤의 재접근·통과를 한 번만 검출하세요.
        # 연속 프레임·한 프레임 누락·정지 중 재검출로 같은 통과를 중복 계수하지 마세요.
        # 선이 멀리 보이기 시작한 순간이 아니라 하단 접근·통과 기준을 보정하세요.
        # 검출·상태 전이·중복 방지와 바퀴 수 계산은 학생 구현입니다.
        return False

    def count_completed_lap(self):
        # TODO 7. 이번 중앙 복귀를 반영한 새 누적 바퀴 수를 반환하세요.
        # 아직 구현하지 않은 None 상태에서는 중앙에서 정지합니다.
        return None

    def should_stop(self, lap_count):
        # TODO 8. 목표 바퀴 수를 채웠을 때 True를 반환해 정차하세요.
        return False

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
