"""실차 참가자용 드라이버. 아래 TODO 두 곳을 구현하세요."""
import time

from picar_lane_interfaces.msg import DriveCommand
from .driver_base import DriverBase, run_driver


class Driver(DriverBase):
    def subscribe_commands(self):
        # TODO 1. ROS 2 주행 명령 토픽을 구독하세요.
        # 메시지 형식은 DriveCommand, 토픽은 '/picar/drive_command', 큐 깊이는 1입니다.
        # 콜백에는 제공된 self.receive를 연결하세요. 콜백이 안전 검사를 수행합니다.
        # 실차 launch가 이 토픽을 '/picar/race_command'로 연결합니다.
        self.create_subscription(DriveCommand, '/picar/drive_command', self.receive_logged, 1)

    def receive_logged(self, msg):
        # 진단용 기록만 하고 안전 검사는 제공된 self.receive 에 그대로 맡긴다.
        mono, now = self.times()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        last = getattr(self, '_diag_last_rx', None)
        if last is not None and mono - last > 0.25:
            self.get_logger().warn(f'diag: command gap {mono - last:.3f}s')
        if now - stamp > 0.30:
            self.get_logger().warn(f'diag: frame age {now - stamp:.3f}s')
        self._diag_last_rx = mono
        self.receive(msg)

    def drive_car(self, power, angle):
        # TODO 2. 안전 검사를 통과한 명령을 PiCar-X에 전달하세요.
        # self.car.set_dir_servo_angle()에 angle(도)을 전달하세요.
        # self.car.forward()에 power(모터 출력)를 전달하세요.
        # 이 함수는 hardware=true이고 구동이 허용된 전진 명령일 때 호출됩니다.
        # 미완성일 때는 정지합니다. 아래 stop을 지우고 두 호출을 구현하세요.
        t0 = time.monotonic()
        self.car.set_dir_servo_angle(angle)
        self.car.forward(power)
        dt = time.monotonic() - t0
        if dt > 0.05:
            self.get_logger().warn(f'diag: slow drive_car {dt * 1000:.0f} ms')


def main(args=None):
    run_driver(Driver, args)
