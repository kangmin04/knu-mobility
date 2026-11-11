#!/usr/bin/env python3
"""
PiCar-X 첫 주행 테스트 (단계별, Enter로 진행)

실행 (Pi에서):  python3 ~/picar_tests/first_drive.py
- 처음엔 반드시 바퀴를 띄운 상태(박스 위)로 실행하세요.
- 어느 단계에서든 Ctrl+C → 모터 정지 + 조향 가운데로 복귀.

확인할 것:
  1) 조향: 양수 각도가 왼쪽/오른쪽 중 어디인지 기록
  2) 전진: 두 뒷바퀴가 모두 "앞으로" 도는지 (한쪽만 거꾸로면 방향 보정 필요)
  3) 센서: 초음파 거리 / 회색조 3개 값이 계속 바뀌는지
"""
import time
from picarx import Picarx

SPEED = 20        # -100 ~ 100. 처음엔 낮게. (라이브러리 내부에서 듀티 50% 이상부터 시작함)
RUN_SEC = 1.0     # 한 동작당 시간(초)


def step(msg):
    input(f"\n▶ {msg}  [Enter로 실행]")


def main():
    px = Picarx()   # ← 생성 순간 서보 3개가 보정값(기본 0) 위치로 움직임
    try:
        print(f"시작 거리(초음파): {px.get_distance()} cm")

        step("조향 가운데(0°)")
        px.set_dir_servo_angle(0)

        step("조향 +20° (어느 쪽으로 꺾이는지 기록)")
        px.set_dir_servo_angle(20)
        time.sleep(0.8)
        step("조향 -20°")
        px.set_dir_servo_angle(-20)
        time.sleep(0.8)
        px.set_dir_servo_angle(0)

        step(f"전진 {RUN_SEC}s (speed={SPEED})")
        px.forward(SPEED)
        time.sleep(RUN_SEC)
        px.stop()

        step(f"후진 {RUN_SEC}s")
        px.backward(SPEED)
        time.sleep(RUN_SEC)
        px.stop()

        step("왼쪽 바퀴(모터1)만 +방향 1s")
        px.set_motor_speed(1, SPEED)
        time.sleep(RUN_SEC)
        px.stop()

        step("오른쪽 바퀴(모터2)만 +방향 1s  (forward는 모터2에 -를 줌 → 거꾸로 도는 게 정상)")
        px.set_motor_speed(2, SPEED)
        time.sleep(RUN_SEC)
        px.stop()

        step("센서 5초 출력 (거리 cm / 회색조 [왼,가운데,오른])")
        t0 = time.time()
        while time.time() - t0 < 5:
            print(f"  dist={px.get_distance():7.2f} cm   gray={px.get_grayscale_data()}")
            time.sleep(0.2)

        print("\n끝. 바닥에서 돌릴 땐 SPEED를 10~20으로 두고 앞에 공간 1m 이상 확보하세요.")
    except KeyboardInterrupt:
        print("\n중단됨")
    finally:
        px.stop()
        px.set_dir_servo_angle(0)


if __name__ == "__main__":
    main()
