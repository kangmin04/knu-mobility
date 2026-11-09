# PiCar-X 본경기 참가자 스켈레톤 · 시뮬레이션 · ROS 2 jazzy

Ubuntu 24.04와 ROS 2 jazzy를 사용합니다. 압축을 푼 새 폴더에서 실행하세요.
시뮬레이션용과 실차용의 `src/race_student/race_student/controller.py`는 같습니다.
작성한 controller.py를 다른 환경의 같은 경로에 복사해 이어서 실습할 수 있습니다.

| 학생 코드 | 작성할 내용 |
| --- | --- |
| `find_lane_center()` | 영상에서 차선 검출, BEV 변환, 선택한 분기의 차로 목표점 찾기 |
| `target_on_ground()` | BEV 픽셀을 차체 기준 전방·우측 거리(m)로 변환 |
| `steering_angle()` | 목표점으로 향하는 조향각(도) 계산 |
| `motor_power()` | 전진 출력 0~100 결정 |
| `choose_branch()` | 다음 루프의 좌우 선택 |
| `returned_to_center()` | 영상으로 중앙 복귀와 중복 감지 방지 |
| `count_completed_lap()` | 완료한 바퀴 수 계산 |
| `should_stop()` | 4바퀴 후 정지 판단 |

초기 스켈레톤은 정지합니다. 주행 판단에는 카메라 영상과 보정 설정을 사용합니다.
`figure_eight.json`의 카메라·BEV·지면 거리 설정을 각 환경에 맞춰 보정합니다.
조향과 전진은 `car.set_dir_servo_angle(angle)`, `car.forward(power)`, `car.stop()`을 사용합니다.

## 설치와 빌드

운영체제에 맞는 [공식 ROS 설치 안내](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)로
ROS 2를 설치한 뒤 다음 명령을 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep
# rosdep을 처음 쓰는 PC에서 한 번 실행
# sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
sudo apt install -y ros-jazzy-ros-gz
bash tools/run.sh build
```

다른 ROS 배포판의 build/install/log 폴더는 가져오지 말고 이 ZIP을 새 폴더에 풉니다.
Humble용 실행기는 Humble을, Jazzy용 실행기는 Jazzy를 불러옵니다.

## Gazebo 시뮬레이션 실행

```bash
# Gazebo Harmonic
bash tools/run.sh gazebo
# Gazebo GUI 없이 브라우저 모니터로 확인
bash tools/run.sh gazebo gui:=false
```

브라우저에서 http://localhost:8090 을 열어 코스·카메라·검출 결과를 봅니다.
`self.debug_frame`에 검출 결과를 그리면 모니터에 표시됩니다.
시뮬레이터, 코스, 합성 카메라와 자동 채점기는 제공됩니다.
내부 차량 위치는 물리·영상 생성·채점에 사용하고 본경기 주행 노드에는 전달하지 않습니다.
실행 중 다른 터미널에서 같은 ROS와 `install/setup.bash`를 불러와 다음 토픽을 확인합니다.

```bash
ros2 topic hz /race/camera/image_raw
ros2 topic echo /race/cmd_vel --once
```

ROS/Gazebo 조합은 [Gazebo 공식 설치 안내](https://gazebosim.org/docs/harmonic/ros_installation/)를 따릅니다.
이 배포본은 Harmonic 실행 명령, 메시지 형식, 시스템 플러그인과 GUI 설정을 사용합니다.


## 통합 규정판의 속도 상한

PiCar-X 전진 출력은 0~100, 조향은 ±25도입니다. 시뮬레이션은 v=0.005×power로 변환하여 최대 0.5m/s입니다. 이 선형 변환은 시뮬레이션의 명령 모델이며 실차 PWM-속도 실측 보정식이 아닙니다. 실차 출력 100이 항상 정확히 0.5m/s라는 뜻은 아닙니다.
운영 기준 속도는 AMD PiCar-X 사례의 50cm/s를 참고했습니다. https://gpuopen.com/learn/sim-to-real-in-amd-schola/
이전 0~15 출력 제한과 시뮬레이션 0.25m/s 엔진 상한은 이 규정판에서 교체했습니다.
최대 출력 허용은 최대 출력으로 출발하라는 뜻이 아닙니다. 학생 기본값은 정지이고 실차는 hardware=false·DISARMED로 시작합니다.


## 수행 미션

카메라로 빨간 출발선 통과를 인식하며 우회전2바퀴·좌회전2바퀴, 총4바퀴를 주행합니다. 순서는 자유입니다. 차량 위치·방향·GPS·/odom을 주행 판단에 사용하지 않습니다.
처음 출발은0바퀴이며 선을 벗어나 루프를 주행한 뒤 돌아와 통과하면1바퀴입니다. 연속 프레임 중복 계수를 막아야 합니다. returned_to_center()와 count_completed_lap()의 검출·상태 전이·계수는 학생 TODO입니다. 실차 코스에도 중앙 직선 구간의 같은 위치에 빨간 가로선을 설치합니다.

## 제공 파일

EDITING_RULES.json에 학생 수정 가능 파일을 정리했습니다. PROVIDED_FILES.sha256은 제공 코드 확인용입니다. 시뮬레이터의 미션 수행·정지 상태 확인 기능과 안전 기능은 실행에 필요한 구성으로 유지합니다.
