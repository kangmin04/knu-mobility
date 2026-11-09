# PiCar-X 본경기 참가자 스켈레톤 · 실차 · ROS 2 jazzy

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

bash tools/run.sh build
```

다른 ROS 배포판의 build/install/log 폴더는 가져오지 말고 이 ZIP을 새 폴더에 풉니다.
Humble용 실행기는 Humble을, Jazzy용 실행기는 Jazzy를 불러옵니다.

## 실차 실행

학생은 `controller.py`와 `src/picar_lane/picar_lane/driver_student.py`를 작성합니다.

| 실차 드라이버 TODO | 작성할 내용 |
| --- | --- |
| `subscribe_commands()` | DriveCommand 구독을 만들고 제공된 self.receive 콜백 연결 |
| `drive_car(power, angle)` | PiCar-X 조향·전진 API 호출 |

`driver_base.py`와 `command_gate.py`가 arm, 명령 유효성·출력 제한,
시간 초과 정지와 하드웨어 예외 처리를 제공합니다.
`/race_student → /picar/race_command → /picar_driver → PiCar-X`로 연결합니다.
launch가 학생의 `/picar/drive_command` 구독을 `/picar/race_command`로 remap합니다.

Raspberry Pi에는 PiCar-X 라이브러리와 카메라 장치 지원도 준비합니다.
이 배포본의 기본 CSI 카메라는 `camera_ros`를 사용합니다.
장치별 설치는 [camera_ros 공식 안내](https://github.com/christianrauch/camera_ros)를 확인하세요.

```bash
# 카메라와 학생 노드 실행, 모터 비활성
bash tools/run.sh run
# 이미 /camera/image_raw 카메라가 실행 중이면
bash tools/run.sh run camera:=false
```

운영자가 장비 보정과 학생 코드를 확인한 뒤 실측 휠베이스와 보정 파일을 지정합니다.
아래 명령의 실측값과 경로를 실제 값으로 바꿉니다.

```bash
bash tools/run.sh run hardware:=true wheelbase:=실측값 \
  vision_config:=/절대경로/실차보정.json
```

새 터미널에서 같은 ROS와 `install/setup.bash`를 불러온 뒤 활성화하거나 정지합니다.

```bash
ros2 service call /picar/arm std_srvs/srv/SetBool '{data: true}'
ros2 service call /picar/arm std_srvs/srv/SetBool '{data: false}'
```

`auto_resume_on_lane_return`는 lane_valid=False 뒤 유효 명령이 돌아왔을 때
자동 재출발할지 정하는 설정입니다. 본경기는 False, lane_grace=0으로 실행합니다.
수동 정지나 명령 시간 초과 뒤에는 최신 유효 명령을 받은 후 다시 arm합니다.
학생 드라이버는 PiCar-X 표준 API를 사용합니다. 기존 실차 백업의 별도 저속 PWM·서보
직접 보정과 구동 특성은 이 드라이버에서 실차로 확인해야 합니다.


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
