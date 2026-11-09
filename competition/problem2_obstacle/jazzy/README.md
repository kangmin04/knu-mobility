# Gazebo 장애물 회피 · ROS 2 jazzy · 참가자

목표는 **지도에 없는 장애물을 LiDAR로 인식하며 목표점에 도달하고 1초 정지하는 것**입니다.
같은 코드로 완전 차단, 부분 차단, 복합 배치를 주행합니다. 참가자 입력은 공개 지도와
목표점, `/scan`, `/odom`, `/clock`입니다. 로봇은 제자리 회전이 가능한 차동구동 모델입니다.
위치·방향이 제공되는 경기 조건입니다. 기본 `/odom`은 Gazebo 물리 위치·방향을
오차 없는 모의 오도메트리로 제공합니다. 이 조건을 전제로 LiDAR 인식·회피·제어에 집중합니다.

## 경기 조건

- 정적 벽과 통로, 출발점·목표점은 `config/map.json`으로 제공합니다.
- 기본 코스는 5×5 격자, 칸 간격 1.8m입니다. 연속 공간에서 차체 크기를 고려해 주행합니다.
- 차체의 계획용 반경은 0.21m, 기본 안전 여유는 0.06m입니다. 격자 해상도는 0.08m입니다.
- 완전 차단 박스는 우회 연결이 있는 통로에 배치합니다.
- 부분 차단 박스는 **반드시 지나야 하는 통로**에 배치합니다. 로봇은 같은 통로 안에서 옆으로 통과해야 합니다.
- 장애물은 각 회차 중 정지해 있습니다. LiDAR 인식·지도 갱신·경로 재계산·제어는 주행 중 계속 수행합니다.
- 목표 중심에서 0.22m 이내이고 속도가 0.025m/s 미만인 상태를 1초 유지하면 미션 수행입니다.
- 회차 제한은 시뮬레이션 시간 240초입니다. 미션 수행 여부, 물리 접촉 횟수, 시간, 실제 이동거리를 기록합니다.
- 접촉은 0.5초 간격으로 집계하며 벽이나 박스에 계속 닿아 있으면 반복 집계됩니다.

지도에 없는 박스를 인식해 공간에 반영하는 코드와 로봇의 경로 추종을 작성해야 합니다.
계획 알고리즘은 A*를 사용해도 됩니다. 부분 차단 통로 전체를 막힌 연결로 삭제하면 목적지까지 갈 수 없습니다.

## 학생이 작성하는 세 파일

`src/obstacle_course/obstacle_course/student/` 아래 파일을 수정합니다.
ROS 노드 클래스와 데이터 변환·시간 검사·호출 순서는 제공합니다.
인식 함수에 주는 pose는 제공 `/odom`을 보간해 LiDAR 취득 시각에 맞춥니다.

| 파일 | TODO | 작성할 내용 |
| --- | --- | --- |
| `perception.py` | P1 | LaserScan·Odometry 구독, 비용 지도 발행자 생성 |
| | P2 | 거리값 유효성 처리, 센서 점을 지도 좌표로 변환 |
| | P3 | 장애물과 관측한 빈 공간을 계속 갱신 |
| | P4 | 정적 벽과 합치고 로봇 반경·안전 여유를 반영해 팽창 |
| | P5 | OccupancyGrid 발행 |
| `planner.py` | G1 | 비용 지도·오도메트리 구독, 경로 발행자 생성 |
| | G2 | 로봇이 통과할 수 있는 목표점 경로 계산 |
| | G3 | 주행 중 경로 유효성 확인과 재계획 |
| | G4 | Path 발행 |
| `controller.py` | C1 | 경로·오도메트리·LiDAR 구독, 명령 발행자 생성 |
| | C2 | 앞쪽 목표점 선택과 경로 추종 |
| | C3 | 커브·장애물에 따른 감속·정지·재출발 판단 |
| | C4 | 목표점 도착 후 정지 |
| | C5 | Twist 주행 요청 발행 |

처음부터 최종 미션 수행을 목표로 시도합니다. 작업을 나눌 때는 센서·토픽 확인,
인식 지도와 계획, 회피 제어, 여러 배치 반복 검증 순으로 점검할 수 있습니다.
노드 간 연결과 알고리즘을 합쳐서 검증할 시간을 4주 안에 배분하세요.

## ROS 2 연결

```mermaid
flowchart LR
    L[Gazebo LiDAR /scan] --> P[학생 인식 노드]
    O[제공 모의 오도메트리 /odom] --> P
    P -->|/obstacle/costmap| G[학생 계획 노드]
    O --> G
    G -->|/obstacle/path| C[학생 제어 노드]
    O --> C
    L --> C
    C -->|/obstacle/drive_request| S[제공 안전 노드]
    S -->|/cmd_vel| R[Gazebo 로봇]
```

| 토픽 | 메시지 | 의미 |
| --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | 로봇 중심의 360도 LiDAR, 거리 m·각도 rad |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo 물리 위치·방향으로 생성한 모의 오도메트리. 제공 변환기가 공개 출발 위치에 맞춤 |
| `/obstacle/costmap` | `nav_msgs/msg/OccupancyGrid` | 지도 좌표의 팽창된 장애물. 0 통과, 100 차단, -1 미확인 |
| `/obstacle/path` | `nav_msgs/msg/Path` | 지도 좌표 m 단위 경유점 |
| `/obstacle/drive_request` | `geometry_msgs/msg/Twist` | 학생 주행 요청. linear.x m/s, angular.z rad/s |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 제공 안전 노드가 검증한 로봇 명령 |

비용 지도와 경로의 프레임은 `map`입니다. 배열은 `[행, 열]`, 격자 좌표는 `(열, 행)`입니다.
오도메트리 변환은 공개 출발점과 동쪽 출발 자세를 이용합니다.
학생 세 노드는 허용된 `/odom`을 통해 위치·방향을 받고, `/scan`으로 장애물을 인식합니다.
운영진 접촉 토픽은 상태 확인용이며 학생 입력 계약에 포함되지 않습니다.

## 준비와 실행

이 배포본은 Ubuntu 24.04·ROS 2 jazzy·Gazebo Harmonic용입니다.
[Gazebo 공식 ROS 조합](https://gazebosim.org/docs/harmonic/ros_installation/)을 따릅니다.
ROS 설치 후 이 폴더에서 의존성을 준비합니다. 이 배포본의 배포판을 불러옵니다.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep
# rosdep을 처음 사용하는 PC에서만 sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
sudo apt install -y ros-jazzy-ros-gz
bash tools/run.sh build
bash tools/run.sh run case:=partial-left
```

기본 스켈레톤은 멈춰 있습니다. 카메라·실차 연결 없이 Gazebo에서 실행합니다.
GUI가 없으면 `gui:=false`를 추가합니다. 코드를 수정한 뒤에는 전체 실행을 재시작합니다.
실행 중 별도 터미널에서 같은 ROS와 `install/setup.bash`를 불러와 확인합니다.

```bash
ros2 topic hz /scan
ros2 topic echo /obstacle/costmap --once --field info
ros2 topic echo /obstacle/drive_request --once
ros2 node list
```

## 제공 안전 처리

센서와 주행 명령이 0.5초 이상 오래되면 정지하고, NaN·무한대 명령도 정지합니다.
최대 전진은 0.5m/s, 최대 회전은 1.8rad/s입니다. 장애물 인식과 충돌 회피 정책은 학생이 작성합니다.

## 연습 배치와 본선 입력

`clear`, `full`, `partial-left`, `partial-right`, `mixed`를 제공합니다.
`full`은 통로 전체 차단, `partial-*`는 필수 통로의 부분 차단입니다.
`mixed`는 부분 통과와 다른 통로 우회를 모두 처리해야 합니다.

```bash
bash tools/run.sh run case:=mixed
```

본선은 연습과 다른 `map.json`·`obstacle.json`을 사용합니다.
동일 제출 코드가 지도·배치 교체 후에도 동작해야 합니다.
지도 크기·칸 간격·출발·목표·연결·배열 크기를 입력에서 읽으며 연습 좌표를 하드코딩하지 않습니다.
운영자는 공식 입력을 교체하거나 `map_path`·`scenario_path`로 경로를 지정합니다.
참가자는 공식 입력을 변조할 수 없습니다. 공개 지도는 학생에게 전달하고,
비공개 `obstacle.json`의 박스 좌표는 학생 노드의 입력으로 제공하지 않습니다.
제공 JSON 형식을 따르고 목표에 도달 가능한 지도·배치로 실행합니다.

## 지도·장애물 JSON 파일

- `src/obstacle_course/config/map.json`: 벽·통로·출발·목표·칸 간격.
- `src/obstacle_course/config/obstacle.json`: 기본 지도에 대응하는 부분 차단 연습 예시.
- 같은 폴더의 `obstacle.clear.json`, `obstacle.full.json`, `obstacle.partial-left.json`,
  `obstacle.partial-right.json`, `obstacle.mixed.json`: 다섯 연습 배치 예시.

작업 폴더에서 두 입력 파일을 명시해 실행합니다.

```bash
bash tools/run.sh run \
  map_path:="$PWD/src/obstacle_course/config/map.json" \
  scenario_path:="$PWD/src/obstacle_course/config/obstacle.json" \
  case:=partial-left
```

`obstacle.json`을 읽는 실행 인자의 기존 이름은 `scenario_path`입니다.
파일 내용은 `{"obstacles": [[x, y, width, depth], ...]}`입니다.
모든 값은 m 단위이고 x·y는 박스 중심의 지도 좌표,
width·depth는 각각 지도 x축·y축 방향의 길이입니다. 회차 중 박스는 고정됩니다.
빈 배치는 `{"obstacles": []}`로 표시합니다.

지도 좌표 원점은 격자 왼쪽 아래 (0,0)이고 x는 오른쪽, y는 위쪽입니다.
칸 (i,j)의 중심은 `((i+0.5)*cell_m, (j+0.5)*cell_m)`입니다.
위 박스 좌표는 픽셀이나 칸 번호가 아닙니다.

`scenario_path`를 생략하면 기존 `case`별 자동 배치를 생성합니다.
JSON 파일을 지정하면 파일 배치가 우선하며 `case`는 결과를 구분하는 레이블입니다.
따라서 파일을 교체한 뒤에는 위 명령처럼 두 경로를 모두 지정하세요.

본선 지도와 박스는 같은 JSON 형식을 유지하고, 차체가 통과할 공간과 목표로 갈 경로가 있어야 합니다.
새 지도의 좌표·통로에 맞춰 박스 배치도 함께 작성합니다.
외부 파일을 지정하면 기존 자동 배치의 특정 통로 구조 가정을 거치지 않습니다.
학생 알고리즘은 공개 지도와 LiDAR·모의 /odom을 사용하며 박스 정답 좌표를 읽지 않습니다.
이 JSON들은 공개 연습용 예시입니다. 본선의 실제 배치 파일은 운영자가 관리합니다.

## 제공 파일

EDITING_RULES.json에 학생 수정 가능 파일을 정리했습니다. PROVIDED_FILES.sha256은 제공 코드 확인용입니다. 시뮬레이터의 미션 수행·정지 상태 확인 기능과 안전 기능은 실행에 필요한 구성으로 유지합니다.
