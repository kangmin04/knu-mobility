# 실차 카메라(libcamera) 문제 기록 (2026-11-13 ~ 11-15)

> 실차 첫 실행에서 카메라가 안 나온 문제와 해결 과정. 표시는 [Pi 초기 세팅 기록](2026-11-10_Pi_초기세팅_기록.md)과 같음: ✅ 확인됨 · ⏳ 아직 확인 안 됨 · ⚠️ 가이드와 다름

## 요약

- apt로 설치한 `ros-jazzy-libcamera` 0.7.2는 Pi용 IPA 모듈의 서명이 깨진 채 배포된다. 그래서 IPA가 격리 모드로 돌고, 그 경로에서 `camera_node`가 죽는다.
- Raspberry Pi libcamera 포크와 `camera_ros`를 `~/cam_ws`에서 소스 빌드해서 해결했다 ✅
- Pi 4(RAM 1.8GiB)에서는 기본 병렬 빌드로 Pi가 멈춘다. 동시 컴파일을 2개로 제한해야 한다.
- 대회 워크스페이스는 `source ~/cam_ws/install/setup.bash`를 한 상태에서 빌드해야 소스 빌드판을 쓴다.

---

## 1. 증상

`bash tools/run.sh run hardware:=true ...`를 실행하면 드라이버는 뜨는데(`hardware=True DISARMED`) 카메라 노드가 죽는다.

```
FATAL Serializer control_serializer.cpp:626 A list of V4L2 controls requires a ControlInfoMap
ERROR IPAProxy raspberrypi_ipa_proxy.cpp:316 Failed to call start: -110
```

카메라가 없으면 arm도 안 된다. arm하려면 유효한 차선 프레임이 3개 연속으로 들어와야 하기 때문이다(`command_gate.py`).

참고로 arm 명령은 `ros2 service call /picar/arm std_srvs/srv/SetBool '{data: true}'`다. `SetBool`은 대소문자를 구분하고, `data:` 뒤에 공백이 필요하다.

## 2. 원인

### libcamera가 두 벌 있다

| 출처 | 버전 | 위치 | 쓰는 쪽 |
|---|---|---|---|
| Ubuntu apt | 0.2.0 | `/usr/lib/aarch64-linux-gnu/libcamera` | `/usr/bin/cam` |
| ROS apt (`ros-jazzy-libcamera`) | 0.7.2 | `/opt/ros/jazzy/lib/libcamera` | `camera_ros` |

`cam -l`은 Ubuntu판(0.2.0)을 쓰고, 이 버전에는 Pi용 IPA가 없어서 카메라를 못 찾는다. 그래서 이 결과로는 ROS 쪽 문제를 판단할 수 없다.

### 서명 검증 실패 → 격리 모드 → 크래시 ✅

`LIBCAMERA_LOG_LEVELS=IPAManager:0,IPAModule:0,IPAProxy:0`를 붙여 `camera_node`를 실행하면 순서가 보인다.

```
IPA module .../ipa_rpi_vc4.so signature is not valid
initializing raspberrypi proxy in isolation
FATAL Serializer ... A list of V4L2 controls requires a ControlInfoMap
```

`.sign` 파일은 있지만 검증에 실패한다. 서명이 틀리면 libcamera는 IPA를 별도 프로세스(격리 모드)로 돌리고, 이 경로에서 크래시가 난다.

`dpkg -V ros-jazzy-libcamera`는 아무것도 출력하지 않는다. 설치된 파일이 배포 패키지(`0.7.2-1noble.20260713.080834`)와 똑같다는 뜻이다. 패키지 자체가 이 상태라서 재설치로는 고쳐지지 않는다.

### 같은 사례

- [camera_ros #140](https://github.com/christianrauch/camera_ros/issues/140): 같은 FATAL. 관리자는 서명 문제로 격리 실행 중이라고 답했다. 기존 libcamera를 지우고 소스에서 다시 빌드해서 해결됐다.
- [camera_ros #141](https://github.com/christianrauch/camera_ros/issues/141): 같은 FATAL, #140의 중복으로 닫혔다.
- [camera_ros #149](https://github.com/christianrauch/camera_ros/issues/149): Pi 5 + 24.04 + Jazzy 소스 빌드 절차가 있다.
- [raspberrypi/libcamera #267](https://github.com/raspberrypi/libcamera/issues/267): `signature is not valid`면 격리 모드로 돈다는 관리자 설명이 있다.
- [conda-forge PR #39](https://github.com/conda-forge/libcamera-feedstock/pull/39), [OE-core 패치](https://ratatoskr.run/openembedded-core/2026/05/16249575): 패키징 과정에서 서명이 깨진 다른 배포판 사례다.

## 3. 해결 절차 (다른 Pi에 그대로 적용)

```bash
# 의존성. libgnutls28-dev 또는 libssl-dev가 없으면 서명이 안 들어간다
sudo apt install -y python3-colcon-meson meson ninja-build pkg-config \
  libyaml-dev python3-yaml python3-ply python3-jinja2 libgnutls28-dev libssl-dev openssl

# 스왑 (RAM 2GB 모델이면 필수)
sudo fallocate -l 4G /swapfile2 && sudo chmod 600 /swapfile2 && sudo mkswap /swapfile2 && sudo swapon /swapfile2
echo '/swapfile2 none swap sw 0 0' | sudo tee -a /etc/fstab

# 소스
mkdir -p ~/cam_ws/src && cd ~/cam_ws/src
git clone https://github.com/raspberrypi/libcamera.git
git clone https://github.com/christianrauch/camera_ros.git

# 빌드 (tmux 안에서 실행 권장)
cd ~/cam_ws && source /opt/ros/jazzy/setup.bash
rosdep install -y --from-paths src --ignore-src --rosdistro jazzy --skip-keys=libcamera
M="-Dpipelines=rpi/vc4 -Dipas=rpi/vc4 -Dcam=enabled -Dqcam=disabled -Dgstreamer=disabled -Dpycamera=disabled -Dlc-compliance=disabled -Dtest=false -Ddocumentation=disabled"
# (1) libcamera 설정과 컴파일은 직접 해서 동시 컴파일 수를 2로 제한한다
#     colcon build로 바로 하면 ninja가 기본 병렬로 돌아서 2GB 모델이 멈춘다
meson setup --libdir=lib --prefix=$HOME/cam_ws/install/libcamera --buildtype=release build/libcamera src/libcamera $M
ninja -C build/libcamera -j2
# (2) 설치와 camera_ros 빌드. (1)과 같은 옵션을 넘겨야 다시 컴파일하지 않는다
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --parallel-workers 1 --meson-args $M

# 대회 워크스페이스에 연결
cd ~/knu-mobility/competition/problem1_picarx/real/jazzy
source ~/cam_ws/install/setup.bash
bash tools/run.sh build
```

확인할 것:

```bash
source ~/cam_ws/install/setup.bash
LIBCAMERA_LOG_LEVELS=IPAManager:0 ros2 run camera_ros camera_node --ros-args -p width:=640 -p height:=480 -p format:=BGR888 2>&1 | grep -E "libcamera v|signature|in thread|FATAL"
```

`libcamera v0.8.0+rpt...`, `signature is valid`, `in thread`가 나오고 FATAL이 없으면 된 것이다.

⏳ 우리가 실제로 한 순서는 조금 다르다. `colcon build`로 시작했다가 Pi가 멈췄고, 재부팅한 뒤 남은 부분을 `ninja -j2`로 이어서 컴파일했다(§5). (1)의 `meson setup` 명령은 그때 colcon이 실행한 명령(`build/libcamera`의 colcon 로그)을 그대로 옮긴 것이고, 처음부터 이 순서로 돌려 보지는 않았다.

⚠️ 대회 워크스페이스를 `cam_ws`를 source하지 않은 상태에서 다시 빌드하면 apt판(0.7.2)으로 돌아간다. 실행만 할 때는 `run.sh`를 그냥 쓰면 된다.

## 4. 결정

**D1. 소스 빌드한다.** apt 재설치는 같은 패키지를 다시 받는 것이라 의미가 없다(`dpkg -V`로 확인). USB 웹캠은 실차 README의 기본 구성(CSI + `camera_ros`)과 다르다. 소스 빌드는 #140, #149에서 해결이 확인됐고 `camera_ros` README가 안내하는 방법이다. `competition/` 밖(`~/cam_ws`)에서 하니까 운영진 파일은 바뀌지 않는다. apt판은 지우지 않고 overlay로 덮었다. 포크는 0.8.0이라 apt판 0.7과 라이브러리 파일 이름이 겹치지 않는다.

**D2. camera_ros에 새 이슈는 올리지 않는다.** #140, #141과 중복이다. 새로운 정보는 "ROS apt 패키지 자체가 서명이 깨져 있다"는 것 하나다. 그런데 `ros2-gbp/libcamera-release`는 이슈 기능이 꺼져 있다. 올린다면 #140에 댓글을 달거나 ROS Discourse에 글을 쓰는 쪽이다(보류).

**D3. 동시 컴파일은 2개 이하로 한다.** 아래 1차 시도에서 Pi가 멈췄다.

## 5. 경과

| 일시 | 내용 |
|---|---|
| 11/13 11:47 | 첫 실차 실행, 카메라 FATAL |
| 11/13 12:59 | `~/cam_ws` 1차 빌드 시작(기본 병렬, 스왑 없음) |
| 11/13 13:13 | libcamera 112/227단계에서 진행 정지. 커널 `task kworker/3:2 blocked for more than 122 seconds` (`journalctl -k -b -2`). OOM kill, 저전압, 과열 기록은 없음 |
| 11/13 13:15 | 강제 재부팅 |
| 11/15 02:16 | 스왑 4GiB 추가 후 `ninja -j2`로 이어서 빌드. 사용 가능 메모리가 1GiB 아래로 거의 안 내려갔고 스왑은 쓰지 않음 |
| 11/15 02:25 | libcamera 컴파일 완료(약 9분) |
| 11/15 02:28 | `colcon build` 완료(libcamera 설치 10초, camera_ros 1분 50초) |
| 11/15 | 카메라 단독, 대회 launch(`hardware:=false`) 확인 |

빌드한 버전: libcamera 포크 `670581c2`(2026-11-12), camera_ros `9e94b5b`(0.8.1, 2026-11-06)

## 6. 확인 결과 (11/15)

| 항목 | apt판 | 소스 빌드 |
|---|---|---|
| libcamera | 0.7.2 | 0.8.0+rpt20261104+2-670581c2 |
| 서명 | not valid | valid |
| IPA 실행 | isolation | thread |
| 프레임 | 없음 | 30fps(기본), 15fps(`lane.yaml`) |
| 이미지 지연 (현재 시각 − header.stamp) | - | 약 0.04초 (`node.py` 기준 0.35초) |

`run.sh run hardware:=false wheelbase:=0.20 vision_config:=.../figure_eight.json`:

- `/camera/image_raw` 15Hz ✅
- `/picar/race_command` 약 13.7Hz, 모두 `lane_valid=True` ✅ → arm 조건을 채울 수 있음
- 책상 위(트랙 없음)에서는 컨트롤러 출력이 `power 0, steering 0` ⏳ 트랙 위에서 다시 확인
- 종료할 때 나오는 Traceback은 Ctrl+C(SIGINT)로 생기는 `KeyboardInterrupt`라서 문제없음

## 7. 남은 일

- ⏳ Pi에서 `/etc/fstab`에 스왑 등록(지금은 재부팅하면 스왑이 사라짐)
- ⏳ 트랙 위에서 `hardware:=true` 실주행
- ⏳ [실차 전환 가이드](../실차_전환_가이드.md) 트러블슈팅 표에 이 문제 추가
