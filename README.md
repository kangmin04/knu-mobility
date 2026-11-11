# knu-mobility

크누모 자율주행 내부 대회 팀 레포 (PiCar-X · ROS 2 Jazzy)

**개발 환경**: Pi 4와 팀원 PC 모두 **Ubuntu 24.04 + ROS 2 Jazzy**로 통일 (근거는 [1주차 실행 가이드 §0](docs/1주차_실행_가이드.md))

## 문서

| 문서 | 내용 |
|---|---|
| [하드웨어 점검 가이드](docs/하드웨어_점검_가이드.md) | 배포판(Jazzy) 결정 근거, SD 굽기, 실차 수령 후 점검 순서 |
| [주간 개발 계획](docs/주간_개발_계획.md) | W1~W7 주차별 개발 계획 |
| [1주차 실행 가이드](docs/1주차_실행_가이드.md) | W1(11/9~11/15) 할 일을 따라 하는 순서대로 풀어 쓴 가이드 |
| [오픈소스 참고 조사](docs/오픈소스_참고_조사.md) | 참고할 만한 오픈소스와 사용 시 주의점 |
| [시뮬레이터 사용 가이드](docs/시뮬레이터_사용_가이드.md) | 대회 시뮬레이터 시작 방법, 명령어 모음, 문제 해결 |
| [Controller 호출 흐름 (PDF)](docs/controller_호출_흐름.pdf) | `controller.py`의 `drive()`가 언제, 어떤 순서로 불리는지 |
| [운영진 문제 분석](docs/운영진_문제_분석.md) | Problem 1·2 미션, TODO, 토픽, 수정 가능 파일, 우리 계획 영향 |
| [하드웨어 기초](docs/하드웨어_기초.md) | PiCar-X 구성, 전기 기초, PWM·I2C로 모터까지 신호가 가는 길 |
| [픽카 실험 가이드](docs/픽카_실험_가이드.md) | Pi REPL에서 바로 해 보는 서보·모터·센서·P제어·카메라 실험과 수학·물리 설명 |
| [개발기록](docs/개발기록/) | 실제로 해 보고 확인한 기록 (가이드와 다르면 여기가 정답) |

## 실차 테스트 스크립트

[`picar_tests/`](picar_tests/)에 Pi에서 바로 돌리는 단계별 테스트가 있어요. 맥에서 `scp -r picar_tests <계정>@<IP>:~/`로 옮긴 뒤 `python3 ~/picar_tests/first_drive.py`로 실행해요.

## 운영진 문제 파일

[`competition/`](competition/)에 운영진이 배포한 Problem 1·2 참가자 파일(Jazzy만)이 원본 그대로 있어요. 브라우저로 `competition/START.html`을 열면 안내가 나와요.

- 고쳐도 되는 파일은 각 폴더의 `EDITING_RULES.json`에 있어요. 나머지는 `PROVIDED_FILES.sha256` 검사가 항상 통과해야 해요 ([분석 문서 §1](docs/운영진_문제_분석.md)).
- 운영진 배포물이라 **이 레포는 private으로 유지**해요.
