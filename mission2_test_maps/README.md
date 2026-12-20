# 미션2 변형 지도 테스트 세트

본선은 연습과 **다른 `map.json`·`obstacle.json`** 으로 평가합니다. 이 폴더는 그걸 미리 연습하려고 만든
지도 8개 × 장애물 배치 4종 = **32개 회차**입니다. 형식은 운영진 연습 파일과 똑같습니다.

## 들어 있는 것

```
mission2_test_maps/
├─ run_all.sh            ← Gazebo로 32회를 자동 실행하고 결과표를 만드는 스크립트
├─ map_01/
│   ├─ map.json          ← 공개 지도 (벽·통로·출발·목표·칸 간격)
│   ├─ obstacle_full.json      ← 완전 차단 1개 (우회로가 있는 통로)
│   ├─ obstacle_partial.json   ← 부분 차단 1개 (꼭 지나야 하는 통로)
│   ├─ obstacle_mixed.json     ← 부분 + 완전
│   ├─ obstacle_hard.json      ← 박스 3~4개
│   └─ preview.png       ← 지도·박스 미리보기 그림
├─ map_02/ ... map_08/
└─ results/              ← run_all.sh 실행 결과 (git에 올라가지 않음)
```

| 지도 | 크기 | 칸 간격 | 출발 칸 | 목표 칸 |
|---|---|---|---|---|
| map_01 | 5×5 | 1.8 m | [0, 3] | [5, 4] (지도 밖 출구) |
| map_02 | 5×5 | 1.8 m | [1, 4] | [5, 0] (지도 밖 출구) |
| map_03 | 5×5 | 1.8 m | [0, 2] | [3, 3] (지도 안 칸) |
| map_04 | 5×5 | 1.8 m | [0, 1] | [5, 1] (지도 밖 출구) |
| map_05 | 5×5 | 1.8 m | [0, 2] | [4, 4] (지도 안 칸) |
| map_06 | 5×5 | 1.8 m | [1, 0] | [5, 2] (지도 밖 출구) |
| map_07 | 6×6 | 1.5 m | [0, 3] | [4, 6] (지도 밖 출구) |
| map_08 | 4×4 | 2.0 m | [1, 0] | [2, 2] (지도 안 칸) |

박스 배치 방식은 운영진 연습 배치와 같습니다.
- **완전 차단:** 통로 가운데에 0.30 m × (칸 간격 - 0.12 m) 박스를 둡니다. 우회로가 있는 통로에만 둡니다.
- **부분 차단:** 꼭 지나야 하는 통로의 문 위치에 0.30~0.42 m × 0.26~0.34 m 박스를 옆으로 0.15~0.25 m 치우쳐 둡니다.

모든 배치는 공식 팽창 반경(0.27 m)으로 목표까지 갈 수 있는지 미리 확인했습니다.

## 실행 방법 (Ubuntu 터미널)

```bash
cd ~/knu-mobility
git pull
```

전부 실행 (창 없이, 32회. 회차당 약 1분이라 30~40분 걸림):
```bash
bash mission2_test_maps/run_all.sh
```

지도 하나만 실행:
```bash
bash mission2_test_maps/run_all.sh map_03
```

Gazebo 창을 띄워서 로봇 움직임을 보면서 실행:
```bash
GUI=true bash mission2_test_maps/run_all.sh map_03
```

한 회차만 직접 실행하려면 (`competition/problem2_obstacle/jazzy` 폴더에서):
```bash
bash tools/run.sh run case:=mixed map_path:=$HOME/knu-mobility/mission2_test_maps/map_03/map.json scenario_path:=$HOME/knu-mobility/mission2_test_maps/map_03/obstacle_mixed.json result_path:=output/map03-mixed.json
```
`case:=`는 결과 구분용 이름표일 뿐입니다. 박스는 `scenario_path` 파일을 따릅니다.

## 결과 보는 법

- 화면: 회차마다 `finished 접촉 0 45.2초 14.06m` 처럼 한 줄씩 나오고, 마지막에 전체 표가 나옵니다.
- `results/summary.txt`: 전체 결과표
- `results/map_03-mixed-trajectory.png`: 실제로 지나간 궤적 그림 (파란 선 = 로봇, 주황 = 박스)
- `results/map_03-mixed.log`: 그 회차의 실행 로그 (문제가 생겼을 때 확인)

좋은 결과: 모든 회차가 `finished`, 접촉 0.

## 참고: 오프라인 2D 시뮬레이터 결과

Gazebo 대신 2D 시뮬레이터로 미리 돌려본 값입니다. Gazebo 값은 조금 다를 수 있습니다.
(연습 배치 full·mixed는 Gazebo와 0.3초·0.1 m 이내로 일치했습니다.)

| 회차 | 결과 | 접촉 | 새 코드 시간(s) | 새 코드 거리(m) | 기존 코드 시간(s) | 기존 코드 거리(m) |
|---|---|---|---|---|---|---|
| map_01-full | finished | 0 | 33.3 | 10.52 | 40.3 | 12.04 |
| map_01-hard | finished | 0 | 32.9 | 10.46 | 40.5 | 11.74 |
| map_01-mixed | finished | 0 | 33.2 | 10.50 | 40.3 | 11.77 |
| map_01-partial | finished | 0 | 29.0 | 9.75 | 31.4 | 10.01 |
| map_02-full | finished | 0 | 45.5 | 14.06 | 50.3 | 15.95 |
| map_02-hard | finished | 0 | 46.6 | 14.56 | 49.0 | 15.25 |
| map_02-mixed | finished | 0 | 45.5 | 14.06 | 50.0 | 15.71 |
| map_02-partial | finished | 0 | 40.2 | 12.54 | 49.0 | 14.29 |
| map_03-full | finished | 0 | 40.9 | 11.91 | 49.2 | 14.61 |
| map_03-hard | finished | 0 | 44.9 | 12.97 | 53.6 | 15.63 |
| map_03-mixed | finished | 0 | 45.1 | 12.93 | 53.8 | 15.66 |
| map_03-partial | finished | 0 | 29.0 | 8.61 | 33.6 | 9.81 |
| map_04-full | finished | 0 | 48.0 | 15.56 | 54.0 | 17.37 |
| map_04-hard | finished | 0 | 49.1 | 15.66 | 53.8 | 16.65 |
| map_04-mixed | finished | 0 | 51.0 | 16.46 | 56.6 | 17.97 |
| map_04-partial | finished | 0 | 41.0 | 13.50 | 45.6 | 14.32 |
| map_05-full | finished | 0 | 39.2 | 12.85 | 45.9 | 14.45 |
| map_05-hard | finished | 0 | 45.7 | 15.05 | 56.3 | 16.43 |
| map_05-mixed | finished | 0 | 41.0 | 12.92 | 56.3 | 16.43 |
| map_05-partial | finished | 0 | 41.0 | 12.92 | 48.1 | 14.86 |
| map_06-full | finished | 0 | 52.3 | 17.43 | 57.7 | 19.66 |
| map_06-hard | finished | 0 | 52.0 | 17.27 | 55.3 | 18.71 |
| map_06-mixed | finished | 0 | 52.0 | 17.27 | 56.4 | 18.97 |
| map_06-partial | finished | 0 | 27.4 | 8.85 | 29.3 | 9.47 |
| map_07-full | finished | 0 | 64.4 | 21.16 | 71.2 | 22.41 |
| map_07-hard | finished | 0 | 67.4 | 21.61 | 72.9 | 22.82 |
| map_07-mixed | finished | 0 | 67.3 | 21.42 | 72.2 | 22.51 |
| map_07-partial | finished | 0 | 43.9 | 13.02 | 49.2 | 14.36 |
| map_08-full | finished | 0 | 38.5 | 11.68 | 44.2 | 13.68 |
| map_08-hard | finished | 0 | 42.0 | 12.70 | 47.3 | 14.48 |
| map_08-mixed | finished | 0 | 41.6 | 12.57 | 46.9 | 14.57 |
| map_08-partial | finished | 0 | 24.6 | 7.60 | 26.9 | 8.50 |

32회 모두 도착, 접촉 0. 새 코드는 32회 모두 기존 코드보다 짧고 빠릅니다.
