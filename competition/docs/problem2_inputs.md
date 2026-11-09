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
