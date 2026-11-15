#!/usr/bin/env bash
# 실차 서보 영점 보정값 설정/확인/초기화. Pi에서 실행한다.
# 대회 파일은 건드리지 않고 Pi 의 /opt/picar-x/picar-x.conf 만 바꾼다.
#
#   대상   conf 키                 picarx 계산식 (Pi: picarx/picarx.py)
#   pan    picarx_cam_pan_servo    서보각 = -(pan  - 보정값)   lane.yaml pan -5  -> 보정 -5 면 서보 0
#   tilt   picarx_cam_tilt_servo   서보각 = -(tilt - 보정값)
#   dir    picarx_dir_servo        서보각 =  angle + 보정값    (조향, + 가 보통 우측)
#
# 왜: conf 가 비어 있어 보정값이 모두 0 -> 카메라가 옆을 보고(BEV 기울어짐),
#     조향 0도 명령에도 바퀴가 우측으로 틀어져 있었다.
#
# 사용법 (Pi에서):
#   bash picar_tests/picarx_calib.sh show            # 전체 현재 값
#   bash picar_tests/picarx_calib.sh set dir -5      # 보정값 설정
#   bash picar_tests/picarx_calib.sh reset dir       # 원래대로(보정값 삭제 = 0)
# 값은 Picarx() 생성 시 한 번 읽으므로, 바꾼 뒤 picarx.launch.py 를 다시 실행해야 적용된다.
set -euo pipefail

CONF=/opt/picar-x/picar-x.conf

key_of() {
  case "$1" in
    pan)  echo picarx_cam_pan_servo ;;
    tilt) echo picarx_cam_tilt_servo ;;
    dir)  echo picarx_dir_servo ;;
    *) echo "대상은 pan|tilt|dir 중 하나: $1" >&2; exit 1 ;;
  esac
}

show() {
  # robot_hat 이 실제로 읽는 값을 보여준다
  python3 - "$CONF" <<'EOF'
import sys
from robot_hat import fileDB
db = fileDB(sys.argv[1])
for name, key in (('pan', 'picarx_cam_pan_servo'), ('tilt', 'picarx_cam_tilt_servo'), ('dir', 'picarx_dir_servo')):
    print(f'{name:4s} {key:22s} = {db.get(key, 0)}')
EOF
}

case "${1:-show}" in
  show)
    show
    ;;
  set)
    key=$(key_of "${2:?대상을 주세요. 예: set dir -5}")
    val="${3:?값을 주세요. 예: set dir -5}"
    [[ "$val" =~ ^-?[0-9]+(\.[0-9]+)?$ ]] || { echo "숫자가 아님: $val" >&2; exit 1; }
    # robot_hat fileDB.get() 은 range(len(lines)-1) 로 돌아 '마지막 줄'을 읽지 않는다.
    # 그래서 키를 지우고 다시 붙인 뒤 '# end' 를 항상 맨 끝에 둬서 키가 마지막 줄이 되지 않게 한다.
    sed -i "/^${key}[[:space:]]*=/d; /^# end$/d" "$CONF"
    printf '%s = %s\n# end\n' "$key" "$val" >> "$CONF"
    show
    ;;
  reset)
    key=$(key_of "${2:?대상을 주세요. 예: reset dir}")
    sed -i "/^${key}[[:space:]]*=/d" "$CONF"
    show
    ;;
  *)
    echo "사용법: $0 {show | set <pan|tilt|dir> <deg> | reset <pan|tilt|dir>}" >&2
    exit 1
    ;;
esac
