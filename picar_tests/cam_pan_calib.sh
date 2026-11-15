#!/usr/bin/env bash
# 실차 카메라 pan 서보 보정값(picarx_cam_pan_servo) 설정/확인/초기화. Pi에서 실행한다.
#
# 왜: lane.yaml(보호 파일)의 camera_pan_deg=-5.0 이 보정 없이 서보에 들어가 카메라가 옆을 보고,
#     controller.py의 좌우 대칭 BEV 사다리꼴과 어긋나 차선이 한쪽으로 기울어 보인다.
#     picarx 계산식: servo각 = -(pan - 보정값)  ->  보정값 -5 이면 pan -5 일 때 servo각 0.
#
# 사용법 (Pi에서):
#   bash picar_tests/cam_pan_calib.sh show        # 현재 값 확인
#   bash picar_tests/cam_pan_calib.sh set -5      # 보정값 설정
#   bash picar_tests/cam_pan_calib.sh reset       # 원래대로(보정값 삭제 = 0)
# 값은 Picarx() 생성 시 한 번 읽으므로, 바꾼 뒤 picarx.launch.py 를 다시 실행해야 적용된다.
# 이 파일은 대회 파일이 아니라 Pi 의 /opt/picar-x/picar-x.conf 만 건드린다.
set -euo pipefail

CONF=/opt/picar-x/picar-x.conf
KEY=picarx_cam_pan_servo

show() {
  if grep -q "^${KEY}[[:space:]]*=" "$CONF" 2>/dev/null; then
    grep "^${KEY}[[:space:]]*=" "$CONF"
  else
    echo "${KEY} 없음 (기본값 0)"
  fi
}

case "${1:-show}" in
  show)
    show
    ;;
  set)
    val="${2:?값을 주세요. 예: set -5}"
    [[ "$val" =~ ^-?[0-9]+(\.[0-9]+)?$ ]] || { echo "숫자가 아님: $val" >&2; exit 1; }
    # robot_hat fileDB.get() 은 range(len(lines)-1) 로 돌아 '마지막 줄'을 읽지 않는다.
    # 그래서 키를 지우고 다시 붙인 뒤, 뒤에 주석 한 줄을 둬서 키가 마지막 줄이 되지 않게 한다.
    sed -i "/^${KEY}[[:space:]]*=/d; /^# end$/d" "$CONF"
    printf '%s = %s\n# end\n' "$KEY" "$val" >> "$CONF"
    show
    python3 -c "from robot_hat import fileDB; print('robot_hat 이 읽는 값:', fileDB('$CONF').get('$KEY', 0))"
    ;;
  reset)
    sed -i "/^${KEY}[[:space:]]*=/d" "$CONF"
    show
    ;;
  *)
    echo "사용법: $0 {show|set <deg>|reset}" >&2
    exit 1
    ;;
esac
