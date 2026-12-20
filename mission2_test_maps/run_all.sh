#!/usr/bin/env bash
# 미션2 변형 지도 세트를 Gazebo에서 차례로 자동 실행하고 결과표를 만든다.
#
# 사용법 (어느 폴더에서 실행해도 됨):
#   bash mission2_test_maps/run_all.sh                 # 지도 8개 x 배치 4개 = 32회 전부
#   bash mission2_test_maps/run_all.sh map_03          # 지도 하나만
#   bash mission2_test_maps/run_all.sh map_03 map_07   # 여러 개
#   GUI=true bash mission2_test_maps/run_all.sh map_03 # Gazebo 창을 띄워서 보기
#
# 결과: mission2_test_maps/results/ 아래 <지도>-<배치>.json, -trajectory.png, .log 와 summary.txt
set -u

HERE="$(cd "$(dirname "$0")" && pwd)"
TASK="${TASK_DIR:-$(cd "$HERE/../competition/problem2_obstacle/jazzy" && pwd)}"
OUT="$HERE/results"
GUI="${GUI:-false}"
WAIT_SEC="${WAIT_SEC:-600}"   # 한 회차 최대 대기(실제 시간). 시뮬레이션 제한 240초보다 넉넉히
mkdir -p "$OUT"

cd "$TASK" || exit 1
echo "빌드 중..."
if ! bash tools/run.sh build > "$OUT/build.log" 2>&1; then
  echo "빌드 실패. $OUT/build.log 를 확인하세요."
  exit 1
fi

if [[ $# -gt 0 ]]; then
  maps=("$@")
else
  maps=()
  for d in "$HERE"/map_*/; do maps+=("$(basename "$d")"); done
fi

cleanup() {
  [[ -n "${pid:-}" ]] && kill -TERM -- "-$pid" 2>/dev/null
  pkill -f "[g]z sim" 2>/dev/null
  exit 130
}
trap cleanup INT TERM

for m in "${maps[@]}"; do
  if [[ ! -f "$HERE/$m/map.json" ]]; then
    echo "없는 지도: $m"
    continue
  fi
  for obs in "$HERE/$m"/obstacle_*.json; do
    kind="$(basename "$obs" .json)"
    kind="${kind#obstacle_}"
    name="$m-$kind"
    res="$OUT/$name.json"
    rm -f "$res" "$OUT/$name-trajectory.png"
    printf '▶ %-16s ' "$name"
    # case 는 결과 구분용 이름표일 뿐이고, 박스는 scenario_path 파일을 따른다.
    setsid bash tools/run.sh run case:=mixed gui:="$GUI" \
      map_path:="$HERE/$m/map.json" scenario_path:="$obs" result_path:="$res" \
      > "$OUT/$name.log" 2>&1 < /dev/null &
    pid=$!
    disown "$pid" 2>/dev/null
    for ((i = 0; i < WAIT_SEC; i++)); do
      [[ -f "$res" ]] && break
      kill -0 "$pid" 2>/dev/null || break
      sleep 1
    done
    sleep 1   # 궤적 그림 저장 시간
    kill -TERM -- "-$pid" 2>/dev/null
    for ((i = 0; i < 15; i++)); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
    kill -KILL -- "-$pid" 2>/dev/null
    pkill -f "[g]z sim" 2>/dev/null
    pid=""
    sleep 2
    if [[ -f "$res" ]]; then
      python3 -c "import json,sys; r=json.load(open(sys.argv[1])); print(f\"{r['status']:9s} 접촉 {r['collision_count']}  {r['sim_seconds']:6.1f}초  {r['distance_m']:6.2f}m\")" "$res"
    else
      echo "결과 없음 (실행 오류일 수 있음: $OUT/$name.log 확인)"
    fi
  done
done

python3 - "$OUT" <<'PY' | tee "$OUT/summary.txt"
import glob, json, os, sys
out = sys.argv[1]
rows = []
for f in sorted(glob.glob(os.path.join(out, 'map_*-*.json'))):
    r = json.load(open(f))
    rows.append((os.path.basename(f)[:-5], r))
print()
print(f"{'회차':18s} {'결과':10s} {'접촉':>4s} {'시간(s)':>8s} {'거리(m)':>8s}")
for name, r in rows:
    print(f"{name:18s} {r['status']:10s} {r['collision_count']:4d} {r['sim_seconds']:8.1f} {r['distance_m']:8.2f}")
ok = sum(r['status'] == 'finished' for _, r in rows)
hits = sum(r['collision_count'] for _, r in rows)
print(f"\n도착 {ok}/{len(rows)}회, 접촉 합계 {hits}회")
PY
