#!/bin/bash
# 플래너 단독 실행으로 '지상 vs 비행' 선택이 파라미터에 얼마나 민감한지 잰다.
#
# 왜 필요한가
#     2026-11-29: derived 세트에서 비행이 선택된 이유가 에너지가 아니라 경로 여유 비용
#     (clearance_weight)이었다. 같은 맵에서 그 값만 바꿔 선택이 어디서 뒤집히는지 본다.
#     Gazebo 없이 planner_server 하나에 prior map 을 심어 돌리므로 결과가 매번 같다.
#
# 출발·목표: START="x y", GOAL="x y" (기본 2,1 -> 2,10). 출발 방향은 목표 쪽.
#
# 하는 일 (조합마다)
#     nav2_params_hybrid(_derived).yaml 을 복사해 use_sim_time 끔, prior_map 경로 채움,
#     clearance_weight 바꿈, 대안 탐색 시간 8 s 로 늘림 → planner_server 를 별도 도메인에서
#     띄워 출발 → 목표 계획 1 번 → '경로 생성' · '대안 비교' 줄을 표로.
#
# 사용 (빌드 후, 저장소 루트에서)
#     tools/planner_sensitivity.sh                               # 기본 조합
#     WORLDS="base_map_h0.5_narrow1" SETS="derived" WEIGHTS="0 0.5 1.0" tools/planner_sensitivity.sh
#     WORLDS="medium_corridor" START="1.5 7.0" GOAL="20.5 2.0" WEIGHTS="1.0" tools/planner_sensitivity.sh
#     WORLDS="scn_detour" SETS="estimated_v1" WEIGHTS=keep START="1 2" GOAL="19 2" tools/planner_sensitivity.sh
#     # 에너지·시간 가중치 쌍(w_energy:w_time)을 바꿔 가며 — w_switch 는 세트 값 그대로
#     # 세트의 에너지 값도 덮어쓸 수 있다 (energy_model 아래 경로):
#     #   OVERRIDES="air_mode.energy_per_meter=0.9167 mode_switch.takeoff_energy=2.292"
#     # 큰 공개 맵: GLOBAL_SIZE="60 40". 고른 경로 칸 끝에 지상 · 비행 · 수직 거리(Lg · La · Lz)가 붙는다
#     WORLDS="scn_loop" SETS="estimated_v1" WEIGHTS=keep TRADES="0.8:0.0 0.6:0.2 0.39:0.41" \
#       START="11 1.5" GOAL="16 1.5" tools/planner_sensitivity.sh
#
# 출력: 표준출력 + dumps/sensitivity_<시각>.tsv
set -u
REPO=$(cd "$(dirname "$0")/.." && pwd)
WORLDS=${WORLDS:-"base_map_h0.5_narrow1 base_map_h0.5"}
SETS=${SETS:-"default derived"}
WEIGHTS=${WEIGHTS:-"0.0 0.25 0.5 1.0 2.0"}
DOMAIN=${DOMAIN:-89}
START=${START:-"2.0 1.0"}
GOAL=${GOAL:-"2.0 10.0"}
read -r SX SY <<< "$START"
read -r GX GY <<< "$GOAL"
SYAW=$(python3 -c "import math; print(math.atan2($GY - $SY, $GX - $SX))")
TIMEOUT=${TIMEOUT:-}   # 비우면 nav2 yaml 의 planner timeout 그대로
TRADES=${TRADES:-keep}  # "w_energy:w_time ..." — keep 이면 세트 값 그대로
# 세트 파일 값 덮어쓰기 — "energy_model 아래 경로=값 ..." (예: air_mode.energy_per_meter=0.9167)
OVERRIDES=${OVERRIDES:-}
# 전역 지도 크기 "가로 세로" (m) — 30 x 20 m 보다 큰 공개 맵용 (예: GLOBAL_SIZE="60 40"). 원점은 그대로 (-2, -2)
GLOBAL_SIZE=${GLOBAL_SIZE:-}
# GridBased 플래너 파라미터 덮어쓰기 "키=값 ..." (예: PLANNER_PARAMS="heuristic_map=false log_alternative=false")
PLANNER_PARAMS=${PLANNER_PARAMS:-}
WORK=$(mktemp -d)
OUT=$REPO/dumps/sensitivity_$(date +%Y%m%d_%H%M%S).tsv
mkdir -p "$REPO/dumps"

set +u   # ROS setup 스크립트는 정의 안 된 변수를 읽는다
source /opt/ros/jazzy/setup.bash
source "$REPO/install/setup.bash"
set -u
export ROS_DOMAIN_ID=$DOMAIN
MAPS=$(ros2 pkg prefix drobot_description)/share/drobot_description/maps

printf "월드\t세트\t여유가중치\twE:wT\t선택\t고른 경로\t계획 s\t대안\n" | tee "$OUT"
for W in $WORLDS; do for E in $SETS; do for CW0 in $WEIGHTS; do for TR in $TRADES; do
  CW=$CW0
  # 세트 이름 = nav2_params_hybrid_<세트>.yaml (default 만 접미사 없음)
  SRC=$REPO/src/drobot_bringup/config/navigation/nav2_params_hybrid.yaml
  [ "$E" != default ] && SRC=$REPO/src/drobot_bringup/config/navigation/nav2_params_hybrid_$E.yaml
  if [ ! -f "$SRC" ]; then echo "세트 파일이 없다: $SRC" >&2; exit 1; fi
  # WEIGHTS=keep 이면 세트 파일의 clearance_weight 를 그대로 쓴다
  [ "$CW" = keep ] && CW=$(grep -oP '^      clearance_weight: \K[0-9.]+' "$SRC" | head -1)
  case "$E" in estimated_v0|estimated_v1) SRC=$REPO/src/drobot_bringup/config/navigation/nav2_params_hybrid_$E.yaml ;; esac
  # 높이 지도가 설치돼 있지 않으면 prior_map 이 빈 채로 떠서 장애물 없는 지도로 계획한다 — 경고 없이 (2026-12-04,
  # 새 월드를 받고 drobot_description 을 다시 빌드하지 않았을 때). 그래서 여기서 멈춘다.
  if [ ! -f "$MAPS/$W.heightmap" ]; then
    echo "높이 지도가 설치돼 있지 않다: $MAPS/$W.heightmap — colcon build --packages-select drobot_description" >&2; exit 1
  fi
  P=$WORK/p_${W}_${E}_${CW}_${TR/:/-}.yaml
  LOG=$WORK/log_${W}_${E}_${CW}_${TR/:/-}.log
  sed -e "s#use_sim_time: true#use_sim_time: false#g" \
      -e "s#prior_map: \"\"#prior_map: \"$MAPS/$W.heightmap\"#g" \
      -e "s#^      clearance_weight: [0-9.]* #      alternative_timeout: 8.0\n      clearance_weight: $CW #" \
      "$SRC" > "$P"
  # 플래너는 timeout 을 실수로만 받는다 — TIMEOUT=20 이면 'timeout: 20' 이 정수라 플래너가 안 뜬다
  for kv in $PLANNER_PARAMS; do
    k=${kv%%=*}; v=${kv#*=}
    if grep -q "^      $k:" "$P"; then
      sed -i "s#^      $k: .*#      $k: $v#" "$P"
    else
      sed -i "s#^\(      timeout: .*\)#\1\n      $k: $v#" "$P"
    fi
  done
  if [ -n "$GLOBAL_SIZE" ]; then
    read -r GW GH <<< "$GLOBAL_SIZE"
    sed -i -e "s#^      width: 30\$#      width: $GW#" -e "s#^      height: 20\$#      height: $GH#" "$P"
  fi
  [ -n "$TIMEOUT" ] && sed -i "s#^      timeout: [0-9.]*.*#      timeout: $(printf '%.1f' "$TIMEOUT")#" "$P"
  if ! grep -q "clearance_weight: $CW " "$P"; then echo "가중치 치환 실패: $SRC" >&2; exit 1; fi
  if [ "$TR" != keep ]; then
    sed -i -e "s#^\(        w_energy:\) [0-9.]*#\1 ${TR%%:*}#" -e "s#^\(        w_time:\) [0-9.]*#\1 ${TR##*:}#" "$P"
  fi
  if [ -n "$OVERRIDES" ]; then
    python3 - "$P" $OVERRIDES <<'PY' || { echo "OVERRIDES 적용 실패" >&2; exit 1; }
import sys, yaml
path, kvs = sys.argv[1], sys.argv[2:]
d = yaml.safe_load(open(path))
em = d["planner_server"]["ros__parameters"]["energy_model"]
for kv in kvs:
    key, val = kv.split("=", 1)
    node = em
    *parents, leaf = key.split(".")
    for k in parents:
        node = node[k]
    if leaf not in node:
        sys.exit(f"없는 키: energy_model.{key}")
    node[leaf] = type(node[leaf])(val)
yaml.safe_dump(d, open(path, "w"), allow_unicode=True, sort_keys=False)
PY
  fi
  TRL=$(grep -oP '^        w_energy: \K[0-9.]+' "$P" | head -1):$(grep -oP '^        w_time: \K[0-9.]+' "$P" | head -1)

  /opt/ros/jazzy/lib/tf2_ros/static_transform_publisher --frame-id map --child-frame-id odom \
    > /dev/null 2>&1 & T1=$!
  /opt/ros/jazzy/lib/tf2_ros/static_transform_publisher --x "$SX" --y "$SY" --yaw "$SYAW" \
    --frame-id odom --child-frame-id base_footprint > /dev/null 2>&1 & T2=$!
  /opt/ros/jazzy/lib/nav2_planner/planner_server --ros-args --params-file "$P" > "$LOG" 2>&1 & PS=$!
  for _ in $(seq 1 30); do
    ros2 lifecycle get /planner_server 2>/dev/null | grep -q unconfigured && break; sleep 0.5
  done
  ros2 lifecycle set /planner_server configure > /dev/null 2>&1
  ros2 lifecycle set /planner_server activate > /dev/null 2>&1
  sleep 3
  # 플래너가 active 가 아니면 계획 줄 없이 끝나 '계획 실패 ?' 로만 찍혔다. 2026-12-02: 재부팅 뒤
  # ros2 daemon 이 꼬여 lifecycle 명령이 노드를 못 찾았다 — ros2 daemon stop; ros2 daemon start 로 풀렸다.
  if ! ros2 lifecycle get /planner_server 2>/dev/null | grep -q '^active'; then
    echo "플래너가 active 가 아니다 ($W) — 'ros2 daemon stop; ros2 daemon start' 뒤 다시 돌릴 것" >&2
  fi
  timeout 40 ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
    "{goal: {header: {frame_id: map}, pose: {position: {x: $GX, y: $GY}, orientation: {w: 1.0}}}, planner_id: GridBased, use_start: false}" \
    > /dev/null 2>&1
  kill $PS $T1 $T2 2>/dev/null; sleep 1; kill -9 $PS $T1 $T2 2>/dev/null

  python3 - "$LOG" "$W" "$E" "$CW	$TRL" <<'PY' | tee -a "$OUT"
import re, sys
txt = open(sys.argv[1], errors="replace").read()
w, e, cw = sys.argv[2:5]
plan = re.search(r"경로 생성: C=([\d.]+) \(E=([\d.]+)Wh T=([\d.]+)s 전환=(\d+) 여유비용=([\d.]+)\).*?, ([\d.]+)s \|", txt)
alt = re.search(r"대안\((.+?)\) C=([\d.]+) \(E=([\d.]+)Wh T=([\d.]+)s 전환=(\d+) 여유비용=([\d.]+)\)", txt)
alt_none = re.search(r"대안\((.+?)\) 없음 \(([^,]+)", txt)
if not plan:
    fail = re.search(r"경로를 찾지 못했다 \(([^,]+)", txt)
    print(f"{w}\t{e}\t{cw}\t계획 실패\t{fail.group(1) if fail else '?'}\t\t")
    sys.exit()
C, E, T, sw, clr, dt = plan.groups()
choice = "비행" if int(sw) > 0 else "지상"
if alt:
    a = f"{alt.group(1)} C={alt.group(2)} E={alt.group(3)} T={alt.group(4)} 여유={alt.group(6)}"
elif alt_none:
    a = f"{alt_none.group(1)} 없음 ({alt_none.group(2)})"
else:
    a = "-"
# 고른 경로의 지상 · 비행 수평 거리 (계획 로그의 '지상 X m (…) 비행 Y m')
L = re.search(r"지상 ([\d.]+) m \([^)]*\) 비행 ([\d.]+) m \([^)]*\) 수직 ([\d.]+) m", txt[plan.start():plan.end() + 300])
lens = f" Lg={L.group(1)} La={L.group(2)} Lz={L.group(3)}" if L else ""
N = re.search(r"(\d+) 노드 확장", txt[plan.start():plan.end()])
lens += f" N={N.group(1)}" if N else ""
print(f"{w}\t{e}\t{cw}\t{choice}\tC={C} E={E} T={T} 전환={sw} 여유={clr}{lens}\t{dt}\t{a}")
PY
done; done; done; done
rm -rf "$WORK"
echo "저장: $OUT"
