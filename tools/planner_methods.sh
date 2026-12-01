#!/bin/bash
# 플래너 단독 실행으로 방식들(제안 · 로버 only · 드론 only · 최단거리 하이브리드)을 비교한다.
#
# 왜 필요한가
#     2026-11-29: 네 방식 비교가 오프라인 Python 모델(benchmark/four_planner_lab)뿐이었는데,
#     그 모델은 실제 플래너와 다르다 — 넘을 수 있는 높이(0.95 m 대 1.55 m), 비행 한 구간 제약,
#     경로 여유 비용. 여기서는 Nav2 에서 실제로 도는 C++ 플래너를 Gazebo 없이 띄워
#     prior map 위에서 계획 한 번을 뽑는다. 로봇을 움직이지 않으므로 결과가 매번 같고
#     조합 하나가 10 초 안쪽이다.
#
# 방식 = 같은 플래너에 config/planner_variants.yaml 의 값만 덮어쓴 것
#     (launch 의 planner:=<이름> 과 같은 표를 읽는다). 에너지·시간은 어느 방식이든
#     같은 에너지 세트로 잰 값이다 — 최단거리도 '거리로 고르고 에너지로 잰다'.
#
# 하는 일 (월드 x 방식마다)
#     nav2_params_hybrid_<세트>.yaml 을 복사해 use_sim_time 끔, prior_map 경로 채움,
#     방식의 값(modal · objective · max_flight_segment)을 덮어씀 → planner_server 를
#     별도 도메인에서 띄워 출발 → 목표 계획 1 번 → 로그의 '설정 완료' 와 '경로 생성' 줄을 읽는다.
#     '설정 완료' 줄의 modal · objective 가 요청한 방식과 다르면 그 행은 실패로 적는다
#     (덮어쓰기가 안 먹은 채 제안 방식 결과를 비교 대상으로 적는 일을 막는다).
#
# 출발·목표: config/spawn_positions.yaml 의 월드별 값. START="x y" GOAL="x y" 를 주면 그 값을
#     모든 월드에 쓴다 (아직 등록하지 않은 맵을 하나 시험할 때).
#
# 사용 (빌드 후, 컨테이너 안 저장소 루트에서. 시뮬이 떠 있지 않을 때)
#     tools/planner_methods.sh                                   # 본실험 여섯 맵 x 네 방식, estimated_v1
#     WORLDS="scn_blocked scn_mixed" METHODS="proposed rover_only" tools/planner_methods.sh
#     SET=estimated_v0 tools/planner_methods.sh
#     TIMEOUT=10 tools/planner_methods.sh                        # 플래너 제한 시간 (기본: nav2 yaml 값)
#     MAPS_DIR=<폴더> START="1 2" GOAL="19 2" WORLDS=<새 맵> tools/planner_methods.sh   # 등록 전 맵
#     SET_PARAMS="ceiling_height=3.5" ... tools/planner_methods.sh   # GridBased 의 값을 더 덮어쓴다 (키=값, 공백으로 구분)
#     SET_GLOBAL="fly_over_max=2.55 ceiling_height=3.5" ...        # 전역 지도(global_costmap) 블록의 값을 덮어쓴다 (시험용).
#                                                                  천장을 바꿀 때는 SET_PARAMS 의 ceiling_height 와 같이 준다
#     GLOBAL_SIZE="35 35" ... tools/planner_methods.sh           # 전역 지도 크기를 직접 준다 (m, 가로 세로). 원점은 그대로
#                                                                  (-2, -2) 라 맵은 x 0 ~ 가로-4, y 0 ~ 세로-4 안에 있어야 한다.
#                                                                  안 주면 launch 와 같은 규칙: prior map 이 nav2 파일의 크기(30 x 20)를
#                                                                  넘으면 그것을 1 m 여유로 덮게 키운다 (넘지 않으면 그대로)
#     DOMAIN=91 TAG=w1 ... tools/planner_methods.sh              # 여러 개를 한꺼번에 돌릴 때 — ROS 도메인과 출력 이름을 서로 다르게.
#                                                                  같이 돌리면 계획 시간(계획_s)은 흔들린다
#
# 출력: 표준출력(표) + dumps/methods_<시각>.tsv · .json
set -u
REPO=$(cd "$(dirname "$0")/.." && pwd)
# 기본은 본실험 여섯 맵 (benchmark/four_planner_lab/scenario_defs.py 의 MAIN_SET)
WORLDS=${WORLDS:-"scn_open scn_detour scn_blocked scn_mixed_wide scn_loop scn_tall"}
METHODS=${METHODS:-"rover_only drone_only shortest_hybrid proposed"}
SET=${SET:-estimated_v1}
DOMAIN=${DOMAIN:-89}
TIMEOUT=${TIMEOUT:-}     # 비우면 nav2 yaml 의 planner timeout 그대로
GLOBAL_SIZE=${GLOBAL_SIZE:-}   # "가로 세로" (m) — 비우면 nav2 yaml 의 전역 지도 크기 (30 x 20)
SET_PARAMS=${SET_PARAMS:-}     # "키=값 키=값" — GridBased 블록의 값을 더 덮어쓴다 (시험용)
SET_GLOBAL=${SET_GLOBAL:-}     # "키=값 키=값" — global_costmap 블록에서 그 키가 든 줄(정확히 하나)을 덮어쓴다 (시험용)
START=${START:-}         # "x y" — 비우면 spawn_positions.yaml
GOAL=${GOAL:-}
if { [ -n "$START" ] && [ -z "$GOAL" ]; } || { [ -z "$START" ] && [ -n "$GOAL" ]; }; then
  echo "START 와 GOAL 은 같이 줘야 한다" >&2; exit 1
fi
WORK=$(mktemp -d)
TAG=${TAG:-}             # 출력 파일 이름에 붙이는 꼬리 — 같은 초에 시작한 실행끼리 이름이 겹치지 않게
STAMP=$(date +%Y%m%d_%H%M%S)${TAG:+_$TAG}
OUT=$REPO/dumps/methods_$STAMP.tsv
mkdir -p "$REPO/dumps"

NAV=$REPO/src/drobot_bringup/config/navigation
case "$SET" in
  default) SRC=$NAV/nav2_params_hybrid.yaml ;;
  *)       SRC=$NAV/nav2_params_hybrid_$SET.yaml ;;
esac
[ -f "$SRC" ] || { echo "에너지 세트 '$SET' 의 nav2 파일이 없다: $SRC" >&2; exit 1; }
VARIANTS=$REPO/src/drobot_bringup/config/planner_variants.yaml
SPAWNS=$REPO/src/drobot_bringup/config/spawn_positions.yaml

set +u   # ROS setup 스크립트는 정의 안 된 변수를 읽는다
source /opt/ros/jazzy/setup.bash
source "$REPO/install/setup.bash"
set -u
export ROS_DOMAIN_ID=$DOMAIN
# prior map 폴더. 기본은 설치본. 빌드 전에 새 맵을 시험할 때는 소스 폴더를 준다:
#     MAPS_DIR=src/drobot_description/maps WORLDS=<새 월드> tools/planner_methods.sh
MAPS=${MAPS_DIR:-$(ros2 pkg prefix drobot_description)/share/drobot_description/maps}
case "$MAPS" in /*) ;; *) MAPS=$REPO/$MAPS ;; esac

# 명령줄에 'gz sim' 이 든 프로세스를 찾되 pgrep 자신들은 뺀다 — 여러 개를 같이 돌리면 (DOMAIN · TAG) 다른 실행의
# 'pgrep -f "gz sim"' 이 걸려 시뮬이 떠 있는 것으로 잘못 본다 (2026-12-01, 네 개를 같이 시작하자 35 개 중 17 개가 그렇게 멈췄다).
if pgrep -af "gz sim" | grep -v pgrep | grep -q .; then
  echo "시뮬이 떠 있다 — 끄고 돌릴 것 (./sync.sh stop). 같이 돌리면 계획 시간이 흔들린다." >&2
  exit 1
fi

HEADER="월드\t세트\t방식\t결과\tE_Wh\tT_s\t전환\t지상_m\t비행_m\t수직_m\tE지상_Wh\tE비행_Wh\tE전환_Wh\t목적값\t여유비용\t확장_노드\t계획_s\tmodal\tobjective\t턱_회\tE턱_Wh"
printf "%b\n" "$HEADER" > "$OUT"

for W in $WORLDS; do for M in $METHODS; do
  P=$WORK/p_${W}_${M}.yaml
  LOG=$WORK/log_${W}_${M}.log
  MAP=$MAPS/$W.heightmap
  [ -f "$MAP" ] || { echo "prior map 이 없다: $MAP" >&2; exit 1; }

  # 파라미터 파일 만들기 + 출발·목표 읽기. 덮어쓸 줄이 정확히 한 번씩 있어야 한다.
  POSE=$(python3 - "$SRC" "$P" "$VARIANTS" "$SPAWNS" "$W" "$M" "$MAP" "$TIMEOUT" "$START" "$GOAL" "$GLOBAL_SIZE" "$SET_PARAMS" "$SET_GLOBAL" <<'PY'
import math, re, sys, yaml
src, dst, variants, spawns, world, method, prior, timeout, start, goal, gsize, extra, gextra = sys.argv[1:14]
methods = yaml.safe_load(open(variants))['methods']
if method not in methods:
    sys.exit(f"모르는 방식 '{method}' — 아는 것: {', '.join(methods)}")
over = dict(methods[method].get('planner') or {})
txt = open(src).read()

def put(key, value, text):
    """planner_server 의 GridBased 블록 안에서 '      key: 값' 줄을 바꾼다."""
    blk = re.search(r'^    GridBased:\n(?:(?:      .*|[ \t]*)\n)+', text, re.M)
    if not blk:
        sys.exit('nav2 파일에 GridBased 블록이 없다')
    body = blk.group(0)
    pat = re.compile(rf'^(      {re.escape(key)}:)[ \t]*[^#\n]*', re.M)
    if len(pat.findall(body)) != 1:
        sys.exit(f"nav2 파일의 GridBased 에 {key} 줄이 정확히 하나가 아니다")
    shown = f'"{value}"' if isinstance(value, str) else value
    body = pat.sub(lambda m: f'{m.group(1)} {shown}  ', body)
    return text[:blk.start()] + body + text[blk.end():]

for k, v in over.items():
    txt = put(k, v, txt)
if timeout:
    txt = put('timeout', float(timeout), txt)
for kv in extra.split():
    k, v = kv.split('=', 1)
    txt = put(k, yaml.safe_load(v), txt)
gset = [kv.split('=', 1) for kv in gextra.split()]
if gsize:
    # 전역 지도 크기 — global_costmap 블록 안의 width · height 줄 (정수 m)
    gw, gh = (int(v) for v in gsize.split())
    gset += [('width', gw), ('height', gh)]
else:
    # launch(navigation.launch.py 의 _global_size_for)와 같은 규칙: prior map 을 1 m 여유로 덮지 못하면 키운다
    g = yaml.safe_load(txt)['global_costmap']['global_costmap']['ros__parameters']
    with open(prior) as f:
        head = next(ln for ln in f if ln.strip() and not ln.startswith('#')).split()
    nx, ny, res, ox, oy = int(head[0]), int(head[1]), float(head[2]), float(head[3]), float(head[4])
    gw = max(int(g['width']), math.ceil(ox + nx * res - float(g['origin_x']) + 1.0 - 1e-9))
    gh = max(int(g['height']), math.ceil(oy + ny * res - float(g['origin_y']) + 1.0 - 1e-9))
    if (gw, gh) != (int(g['width']), int(g['height'])):
        print(f"  전역 지도 {g['width']} x {g['height']} -> {gw} x {gh} m ({world} 의 prior map 을 덮게)", file=sys.stderr)
        gset += [('width', gw), ('height', gh)]
if gset:
    blk = re.search(r'^global_costmap:\n(?:(?:[ \t]+.*|[ \t]*)\n)+', txt, re.M)
    if not blk:
        sys.exit('nav2 파일에 global_costmap 블록이 없다')
    body = blk.group(0)
    for key, value in gset:
        pat = re.compile(rf'^([ \t]+{re.escape(key)}:)[ \t]*[^#\n]*', re.M)
        if len(pat.findall(body)) != 1:
            sys.exit(f'global_costmap 에 {key} 줄이 정확히 하나가 아니다')
        body = pat.sub(lambda m: f'{m.group(1)} {value}  ', body)
    txt = txt[:blk.start()] + body + txt[blk.end():]
n = txt.count('prior_map: ""')
if n < 1:
    sys.exit('nav2 파일에 prior_map: "" 이 없다')
txt = txt.replace('prior_map: ""', f'prior_map: "{prior}"')
txt = txt.replace('use_sim_time: true', 'use_sim_time: false')
open(dst, 'w').write(txt)

if start and goal:
    (sx, sy), (gx, gy) = map(float, start.split()), map(float, goal.split())
else:
    e = (yaml.safe_load(open(spawns)) or {}).get('worlds', {}).get(world)
    if e is None:
        sys.exit(f"spawn_positions.yaml 에 {world} 가 없다 (START·GOAL 로 직접 줄 수 있다)")
    sx, sy, gx, gy = float(e['x']), float(e['y']), float(e['goal_x']), float(e['goal_y'])
want = {'modal': over.get('modal', 'hybrid'), 'objective': over.get('objective', 'energy')}
print(sx, sy, gx, gy, math.atan2(gy - sy, gx - sx), want['modal'], want['objective'])
PY
  ) || exit 1
  read -r SX SY GX GY SYAW WANT_MODAL WANT_OBJ <<< "$POSE"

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
  timeout 60 ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
    "{goal: {header: {frame_id: map}, pose: {position: {x: $GX, y: $GY}, orientation: {w: 1.0}}}, planner_id: GridBased, use_start: false}" \
    > /dev/null 2>&1
  kill $PS $T1 $T2 2>/dev/null; sleep 1; kill -9 $PS $T1 $T2 2>/dev/null

  python3 - "$LOG" "$W" "$SET" "$M" "$WANT_MODAL" "$WANT_OBJ" <<'PY' | tee -a "$OUT" > /dev/null
import re, sys
txt = open(sys.argv[1], errors="replace").read()
w, s, m, want_modal, want_obj = sys.argv[2:7]
blank = [''] * 13
cfg = re.search(r"설정 완료: modal=(\S+), objective=(\S+),", txt)
if not cfg:
    print('\t'.join([w, s, m, '플래너가 안 떴다'] + blank + ['', '', '', '']))
    sys.exit()
modal, obj = cfg.groups()
if (modal, obj) != (want_modal, want_obj):
    print('\t'.join([w, s, m, f'설정 불일치 (원한 것 {want_modal}/{want_obj})'] + blank + [modal, obj, '', '']))
    sys.exit()
plan = re.search(
    r"경로 생성: C=([\d.]+) \(E=([\d.]+)Wh T=([\d.]+)s 전환=(\d+) 여유비용=([\d.]+)\) \| "
    r"(\d+) 노드 확장, \d+ 점, ([\d.]+)s \|.*?\| "
    r"지상 ([\d.]+) m \(([\d.]+)Wh\) 비행 ([\d.]+) m \(([\d.]+)Wh\) 수직 ([\d.]+) m 전환에너지 ([\d.]+)Wh"
    r"(?: 턱 (\d+) 회 \(([\d.]+)Wh\))?", txt)
if not plan:
    fail = re.search(r"경로를 찾지 못했다 \(([^,]+), (\d+) 노드", txt)
    why = fail.group(1) if fail else '로그에 결과 없음'
    row = [w, s, m, {'해 없음': '경로 없음'}.get(why, why)] + blank
    if fail:
        row[4 + 11] = fail.group(2)
    print('\t'.join(row + [modal, obj, '', '']))
    sys.exit()
C, E, T, sw, clr, nexp, dt, dg, eg, da, ea, dv, es, nstep, estep = plan.groups()
print('\t'.join([w, s, m, '성공', E, T, sw, dg, da, dv, eg, ea, es, C, clr, nexp, dt, modal, obj,
                 nstep or '0', estep or '0']))
PY
  tail -1 "$OUT" | awk -F'\t' '{printf "  %-18s %-19s %-10s E=%-7s T=%-6s 전환=%-2s 지상=%-6s 비행=%-6s (%s s)\n", $1, $3, $4, $5, $6, $7, $8, $9, $17}'
  cp "$LOG" "$REPO/dumps/methods_${STAMP}_${W}_${M}.log" 2>/dev/null
done; done
rm -rf "$WORK"

# 표 + JSON
python3 - "$OUT" "$REPO" "$SET" <<'PY'
import csv, json, sys
from pathlib import Path
path, repo, setname = sys.argv[1], Path(sys.argv[2]), sys.argv[3]
rows = list(csv.DictReader(open(path), delimiter='\t'))
num = ('E_Wh', 'T_s', '전환', '지상_m', '비행_m', '수직_m', 'E지상_Wh', 'E비행_Wh', 'E전환_Wh',
       '목적값', '여유비용', '확장_노드', '계획_s', '턱_회', 'E턱_Wh')
for r in rows:
    for k in num:
        r[k] = float(r[k]) if r[k] not in ('', None) else None

# 비교용 에너지 — 모든 방식에 같은 식 (지면효과 배수 없음). Gazebo 실행 기록에 매기는
# 에너지(drobot_experiments/executed_energy.py)와 같은 식이라 계획과 실행을 그대로 견줄 수 있다.
# 플래너 로그의 E 는 스무딩 여부에 따라 지면효과 배수가 붙기도 빠지기도 해서 (상자 하나에
# 0.09 Wh 쯤) 방식끼리 견주는 데 쓰지 않는다.
coeff = None
try:
    sys.path.insert(0, str(repo / 'src/drobot_experiments/drobot_experiments'))
    import executed_energy
    coeff = executed_energy.load_coefficients(
        setname, repo / 'src/drobot_hybrid_planner/config')
except Exception as ex:          # noqa: BLE001
    print(f'[주의] 비교용 에너지를 계산하지 못했다 ({ex}) — 플래너 로그의 E 를 쓴다', file=sys.stderr)
for r in rows:
    r['길이3D_m'] = r['E비교_Wh'] = None
    r['비고'] = ''
    if r['결과'] != '성공':
        continue
    r['길이3D_m'] = round(r['지상_m'] + r['비행_m'] + r['수직_m'], 3)
    if coeff is not None:
        hops = r['전환'] / 2.0
        r['E비교_Wh'] = round(
            coeff.ground_wh_per_m * r['지상_m'] + coeff.air_wh_per_m * r['비행_m']
            + hops * (coeff.takeoff_wh + coeff.landing_wh) + coeff.wh_per_altitude_m * r['수직_m']
            + (r['E턱_Wh'] or 0.0), 4)           # 낮은 턱을 밟고 올라선 값 (세트의 step_over, 플래너가 센 그대로)
    else:
        r['E비교_Wh'] = r['E_Wh']

# 최단거리 판정이 경계에 걸린 맵을 표시한다. 탐색은 8 방향 격자에서 최적이라 비스듬한 우회가
# 실제보다 길게 재어진다. 같은 맵에서 다른 방식이 낸 (스무딩한) 경로가 최단거리 방식의 것보다
# 짧으면, 최단거리 방식의 '넘어가기' 는 격자 오차가 고른 것이다 — 그 맵은 최단거리와의
# 비교 근거로 쓰면 안 된다.
by = {}
for r in rows:
    by.setdefault(r['월드'], {})[r['방식']] = r
marginal = []
for w, d in by.items():
    s = d.get('shortest_hybrid')
    if not s or s['결과'] != '성공':
        continue
    others = [(m, d[m]['길이3D_m']) for m in ('proposed', 'rover_only')
              if m in d and d[m]['결과'] == '성공']
    if not others:
        continue
    m, best = min(others, key=lambda x: x[1])
    if best < s['길이3D_m'] - 0.02:
        s['비고'] = f'경계 — {m} 의 경로가 더 짧다 ({best:.2f} m < {s["길이3D_m"]:.2f} m)'
        marginal.append(w)
    else:
        s['비고'] = f'다른 방식보다 {best - s["길이3D_m"]:.2f} m 짧다' if best > s['길이3D_m'] + 0.02 else ''

cols = list(rows[0].keys()) if rows else []
with open(path, 'w', newline='') as f:
    wr = csv.DictWriter(f, fieldnames=cols, delimiter='\t')
    wr.writeheader()
    for r in rows:
        wr.writerow({k: ('' if v is None else v) for k, v in r.items()})
json.dump(rows, open(path[:-4] + '.json', 'w'), ensure_ascii=False, indent=1)

worlds = list(dict.fromkeys(r['월드'] for r in rows))
print()
print(f"에너지 세트 {rows[0]['세트']} — 실제 플래너(C++) 단독 실행. E 는 모든 방식에 같은 식으로 매긴 값" if rows else '결과 없음')
for w in worlds:
    print(f'\n{w}')
    print(f"  {'방식':<17}{'결과':<9}{'E Wh':>7}{'T s':>8}{'전환':>4}{'지상 m':>8}{'비행 m':>8}{'길이3D m':>9}{'턱':>4}  비고")
    for r in rows:
        if r['월드'] != w:
            continue
        if r['결과'] != '성공':
            print(f"  {r['방식']:<17}{r['결과']}")
            continue
        print(f"  {r['방식']:<17}{r['결과']:<9}{r['E비교_Wh']:>7.2f}{r['T_s']:>8.1f}{int(r['전환']):>4d}"
              f"{r['지상_m']:>8.2f}{r['비행_m']:>8.2f}{r['길이3D_m']:>9.2f}{int(r['턱_회'] or 0):>4d}  {r['비고']}")
if marginal:
    print(f"\n[주의] 최단거리 판정이 경계에 걸린 맵: {', '.join(marginal)}")
    print('       이 맵들에서 shortest_hybrid 가 넘어간 것은 격자 오차 때문이다. 최단거리와의 비교 근거로 쓰지 말 것.')
print(f'\n저장: {path} · {path[:-4]}.json · 로그 dumps/methods_*_<월드>_<방식>.log')
PY
