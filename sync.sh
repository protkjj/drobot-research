#!/usr/bin/env bash
# 랩실 데스크탑으로 코드 동기화
#
# macOS에서 작성한 코드를 ROS2가 있는 원격 머신으로 보낸다.
# 빌드 산출물(build/install/log)은 원격 것을 그대로 두므로
# 매번 전체 재빌드가 일어나지 않는다.
#
# 사용법
#   ./sync.sh              동기화만
#   ./sync.sh build        동기화 + 빌드
#   ./sync.sh test         동기화 + 빌드 + 테스트
#   ./sync.sh watch        파일이 바뀔 때마다 자동 동기화 (Ctrl+C로 중지)
#   ./sync.sh sim [world] [planner]   시뮬레이션 실행 (기본: medium_open proposed)
#   ./sync.sh run <world> [planner]   시뮬레이션 + 목표 전송 + 궤적 기록 (포스터용)
#       planner: proposed | rover_only | drone_only | shortest_hybrid | smac2d
#                비교 대상(rover_only 등)은 proposed 와 같은 플래너에 제한만 건 것이다 (RUN 3-F)
#       DROBOT_ENERGY=derived ./sync.sh run medium_open   <- 비행이 선택되는 세트
#       DROBOT_ENERGY=estimated_v1 DROBOT_LAUNCH_ARGS="use_prior_map:=true slam:=false" \
#         ./sync.sh run scn_mixed                         <- 추정 에너지 세트 + 상황별 맵 (RUN 3-D)
#       DROBOT_FLIGHT_BACKEND=gz_multicopter   비행 구간을 가상 로터로 실제로 난다 (물리 비행, RUN 3-G).
#                                  안 주면 운동학 재생(sim). 로터 전력도 같이 잰다 (energy_logger)
#       DROBOT_RUN_JSON=<경로>     결과 JSON 을 둘 곳 (기본 benchmark/results/sim_<월드>_<세트>.json)
#       DROBOT_RUN_SUMMARY=<경로>  요약 한 줄을 덧붙일 CSV (기본 data/trial_summary.csv, 빈 값이면 안 씀)
#       같은 조합을 여러 번 돌리고 집계하려면 tools/run_batch.py (RUN 3-E)
#   ./sync.sh stop         시뮬레이션 종료
#
# 주의: 빌드와 시뮬레이션을 동시에 돌리지 않는다.
#       Gazebo + RViz + GPU 렌더링에 colcon 병렬 컴파일이 겹치면
#       머신이 응답하지 않는다 (build/test 는 자동으로 시뮬레이션을 끈다).

set -euo pipefail

# 머신이 두 대다 — 환경변수로 바꿀 수 있게 둔다.
#   detop       집 데스크탑, RTX 5070 Ti, 저장소가 ~/Desktop/drobot-research
#   vail-detop  랩실 데스크탑, RTX 3070 Ti, 저장소가 ~/drobot-research
# 예:  DROBOT_REMOTE=vail-detop DROBOT_REMOTE_DIR='~/drobot-research' ./sync.sh build
REMOTE="${DROBOT_REMOTE:-detop}"
REMOTE_DIR="${DROBOT_REMOTE_DIR:-~/Desktop/drobot-research}"
LOCAL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/"

# --delete 를 기본에서 뺐다.
#   원래는 파일 이름을 바꿨을 때 원격에 옛 파일이 남는 걸 막으려고 썼다.
#   그런데 머신마다 고유 파일이 생기면서 그것들을 지워버렸다 —
#   데탑의 documents/, base_map_h*.npz, start_goal_markers.py 가 실제로 삭제됐다
#   (git 에서 복구했다). 두 머신을 오가며 쓰는 이상 --delete 는 위험하다.
#
#   이름 변경 뒤 옛 파일을 치워야 하면 명시적으로:
#       DROBOT_RSYNC_DELETE=1 ./sync.sh
#   이 경우 원격 고유 파일이 지워지므로 git 상태를 먼저 확인할 것.
# macOS 기본 rsync 는 2.6.9(2006년)라 최신 옵션을 모른다.
# --info=stats1 대신 --stats 를 쓴다 (구버전에도 있는 옵션).
RSYNC_DELETE=""
[ -n "${DROBOT_RSYNC_DELETE:-}" ] && RSYNC_DELETE="--delete"

RSYNC_OPTS=(
  -az $RSYNC_DELETE --stats
  --exclude='.git'
  --exclude='build' --exclude='install' --exclude='log'
  --exclude='__pycache__' --exclude='*.pyc'
  --exclude='.DS_Store' --exclude='.vscode'
  --exclude='benchmark/results/*.json'   # 용량 큰 원자료는 로컬에만
  # Git LFS 자산은 원격에서만 받는다 (git lfs pull).
  # 로컬이 포인터(130B) 상태면 동기화할 때 원격의 실제 파일을 덮어써 버린다.
  # 실제로 이것 때문에 Gazebo 가 "Error parsing XML" 로 죽었다.
  --exclude='src/drobot_description/models/'
  --exclude='src/drobot_description/meshes/'
  #
  # worlds/ 는 제외하지 않는다 (2026-10-01).
  #   월드는 git 에 실파일로 들어 있고(5~14KB) 자주 고친다. 제외해 두면
  #   맥북에서 월드를 고쳐 푸시해도 원격에 반영되지 않아, 고친 걸 시험한 게
  #   아닌데 "안 고쳐졌다" 고 판단하게 된다. 실제로 ogre2 수정이 그렇게 묻혔다.
  #   대신 아래 check_lfs_pointers() 가 포인터 상태면 동기화를 막는다.
)

# 빌드 대상. C++ 는 컴파일이 필요하고, Python 패키지도 한 번은 빌드해야
# setup.py 의 entry_points 가 등록돼 ros2 run 으로 불린다
# (--symlink-install 이라 이후 코드 수정은 재빌드 없이 반영된다).
#
# bringup·description 이 빠져 있어 런치/URDF 를 고쳐도 설치본에 반영되지
# 않은 채로 시뮬을 돌린 적이 있다 (2026-10-01). 그러면 고친 걸 시험한 게
# 아닌데 '안 고쳐졌다' 고 판단하게 된다. 그래서 둘 다 목록에 넣는다.
#
# nav2_plugins·controller 도 넣는다 (2026-11-29). nav2 params 가
# drobot_nav2_plugins 의 ModeAwareController·ModeAwareProgressChecker 를 쓰고,
# 변신 노드(transform_manager)는 drobot_controller 에 있다. 빠져 있으면 빌드는
# 조용히 성공하고 시뮬에서 controller_server 가 플러그인을 못 찾는다 (RUN 3-C).
# 아는 플래너(방식). src/drobot_bringup/config/planner_variants.yaml 의 methods + smac2d 와
# 같아야 한다 (test_param_consistency.py 가 본다). 이 스크립트를 돌리는 쪽에는 PyYAML 이
# 없을 수 있어 목록을 여기에도 둔다.
KNOWN_PLANNERS="smac2d proposed rover_only drone_only shortest_hybrid"

PKGS="drobot_msgs drobot_hybrid_planner drobot_costmap_2_5d drobot_nav2_plugins \
drobot_mode_manager drobot_experiments drobot_energy_model \
drobot_bringup drobot_description drobot_controller"

check_lfs_pointers() {
  # LFS 포인터를 원격으로 밀면 원격의 실제 파일이 날아간다.
  # 동기화 대상 중 포인터가 섞여 있으면 멈춘다.
  local found=0
  while IFS= read -r f; do
    if head -c 40 "$f" 2>/dev/null | grep -q "version https://git-lfs"; then
      echo "오류: LFS 포인터 상태의 파일이 있다 — $f" >&2
      found=1
    fi
  done < <(find "$LOCAL_DIR/src/drobot_description/worlds" -name '*.sdf' 2>/dev/null)

  if [ "$found" != 0 ]; then
    echo "" >&2
    echo "동기화하면 원격의 실제 월드 파일을 포인터로 덮어쓴다. 먼저 받아올 것:" >&2
    echo "  git lfs pull" >&2
    return 1
  fi
  return 0
}

do_sync() {
  check_lfs_pointers || return 1
  echo "==> 동기화: $LOCAL_DIR -> $REMOTE:$REMOTE_DIR"
  rsync "${RSYNC_OPTS[@]}" "$LOCAL_DIR" "$REMOTE:$REMOTE_DIR"
}

ensure_container() {
  # 컨테이너가 안 떠 있으면 띄운다.
  #
  # 호스트를 재부팅하면 drobot_ros2 가 Exited 로 남고 자동 시작되지 않는다.
  # 그 상태로 sync.sh sim 을 돌리면 docker exec 가
  #   Error response from daemon: container ... is not running
  # 만 뱉고 끝나서 원인을 알기 어렵다. 미리 확인해 띄운다.
  #
  # compose 가 UID/GID/DISPLAY 를 참조하므로 같이 넘긴다.
  # (UID 는 bash 에서 readonly 라 export 하지 않고 compose 에 직접 준다)
  if ssh "$REMOTE" "docker ps --format '{{.Names}}' | grep -qx drobot_ros2"; then
    return 0
  fi
  echo "==> 컨테이너가 꺼져 있다 — 기동한다"
  ssh "$REMOTE" "cd $REMOTE_DIR/docker && \
    UID=\$(id -u) GID=\$(id -g) DISPLAY=\${DISPLAY:-:0} \
    docker compose up -d ros2 2>&1 | tail -2"
  sleep 3
  ssh "$REMOTE" "docker ps --format '{{.Names}}\t{{.Status}}' | grep drobot_ros2" \
    || { echo "!! 컨테이너 기동 실패" >&2; return 1; }
}

stop_sim() {
  # 빌드 전에 시뮬레이션을 반드시 끈다.
  #
  # 프로세스 목록이 긴 이유: 예전엔 'nav2' 로 잡으려 했는데 실제 프로세스
  # 이름은 controller_server, planner_server, bridge_node 라서 하나도 안 죽었다.
  # 그 결과 실행할 때마다 잔재가 쌓였고, ros_gz_bridge 가 2개 공존하면서
  # /clock 을 이중 발행해 시간이 앞뒤로 튀었다.
  #   Detected jump back in time. Clearing TF buffer.
  # 전 노드에서 이게 반복되면 TF 조회가 계속 실패하고, lifecycle manager 가
  # bt_navigator / planner_server 를 inactive 로 떨어뜨려 목표가 거부된다.
  # mode_manager·record_run 도 끈다 — 런치 밖에서 따로 띄우는 노드라 예전엔 남았고,
  # 다음 실행에서 관리자가 둘이 되어 /mode_state 와 순간이동이 엇갈렸다 (2026-10-02).
  # start_goal_markers·static_transform_publisher·transform_manager·mode_switch_executor
  # 도 끈다 (2026-11-29). 'ros2 launch' 를 -9 로 죽이면 자식 노드는 따라 죽지 않아서,
  # 목록에 없던 start_goal_markers 가 띄울 때마다 하나씩 남았다 (9 번 띄워 7 개).
  # slam:=false 의 map->odom 항등 TF 가 남으면 다음 SLAM 실행에 섞인다.
  # energy_logger 도 끈다 (2026-11-30) — 물리 비행 실행에서 띄운다 (do_run). 남으면 다음 실행의
  # /battery_state 에 지난 실행의 소모량이 이어진다.
  # Gazebo(server+gui) + RViz + GPU 렌더링에 colcon 병렬 컴파일이 겹치면
  # 머신이 응답하지 않게 된다 (실제로 SSH 가 끊긴 적이 있다).
  echo "==> 시뮬레이션 종료 (빌드와 동시 실행 금지)"
  ssh "$REMOTE" "docker exec drobot_ros2 bash -c \
    \"pkill -9 -f 'gz sim|ruby.*gz|rviz2|bridge_node|ros_gz|slam_toolbox|ekf_node|ros2 launch|robot_state_pub|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|lifecycle_manager|waypoint_follower|smoother_server|map_server|amcl|component_container|mode_manager|record_run|transform_manager|mode_switch_executor|static_transform_publisher|start_goal_markers|energy_logger|scan_range_bias' 2>/dev/null\" || true"
  sleep 2
}

do_build() {
  ensure_container || return 1
  stop_sim
  echo "==> 원격 빌드 ($PKGS)"
  # 병렬 작업 수를 제한한다. 랩실 데스크탑은 공용이라
  # 16코어를 전부 쓰면 다른 작업이 멈춘다.
  ssh -t "$REMOTE" "cd $REMOTE_DIR && \
    docker exec -u \$(id -u):\$(id -g) drobot_ros2 bash -lc '
      cd /app && source /opt/ros/jazzy/setup.bash && source install/setup.bash 2>/dev/null
      MAKEFLAGS=-j6 colcon build --symlink-install --parallel-workers 3 \
        --packages-select $PKGS --event-handlers console_direct+
    '"
}

do_test() {
  ensure_container || return 1
  echo "==> 원격 테스트 (Python<->C++ 동등성)"
  ssh -t "$REMOTE" "docker exec -u \$(id -u):\$(id -g) drobot_ros2 bash -lc '
      cd /app && source /opt/ros/jazzy/setup.bash && source install/setup.bash
      colcon test --parallel-workers 2 --packages-select drobot_hybrid_planner \
        --event-handlers console_direct+
      colcon test-result --verbose
    '"
}

check_sim_args() {
  local world="$1" planner="$2" mode="$3"
  local ok=0

  case "$world" in
    -*) echo "오류: 월드 이름에 플래그가 들어왔다 ('$world')." >&2; ok=1 ;;
  esac
  # 모르는 이름은 멈춘다. 예전에는 경고만 하고 넘겼는데, launch 가 proposed 가 아닌 이름을
  # 전부 SMAC 2D 로 돌려서 '로버 only 로 적힌 SMAC 실행' 이 나올 수 있었다 (2026-11-29).
  case "$planner" in
    -*|"") echo "오류: 플래너 이름이 이상하다 ('$planner')." >&2; ok=1 ;;
    *)
      case " $KNOWN_PLANNERS " in
        *" $planner "*) ;;
        *) echo "오류: 모르는 플래너 '$planner' (아는 것: $KNOWN_PLANNERS)" >&2; ok=1 ;;
      esac ;;
  esac
  case "$mode" in
    headless|gui) ;;
    *) echo "오류: mode 는 headless 또는 gui 여야 한다 ('$mode')." >&2; ok=1 ;;
  esac

  # 월드 파일이 로컬에 있는지 본다 (rsync 제외 대상이라 없을 수도 있다)
  local wd="$LOCAL_DIR/src/drobot_description/worlds"
  # ls 에 여러 경로를 주면 하나라도 없을 때 실패한다 — 있는지 하나씩 본다
  local found=0
  if [ -d "$wd" ]; then
    for cand in "$wd/$world.sdf" "$wd"/*/"$world.sdf"; do
      [ -f "$cand" ] && found=1 && break
    done
  fi
  if [ "$ok" = 0 ] && [ -d "$wd" ] && [ "$found" = 0 ]; then
    echo "경고: 로컬에 $world.sdf 가 없다 (원격에는 있을 수 있음)" >&2
    echo "      있는 월드: $(ls "$wd"/*.sdf 2>/dev/null | xargs -n1 basename 2>/dev/null | sed 's/.sdf$//' | tr '\n' ' ')" >&2
  fi

  if [ "$ok" != 0 ]; then
    echo "" >&2
    echo "사용법: ./sync.sh sim <world> <planner> [gui]" >&2
    echo "  에너지 세트는 환경변수다:  DROBOT_ENERGY=derived ./sync.sh sim base_map_h0.5 proposed" >&2
    return 1
  fi
  return 0
}

do_sim() {
  # 시뮬레이션은 빌드가 끝난 뒤에만 띄운다.
  #
  # 기본은 headless 다. RViz + Gazebo GUI 가 X 서버와 GPU 를 점유하면
  # 원격 데스크톱(RustDesk)의 화면 입력이 먹통이 되고 SSH 도 끊긴다.
  # 실제로 두 번 그렇게 머신이 마비됐다.
  # 화면으로 봐야 할 때만 gui 를 붙인다: ./sync.sh sim <world> <planner> gui
  local world="${2:-medium_open}"
  local planner="${3:-proposed}"
  local mode="${4:-headless}"

  # 인자는 위치 기반이다. 플래그를 주면 그게 월드 이름으로 들어가
  # Gazebo 가 없는 월드를 열려다 조용히 실패한다 — 실제로 한 번 겪었다
  # (world=--world 로 들어가 30분을 날렸다). 여기서 막는다.
  check_sim_args "$world" "$planner" "$mode" || return 1
  ensure_container || return 1
  local energy="${DROBOT_ENERGY:-default}"   # default | derived | estimated_v0 | estimated_v1 (§energy 인자)
  # Gazebo 가 멈출 때 원인을 보려면 켠다. 로그가 길어져 기본은 꺼둔다.
  #   DROBOT_GZ_VERBOSE=1 ./sync.sh sim base_map_h0.5 proposed
  local gzv="${DROBOT_GZ_VERBOSE:+gz_verbose:=true}"
  # 추가 launch 인자 (2026-11-29). 비행 실험에는 정답 높이맵(use_prior_map)과 SLAM 끄기(slam)가
  # 필요한데 위치 인자에는 자리가 없어, 이 스크립트를 거치지 않고 직접 launch 하게 됐다.
  #   DROBOT_LAUNCH_ARGS="use_prior_map:=true slam:=false" ./sync.sh sim scn_mixed proposed
  local extra_launch="${DROBOT_LAUNCH_ARGS:-}"
  case "$extra_launch" in
    *\'*|*\"*) echo "오류: DROBOT_LAUNCH_ARGS 에 따옴표를 넣을 수 없다 ($extra_launch)" >&2; return 1 ;;
  esac

  local gui_args=""
  local disp="-e DISPLAY=:0"
  if [ "$mode" != "gui" ]; then
    # Gazebo 서버만 띄우고 GUI 와 RViz 는 끈다
    gui_args="use_rviz:=false gz_gui:=false"
    disp=""
  fi

  echo "==> 시뮬레이션: world=$world planner=$planner energy=$energy mode=$mode${extra_launch:+ args=[$extra_launch]}"
  # 시뮬레이션만은 -u 없이(컨테이너 기본 사용자 = root) 띄운다.
  #
  # 왜: -u \$(id -u):\$(id -g) 로 띄우면 Gazebo 가 로봇 스폰 직후
  # ogre 렌더 컨텍스트 초기화에서 멈춘다 (/clock 부터 모든 토픽이 0).
  # root 로 띄우면 같은 명령이 매번 성공한다 (3/3 vs 전부 실패).
  # 그룹(video 44, render 992)·/dev/dri 권한·HOME 은 모두 정상인데도
  # 그렇다. 메커니즘은 미규명이고 A 트랙 과제로 남긴다. 2026-10-01.
  #
  # 빌드는 그대로 -u 를 쓴다 — 산출물이 root 소유가 되면 안 된다.
  ssh "$REMOTE" "docker exec $disp drobot_ros2 bash -lc '
      cd /app && source /opt/ros/jazzy/setup.bash && source install/setup.bash
      nohup ros2 launch drobot_bringup navigation.launch.py \
        world:=$world planner:=$planner energy:=$energy robot_model:=mesh $gui_args $gzv $extra_launch \
        > /app/sim.log 2>&1 &
      sleep 1
      # 로그가 root 소유로 남으면 호스트에서 지울 수 없다
      chown \$(stat -c %u:%g /app) /app/sim.log 2>/dev/null || true
      echo \"launch 시작 — 로그: $REMOTE_DIR/sim.log\"
    '"
  echo "    확인이 끝나면 반드시: ./sync.sh stop"
}

do_run() {
  # 시뮬레이션을 headless 로 띄우고, 목표를 보내고, 궤적을 받아온다.
  #
  # RViz 를 안 쓰는 이유: GPU·X 서버를 점유해 원격 데스크톱이 먹통이 된다.
  # 대신 /plan · /odom · /mode_switch_points 를 JSON 으로 떠서 가져오고
  # 그림은 macOS 에서 benchmark/plot_sim_run.py 로 그린다.
  local world="${2:-medium_open}"
  local planner="${3:-proposed}"
  local energy="${DROBOT_ENERGY:-default}"
  local json="sim_${world}_${energy}.json"
  # 비교 대상은 이름에 방식을 넣는다 — 같은 월드·세트의 제안 방식 기록을 덮어쓰지 않게.
  [ "$planner" != proposed ] && json="sim_${world}_${planner}_${energy}.json"
  # 재현 실험용 (선택): 목표를 직접 주거나 기록 시간을 늘린다.
  #   DROBOT_RUN_GOAL="1.68 10.33" DROBOT_RUN_TIMEOUT=300 ./sync.sh run base_map_h0.5
  local extra=""
  [ -n "${DROBOT_RUN_GOAL:-}" ] && extra="$extra --goal $DROBOT_RUN_GOAL"
  [ -n "${DROBOT_RUN_TIMEOUT:-}" ] && extra="$extra --timeout $DROBOT_RUN_TIMEOUT"

  # 비행 백엔드 (2026-11-30). 안 주면 mode_switch_params.yaml 의 기본값(sim — 운동학 재생)이다.
  #   DROBOT_FLIGHT_BACKEND=gz_multicopter ./sync.sh run scn_blocked     <- 물리 비행 (RUN 3-G)
  # 시뮬을 띄우기 전에 거른다 — 오타면 조용히 기본값으로 도는 대신 여기서 멈춘다.
  local flight_backend="${DROBOT_FLIGHT_BACKEND:-}"
  case "$flight_backend" in
    ""|sim|gz_multicopter) ;;
    *)
      echo "오류: DROBOT_FLIGHT_BACKEND 는 sim 또는 gz_multicopter 다 ($flight_backend)" >&2
      return 1 ;;
  esac

  # 결과 JSON 을 둘 곳 (이 스크립트를 돌리는 쪽의 경로). 기본은
  # benchmark/results/sim_<월드>_<세트>.json 이고 돌릴 때마다 덮어쓴다.
  # 같은 조합을 여러 번 돌릴 때는(tools/run_batch.py) 실행마다 다른 이름을 준다 —
  # 저장소에 넣어 둔 기록을 덮어쓰지 않게. 이때는 원격의 임시 파일도 이름을 따로 쓰고
  # 회수한 뒤 지운다.
  #   DROBOT_RUN_JSON=dumps/try/blocked_1.json ./sync.sh run scn_blocked
  local dest="$LOCAL_DIR/benchmark/results/$json"
  local keep_remote=1
  if [ -n "${DROBOT_RUN_JSON:-}" ]; then
    dest="$DROBOT_RUN_JSON"
    json="sim_$(basename "$dest")"          # 저장소 루트의 /sim_*.json 은 .gitignore 에 있다
    keep_remote=0
    case "$json" in
      *[!A-Za-z0-9._-]*)
        echo "오류: DROBOT_RUN_JSON 의 파일 이름에는 영숫자와 . _ - 만 쓸 수 있다 ($(basename "$dest"))" >&2
        return 1 ;;
    esac
  fi

  # 요약 한 줄(trial_summary)을 덧붙일 CSV. 컨테이너 안에서 쓰는 경로라 저장소 기준
  # 상대 경로로 준다 (/app = 저장소 루트). 이미 있는 폴더여야 호스트 사용자가 지울 수 있다.
  #   안 주면   data/trial_summary.csv — 팀의 실험 기록이다
  #   경로      그 파일에 (시험 삼아 돌리는 실행을 팀 기록에 섞지 않을 때)
  #   빈 값     남기지 않는다:  DROBOT_RUN_SUMMARY= ./sync.sh run scn_open
  local summary_file=""
  if [ -n "${DROBOT_RUN_SUMMARY+x}" ]; then
    case "$DROBOT_RUN_SUMMARY" in
      *[!A-Za-z0-9._/-]*)
        echo "오류: DROBOT_RUN_SUMMARY 에는 영숫자와 . _ - / 만 쓸 수 있다 ($DROBOT_RUN_SUMMARY)" >&2
        return 1 ;;
    esac
    summary_file="$DROBOT_RUN_SUMMARY"
    # 큰따옴표째 넘긴다 — 빈 값이 빈 인자("")로 가야 record_run 이 '안 씀' 으로 읽는다
    extra="$extra --summary \"$summary_file\""
  fi

  ensure_container || return 1
  stop_sim
  do_sim "" "$world" "$planner" headless

  # bt_navigator 가 실제로 active 가 될 때까지 기다린다 (최대 120초).
  # 예전엔 25초 고정이었는데, 기동이 늦거나 실패하면 inactive 인 채로 목표를 보내
  # 'Action server is inactive. Rejecting the goal.' 로 조용히 거부됐다.
  echo "==> Nav2 기동 대기 (bt_navigator active 까지, 최대 120초)"
  if ! ssh "$REMOTE" "docker exec drobot_ros2 bash -lc '
      source /opt/ros/jazzy/setup.bash
      for i in \$(seq 1 24); do
        ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q ^active && exit 0
        sleep 5
      done
      exit 1
    '"; then
    echo "!! bt_navigator 가 active 가 아니다 — Nav2 기동 실패. sim.log 를 볼 것" >&2
    stop_sim
    return 1
  fi

  # 이착륙을 실제로 수행하려면 mode_manager 가 있어야 한다.
  # 없으면 플래너가 비행을 계획해도 로봇은 이륙점에서 멈춘다.
  # 변신 서비스 — mode_manager 가 이륙 직전·착륙 직후에 부른다 (RUN 3-B). 없어도 비행은 되지만
  # 경고만 내고 암이 로버 자세 그대로 난다. 로그는 컨테이너 안 /tmp/transform_manager.log.
  echo "==> transform_manager 기동"
  ssh "$REMOTE" "docker exec -d drobot_ros2 bash -lc '
      source /opt/ros/jazzy/setup.bash && source /app/install/setup.bash
      ros2 run drobot_controller transform_manager > /tmp/transform_manager.log 2>&1
    '"

  # mode_manager 추가 인자. SLAM 을 끄고 띄웠으면(slam:=false) 비행 중 SLAM 정지도 끈다 —
  # 켜 두면 없는 slam_toolbox 서비스를 부른다 (RUN 3-C).
  local mm_args="${DROBOT_MM_ARGS:-}"
  case " ${DROBOT_LAUNCH_ARGS:-} " in
    *" slam:=false "*) mm_args="$mm_args -p pause_slam_during_flight:=false" ;;
  esac
  # 방식이 mode_manager 값을 바꾸면 그것도 넘긴다 (드론 only: 1 회 비행 거리 한계를 푼다 —
  # 플래너만 풀면 18 m 비행을 계획해도 mode_manager 가 5 m 한계로 거부한다).
  # 표는 config/planner_variants.yaml 한 곳이고 컨테이너 안에서 읽는다. DROBOT_MM_ARGS 가
  # 뒤에 와서 손으로 준 값이 이긴다.
  local variant_mm
  if ! variant_mm=$(ssh "$REMOTE" "docker exec drobot_ros2 python3 /app/tools/planner_variant.py mm-args $planner"); then
    echo "!! 방식 '$planner' 의 mode_manager 값을 읽지 못했다 (tools/planner_variant.py)" >&2
    stop_sim
    return 1
  fi
  # 비행 백엔드는 방식의 값 뒤, DROBOT_MM_ARGS 앞에 둔다 — 손으로 준 -p backend:=... 가 여전히 이긴다.
  [ -n "$flight_backend" ] && variant_mm="$variant_mm -p backend:=$flight_backend"
  mm_args="$(printf '%s %s' "$variant_mm" "$mm_args" | tr -s ' ')"
  mm_args="${mm_args# }"; mm_args="${mm_args% }"

  echo "==> mode_manager 기동${mm_args:+ ($mm_args)}"
  ssh "$REMOTE" "docker exec -d drobot_ros2 bash -lc '
      source /opt/ros/jazzy/setup.bash && source /app/install/setup.bash
      ros2 run drobot_mode_manager mode_manager --ros-args \
        --params-file /app/src/drobot_mode_manager/config/mode_switch_params.yaml \
        -p use_sim_time:=true -p world:=$world $mm_args > /app/mode_manager.log 2>&1
    '"

  # 물리 비행이면 로터 전력도 잰다 (FLIGHT_SIM_PLAN F-4). energy_logger 가 가상 로터의 회전 속도로
  # /energy/air_power 를 내고, mode_manager 와 record_run 이 그것을 적분한다.
  # mm_args 를 보는 이유: 백엔드를 DROBOT_MM_ARGS 로 준 실행에서도 같이 뜨게.
  # raw 로그(100 Hz CSV)는 끄고 출력 폴더는 컨테이너의 /tmp 에 둔다 — 실행마다 data/ 에 폴더가 쌓이지 않게.
  # 로그는 컨테이너 안 /tmp/energy_logger.log.
  case " $mm_args " in
    *"backend:=gz_multicopter "*)
      echo "==> energy_logger 기동 (air_source:=rotor_sim — 로터 전력 기록)"
      ssh "$REMOTE" "docker exec -d drobot_ros2 bash -lc '
          source /opt/ros/jazzy/setup.bash && source /app/install/setup.bash
          ros2 run drobot_energy_model energy_logger --ros-args \
            --params-file /app/src/drobot_energy_model/config/reference_power.yaml \
            -p use_sim_time:=true -p air_source:=rotor_sim \
            -p raw_log_enabled:=false -p data_root:=/tmp/energy_logger > /tmp/energy_logger.log 2>&1
        '" ;;
  esac

  # record_run 도 시뮬과 같은 root 로 띄운다 (RUN 4-9).
  # 예전엔 -u 로 띄웠는데 ROS(DDS)가 다른 사용자끼리 통신하지 못해서
  # 토픽을 하나도 못 받고 목표도 bt_navigator 에 닿지 않았다 (2026-10-02).
  # 결과 파일만 호스트 사용자에게 돌려준다.
  #
  # --energy 로 이 실행의 에너지 세트를 알려 준다 (2026-11-29). JSON 에 남고, 요약의 에너지
  # 세 칸이 그 세트의 계수로 채워진다 — 플래너의 에너지 모델을 실제로 간 궤적에 적용한
  # 모델 값이다 (측정 아님, executed_energy.py).
  # 기록 전에 지난 실행의 임시 파일을 지운다. 남아 있으면 record_run 이 기록에 실패했을 때
  # 지난 결과가 이번 것처럼 회수된다.
  # --planner 로 어느 방식으로 돌렸는지도 넘긴다. 예전에는 넘기지 않아 무엇으로 돌리든
  # 요약의 planner 열에 proposed 로 적혔다.
  echo "==> 목표 전송 + 궤적 기록: $world (플래너 $planner · 에너지 세트 $energy)"
  ssh -t "$REMOTE" "docker exec drobot_ros2 bash -lc '
      cd /app && source /opt/ros/jazzy/setup.bash && source install/setup.bash
      rm -f /app/$json
      python3 src/drobot_experiments/drobot_experiments/record_run.py \
        --world $world --planner $planner --out /app/$json --energy $energy $extra
      chown \$(stat -c %u:%g /app) /app/$json /app/mode_manager.log $summary_file 2>/dev/null || true
    '"

  echo "==> 결과 회수"
  mkdir -p "$(dirname "$dest")"
  if ! rsync -az "$REMOTE:$REMOTE_DIR/$json" "$dest"; then
    # 예전에는 여기서 스크립트가 그대로 죽어 (set -e) 시뮬이 켜진 채 남았다.
    echo "!! 결과 JSON 이 없다 — record_run 이 기록하지 못했다. 위 출력을 볼 것" >&2
    stop_sim
    return 1
  fi
  # 저장소 안이면 저장소 기준 경로로 보여 준다
  local shown="$dest"
  case "$dest" in
    "$LOCAL_DIR"*) shown="${dest#"$LOCAL_DIR"}"; shown="${shown#/}" ;;
  esac
  echo "    $shown"
  if [ "$keep_remote" = 0 ]; then
    ssh "$REMOTE" "rm -f $REMOTE_DIR/$json" || true
  fi

  stop_sim
  echo "==> 그림: python3 benchmark/plot_sim_run.py $shown"
}

case "${1:-sync}" in
  sync)
    do_sync
    ;;
  build)
    do_sync && do_build
    ;;
  test)
    do_sync && do_build && do_test
    ;;
  sim)
    # 빌드 없이 시뮬레이션만 (이미 빌드돼 있을 때)
    ensure_container && stop_sim && do_sim "$@"
    ;;
  run)
    do_sync && do_run "$@"
    ;;
  stop)
    stop_sim
    ;;
  watch)
    # 파일이 바뀔 때마다 자동 동기화.
    # fswatch 가 필요하다:  brew install fswatch
    if ! command -v fswatch >/dev/null 2>&1; then
      echo "fswatch 가 없다. 설치: brew install fswatch" >&2
      exit 1
    fi
    do_sync
    echo "==> 감시 시작 (Ctrl+C로 중지)"
    fswatch -o -r \
      --exclude='\.git' --exclude='build' --exclude='install' \
      --exclude='log' --exclude='__pycache__' \
      "$LOCAL_DIR" | while read -r _; do
      do_sync
    done
    ;;
  *)
    echo "사용법: $0 [sync|build|test|watch|sim <world> <planner>|run <world>|stop]" >&2
    exit 1
    ;;
esac
