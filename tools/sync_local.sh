#!/usr/bin/env bash
# sync.sh 의 run · stop 을 이 머신에서 바로 한다 — ROS 를 직접 설치한 노트북용 (Docker · ssh 없음).
#
# 왜 따로 있나
#     sync.sh 는 맥에서 원격 데스크탑의 Docker 컨테이너(drobot_ros2)로 ssh 해서 돌린다.
#     ROS 가 이 머신에 바로 깔려 있으면 그 경로가 없어 tools/run_batch.py 를 쓸 수 없었다.
#     run_batch.py 는 sync 스크립트의 'run <월드> <방식>' 과 'stop' 만 부르므로 같은 두 명령을 둔다.
#     순서 · 환경 변수 · 결과 JSON 은 sync.sh 의 do_run 과 같다 (바꾸면 둘 다 고칠 것).
#
# 사용 (저장소 루트에서, 빌드와 source 는 미리)
#     tools/run_batch.py --sync tools/sync_local.sh --worlds scn_loop --energy estimated_v1 --repeats 10
#     tools/sync_local.sh run scn_loop proposed      # 한 번만
#     tools/sync_local.sh stop
#
# 주의 — stop 은 이 머신의 시뮬 · Nav2 · 모드 관리자 프로세스를 이름으로 전부 죽인다 (sync.sh 와 같은 목록).
#     직접 띄워 둔 시뮬이 있으면 같이 꺼진다. 배치 중에는 다른 시뮬을 띄우지 말 것.
#
# 받는 환경 변수 (sync.sh 와 같다)
#     DROBOT_ENERGY · DROBOT_LAUNCH_ARGS · DROBOT_RUN_JSON · DROBOT_RUN_SUMMARY · DROBOT_RUN_TIMEOUT
#     DROBOT_RUN_GOAL · DROBOT_FLIGHT_BACKEND · DROBOT_MM_ARGS
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"

# ROS setup 스크립트는 정의 안 된 변수를 읽는다
ros_env() {
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "$REPO/install/setup.bash"
  set -u
}

# sync.sh stop_sim 과 같은 목록 + scan_range_bias (2026-12-01). 이 스크립트의 명령줄에는 이 문자열이
# 없으므로 pkill 이 자기 자신을 죽이지 않는다 (RUN 4-4).
KILL_PATTERN='gz sim|ruby.*gz|rviz2|bridge_node|ros_gz|slam_toolbox|ekf_node|ros2 launch|robot_state_pub|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|lifecycle_manager|waypoint_follower|smoother_server|map_server|amcl|component_container|mode_manager|record_run|transform_manager|mode_switch_executor|static_transform_publisher|start_goal_markers|energy_logger|scan_range_bias'

stop_sim() {
  echo "==> 시뮬레이션 종료"
  pkill -9 -f "$KILL_PATTERN" 2>/dev/null || true
  sleep 2
}

do_run() {
  local world="$1" planner="${2:-proposed}"
  local energy="${DROBOT_ENERGY:-default}"
  local launch_args="${DROBOT_LAUNCH_ARGS:-}"
  local dest="${DROBOT_RUN_JSON:-$REPO/benchmark/results/sim_${world}_${energy}.json}"
  local flight_backend="${DROBOT_FLIGHT_BACKEND:-}"
  case "$flight_backend" in
    ""|sim|gz_multicopter) ;;
    *) echo "오류: DROBOT_FLIGHT_BACKEND 는 sim 또는 gz_multicopter 다 ($flight_backend)" >&2; return 1 ;;
  esac
  [ -f "src/drobot_description/worlds/$world.sdf" ] || { echo "오류: 월드가 없다 ($world)" >&2; return 1; }

  ros_env
  stop_sim

  echo "==> 시뮬레이션: world=$world planner=$planner energy=$energy${launch_args:+ args=[$launch_args]}"
  # shellcheck disable=SC2086
  nohup ros2 launch drobot_bringup navigation.launch.py \
    world:="$world" planner:="$planner" energy:="$energy" robot_model:=mesh \
    use_rviz:=false gz_gui:=false $launch_args > "$REPO/sim.log" 2>&1 &

  echo "==> Nav2 기동 대기 (bt_navigator active 까지, 최대 120초)"
  local ok=1
  for _ in $(seq 1 24); do
    if ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q '^active'; then ok=0; break; fi
    sleep 5
  done
  if [ "$ok" != 0 ]; then
    echo "!! bt_navigator 가 active 가 아니다 — Nav2 기동 실패. sim.log 를 볼 것" >&2
    stop_sim
    return 1
  fi

  echo "==> transform_manager 기동"
  nohup ros2 run drobot_controller transform_manager > /tmp/transform_manager.log 2>&1 &

  local mm_args="${DROBOT_MM_ARGS:-}"
  case " $launch_args " in
    *" slam:=false "*) mm_args="$mm_args -p pause_slam_during_flight:=false" ;;
  esac
  local variant_mm
  if ! variant_mm=$(python3 tools/planner_variant.py mm-args "$planner"); then
    echo "!! 방식 '$planner' 의 mode_manager 값을 읽지 못했다 (tools/planner_variant.py)" >&2
    stop_sim
    return 1
  fi
  [ -n "$flight_backend" ] && variant_mm="$variant_mm -p backend:=$flight_backend"
  mm_args="$(printf '%s %s' "$variant_mm" "$mm_args" | tr -s ' ')"
  mm_args="${mm_args# }"; mm_args="${mm_args% }"
  echo "==> mode_manager 기동${mm_args:+ ($mm_args)}"
  # shellcheck disable=SC2086
  nohup ros2 run drobot_mode_manager mode_manager --ros-args \
    --params-file "$REPO/src/drobot_mode_manager/config/mode_switch_params.yaml" \
    -p use_sim_time:=true -p world:="$world" $mm_args > "$REPO/mode_manager.log" 2>&1 &

  case " $mm_args " in
    *"backend:=gz_multicopter "*)
      echo "==> energy_logger 기동 (air_source:=rotor_sim — 로터 전력 기록)"
      nohup ros2 run drobot_energy_model energy_logger --ros-args \
        --params-file "$REPO/src/drobot_energy_model/config/reference_power.yaml" \
        -p use_sim_time:=true -p air_source:=rotor_sim \
        -p raw_log_enabled:=false -p data_root:=/tmp/energy_logger > /tmp/energy_logger.log 2>&1 & ;;
  esac

  local extra=()
  [ -n "${DROBOT_RUN_GOAL:-}" ] && read -r -a g <<< "$DROBOT_RUN_GOAL" && extra+=(--goal "${g[@]}")
  [ -n "${DROBOT_RUN_TIMEOUT:-}" ] && extra+=(--timeout "$DROBOT_RUN_TIMEOUT")
  # 요약 CSV — 안 주면 팀 기록(data/trial_summary.csv), 빈 값이면 남기지 않는다
  if [ -n "${DROBOT_RUN_SUMMARY+x}" ]; then
    extra+=(--summary "$DROBOT_RUN_SUMMARY")
  else
    extra+=(--summary "$REPO/data/trial_summary.csv")
  fi

  echo "==> 목표 전송 + 궤적 기록: $world (플래너 $planner · 에너지 세트 $energy)"
  mkdir -p "$(dirname "$dest")"
  rm -f "$dest"
  python3 src/drobot_experiments/drobot_experiments/record_run.py \
    --world "$world" --planner "$planner" --out "$dest" --energy "$energy" "${extra[@]}" || true

  if [ ! -s "$dest" ]; then
    echo "!! 결과 JSON 이 없다 — record_run 이 기록하지 못했다. 위 출력을 볼 것" >&2
    stop_sim
    return 1
  fi
  echo "    ${dest#"$REPO"/}"
  stop_sim
}

case "${1:-}" in
  run)  [ -n "${2:-}" ] || { echo "사용: $0 run <월드> [방식]" >&2; exit 2; }
        do_run "$2" "${3:-proposed}" ;;
  stop) stop_sim ;;
  *)    echo "사용: $0 run <월드> [방식] | stop  (빌드는 colcon 으로 직접)" >&2; exit 2 ;;
esac
