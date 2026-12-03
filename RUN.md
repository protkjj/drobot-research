# 시뮬레이션 실행 안내

브랜치 `integration` 기준. 2026-10-02 갱신.

처음 돌리는 사람은 **4. 함정**을 먼저 읽을 것. 오늘 하루를 거기에 썼다.

---

## 0. 준비

```bash
cd ~/Desktop/drobot-research
git fetch origin
git checkout integration
git pull origin integration
```

컨테이너는 `sync.sh` 가 알아서 띄운다. 직접 확인하려면:

```bash
docker ps --filter name=drobot_ros2
```

---

## 1. 빌드

```bash
./sync.sh stop      # 시뮬이 떠 있으면 먼저 끈다 (빌드와 동시 실행 금지)
./sync.sh build
```

**`Summary: 10 packages finished` 를 확인할 것.** 10개가 아니면 반영 안 된 패키지가 있다
(2026-11-29 부터 10개 — `drobot_nav2_plugins`·`drobot_controller` 를 빌드 목록에 넣었다).

---

## 2. 시뮬레이션 기동

```bash
DROBOT_ENERGY=derived ./sync.sh sim base_map_h0.5 proposed
```

인자는 **위치 기반**이다. 플래그로 주면 안 된다.

```
./sync.sh sim <world> <planner> [gui]
  world    base_map_h0.05 | h0.3 | h0.5 | h1 | h1.8 | h2.5
           easy_open | easy_corridor | medium_open | medium_corridor | hard_open | hard_corridor
  planner  proposed (하이브리드 A*) | smac2d (지상 전용 베이스라인)
  gui      붙이면 Gazebo GUI 도 켠다 — 원격 작업 중이면 쓰지 말 것 (4-5 참고)

에너지 세트는 환경변수다:  DROBOT_ENERGY=default | derived
Gazebo 디버그 로그:        DROBOT_GZ_VERBOSE=1
```

**40초 기다린 뒤** 반드시 확인한다. 이걸 건너뛰면 "안 고쳐졌다" 는 잘못된 결론으로 샌다.

```bash
docker exec drobot_ros2 bash -lc '
  source /opt/ros/jazzy/setup.bash && source /app/install/setup.bash
  echo -n "gz 토픽 "; timeout 6 gz topic -l 2>/dev/null | wc -l
  timeout 8 ros2 topic echo /clock --once >/dev/null 2>&1; echo "clock: $?"
  timeout 8 ros2 topic echo /scan  --once --field header >/dev/null 2>&1; echo "scan:  $?"
  ros2 lifecycle get /bt_navigator
  ros2 topic info /clock | grep Publisher
'
```

기대값:

```
gz 토픽 32
clock: 0
scan:  0
active [3]
Publisher count: 1
```

`ros2 action list` 로 `/navigate_to_pose` 가 보이는지만 보면 안 된다 — bt_navigator 가
inactive 여도 액션 이름은 보인다. 그 상태면 RViz 에서 목표를 찍어도
`Action server is inactive. Rejecting the goal.` 로 조용히 거부된다.
`inactive [2]` 면 Nav2 기동이 중간에 실패한 것이다. 고치려 하지 말고 `./sync.sh stop` 후 다시 띄운다.

`gz 토픽 0` 이면 Gazebo 가 멈춘 것이다. 4-1 참고.
`Publisher count` 가 2 이상이면 시뮬이 두 개 떠 있는 것이다. 4-8 참고.

---

## 3. 실험 실행 (C 트랙)

`DROBOT_ENERGY=derived ./sync.sh run base_map_h0.5` 가 아래 셋(시뮬 + mode_manager + record_run)을
한 번에 한다 (재현용: `DROBOT_RUN_GOAL="x y"` 로 목표, `DROBOT_RUN_TIMEOUT=300` 으로 기록 시간).
Nav2 가 active 가 될 때까지 기다리고, 끝나면 결과를 `benchmark/results/` 로 가져오고 끈다.
화면으로 보면서 하려면 아래처럼 터미널을 나눠 직접 띄운다.

### 터미널 2 — 모드 전환 관리자

```bash
docker exec -it drobot_ros2 bash -lc '
  source /opt/ros/jazzy/setup.bash && source /app/install/setup.bash
  ros2 run drobot_mode_manager mode_manager --ros-args \
    --params-file /app/src/drobot_mode_manager/config/mode_switch_params.yaml \
    -p use_sim_time:=true -p world:=base_map_h0.5
'
```

`-p world:=` 를 **월드 이름과 맞출 것**. Gazebo set_pose 서비스 경로에 들어간다.

정상 기동:

```
모드 관리자 시작 — 백엔드 sim · 도달반경 0.35 m · 정지판정 0.05 m/s
서비스 이름 /world/base_map_h0.5/set_pose 를 쓸 수 없다 — gz CLI 로 간다
백엔드 gazebo:hop — 월드 base_map_h0.5 · 모델 drobot
```

CLI 로 떨어지는 건 **정상**이다. 월드 이름에 `.` 이 있으면 ROS 서비스 이름 규칙에
어긋나서 CLI 를 쓴다.

### 터미널 3 — 목표 전송 + 기록

```bash
docker exec -it drobot_ros2 bash -lc '
  source /opt/ros/jazzy/setup.bash && source /app/install/setup.bash
  ros2 run drobot_experiments record_run --world base_map_h0.5 --energy derived \
    --out /app/benchmark/results/sim_run.json
'
```

`--energy` 에는 시뮬을 띄울 때 쓴 에너지 세트 이름을 준다 (`./sync.sh run` 은 `DROBOT_ENERGY` 를
알아서 넘긴다). 안 주면 요약의 에너지 칸이 빈다.

최대 180초. 끝나면 요약이 나온다.

```
계획 경로 N점 · 재계획 N회
주행 궤적 N점 · N초
속도 명령 N개 · 최대 전진 X m/s · 회전만 Y% · 정지 Z%
전환 계획 N점 (계획 N건 중 N건에 전환점 있음)
실제 수행 이륙 N회 · 상태 전이 GROUND -> TAKING_OFF -> ...
비행 백엔드 sim / gz_multicopter (· 시뮬 로터 에너지 X Wh — 물리 비행일 때)
결과 succeeded / aborted / timeout
모델 에너지 [derived] 지상 X Wh (N m) · 비행 Y Wh (N회, N m @ 고도) · 합 Z Wh  (측정 아님)
요약 추가 -> /app/data/trial_summary.csv
```

**계획과 실행은 다르다.** `전환 계획` 은 플래너가 낸 것, `실제 수행` 은
mode_manager 가 한 것이다. 둘이 어긋나면 그 자체가 결과다.

**에너지 칸은 모델 값이다 — 측정이 아니다** (2026-11-29). `trial_summary.csv` 의
`total_energy_wh` · `ground_energy_wh` · `flight_energy_wh` 는 플래너의 에너지 모델
(`energy_params*.yaml`)을 계획이 아니라 **실제로 간 궤적**에 적용한 값이다.

- 지상 = 주행 Wh/m × odom 누적 길이 (비행으로 건너뛴 거리는 뺀다)
- 비행 = 실제로 수행한 비행마다 이륙 + 착륙 + 고도 항 × 2 + 비행 Wh/m × 비행 거리.
  **이륙하지 않았으면 0 이다** — 계획에 비행이 스쳐 갔어도 (예전에는 그 계획값이 찍혔다).
  비행 거리는 운동학 재생에서는 한 번에 뛴 거리, 물리 비행(3-G)에서는 떠 있는 동안 실제로 난 수평 경로의 길이다.
- **기록은 로봇이 지상 모드로 돌아와야 끝난다** (2026-11-30). 물리 비행에서는 로봇이 목표 위에 오는 순간
  Nav2 가 성공을 낸다 — 아직 0.8 m 위에 떠 있는데도. record_run 은 거기서 끝내지 않고 내려와 로버로
  돌아올 때(`/mode_state` 가 GROUND)까지 잇는다. `duration_s` 는 그때까지, Nav2 가 성공을 낸 시각은
  JSON 의 `nav_result_s` 다. 60 s 안에 돌아오지 못하면 결과를 `timeout` 으로 적는다.
- 세트 이름이 없는 옛 기록은 `trial_summary.py <json> --energy <세트>` 로 세트를 알려 주면 계산한다.
  기록만 다시 계산해 보려면 `python3 src/drobot_experiments/drobot_experiments/executed_energy.py <json> --energy <세트>`.
- 계산과 플래너 계획값의 차이는 `executed_energy.py` 머리말에 있다 (ground effect 배수 없음 등).

### 종료

```bash
./sync.sh stop
```

---

## 3-B. 비행 전환 테스트 (계획 → 전환점 → 변신)

플래너가 "여기서부터 날아야 한다"고 판단한 지점에서 로봇이 실제로 드론 형태로
변신하는지 확인한다. **실제 비행(추력)은 아직 없다** — 프로펠러 링크 자체가 URDF
에 없고, 비행 제어는 별도 담당이다. 여기서 검증하는 범위는 변신까지다.

### 전제: `use_prior_map:=true` 가 반드시 필요하다

이걸 켜지 않으면 전환점이 **하나도 생기지 않는다.** 버그가 아니라 구조다:

- `global_costmap` 은 `track_unknown_space: false` 라 미관측 = 자유공간이다
- `LayerTerrainSource::roverTraversable()` 은 `NO_INFORMATION` 을 낙관(true)으로 본다
- 실측(2026-10-05): 높이 관측률 **4.8%**. 지상 통과가 물리적으로 불가능한
  `nogap` 월드에서도 박스 영역의 **100% 가 미관측**이었다
- 그래서 플래너는 늘 '안 본 곳을 지나는 지상 경로'를 찾아낸다 → 비행할 이유가 없다

`use_prior_map:=true` 는 벤치마크 맵의 정답 높이맵(`drobot_description/maps/*.heightmap`)
을 ElevationLayer 에 미리 심는다. 센서는 그 위에 덧씌우므로 동적 장애물 대응은
그대로다. 맵 파일이 없는 월드에서는 무시되고 센서만으로 동작한다.

맵 파일은 월드 SDF 에서 만든다 (2026-11-20 부터 저장소에 도구가 있다):

```bash
python3 tools/sdf_to_heightmap.py           # 모든 월드 (base_map 8 + 벤치마크 6) → maps/
python3 tools/sdf_to_heightmap.py --check   # 월드와 같은지만 (colcon test 도 test_prior_maps.py 로 검사)
```

월드를 고치면 다시 만들 것. 예전 nogap·narrow 맵은 상자가 벽을 덮어써 벽에 0.5 m
구멍이 있었다.

### 터미널 1 — 시뮬 + Nav2

```bash
cd ~/drobot-research
colcon build --symlink-install --packages-select drobot_costmap_2_5d drobot_description drobot_bringup drobot_controller
source install/setup.bash

ros2 launch drobot_bringup navigation.launch.py \
  world:=base_map_h0.5_nogap planner:=proposed energy:=derived \
  robot_model:=mesh use_prior_map:=true 2>&1 | tee dumps/launch.log
```

띄운 뒤 **로그 두 줄을 반드시 확인한다.** 하나라도 없으면 그 다음은 의미가 없다.

```
[INFO] render_engine=ogre2 -> /tmp/drobot_..._ogre2_....sdf
[global_costmap.global_costmap]: prior_map 적용: '...' (120x220 @ 0.050, 원점 0.00,0.00)
    — 26400 칸 심음, 0 칸은 costmap 밖
```

- 첫 줄이 `ogre` 면 gpu_lidar 가 **모든 빔에 range_min(0.5 m)** 을 낸다. 로봇 둘레
  0.5 m 에 가짜 벽이 생기고 카메라도 깨진다 (4-1 참고)
- 둘째 줄이 없으면 `prior_map` 파라미터가 레이어까지 안 갔다. params 파일의
  두 `elevation_layer` 블록에 `prior_map: ""` 키가 있는지 본다 — `RewrittenYaml`
  은 **이미 있는 키만** 치환한다

### 터미널 2 — 변신 관리자

```bash
source ~/drobot-research/install/setup.bash
ros2 run drobot_controller transform_manager
```

암 4 개에 `cmd_pos` 를 **동시에** 쏘고 `/joint_states` 로 완료를 기다린다.
서비스 두 개를 연다: `/transform_to_drone`, `/transform_to_rover`.

### 터미널 3 — 모드 관리자 (변신 + 비행 구간)

```bash
source ~/drobot-research/install/setup.bash
ros2 run drobot_mode_manager mode_manager --ros-args \
  --params-file ~/drobot-research/src/drobot_mode_manager/config/mode_switch_params.yaml \
  -p use_sim_time:=true -p world:=base_map_h0.5_nogap
```

**터미널 2 를 먼저 띄울 것.** 변신 서비스가 없으면 경고하고 계속한다
(`require_transform_success: false`, 시뮬 기본).

이륙점(반경 0.35 m)에 닿으면 `/transform_to_drone` → 비행 구간 → `/transform_to_rover`
순서로 부른다 (2026-11-20 부터). 로그에 `구간 순서: to_drone → fly → to_rover` 가 찍힌다.
시뮬에서는 암이 목표각에 못 미쳐 두 변신이 매번 timeout 경고를 내지만 구간은 진행된다.

`mode_switch_executor`(drobot_controller) 는 비행 없이 "전환점 → 변신" 배선만 볼 때 쓰는
시험용이다. **mode_manager 와 같이 띄우지 말 것** — 같은 전환점에서 변신이 두 번 걸린다.

### 터미널 4 — 목표 전송

RViz 의 **Nav2 Goal** 로 박스 반대편(예: x 2.0, y 10.0)을 찍는다.

### 확인

```bash
ros2 topic echo /mode_switch_points --once --full-length
```

정상이면 전환점 2 개가 나온다. 아래는 **2026-10-05 실측**이다 — 11-20 변경 뒤의 기대값은
**3-C 절**에 있다 (prior map 벽 구멍 수정·경로 여유·높이 레이어로 좌표가 바뀌었다):

```
switch_points:
- position: {x: 1.975, y: 3.825}   switch_type: 0   # GROUND_TO_AIR
  flight_altitude: 0.8   estimated_energy_cost: 0.82
- position: {x: 2.075, y: 8.775}   switch_type: 1   # AIR_TO_GROUND
  flight_altitude: 0.8   estimated_energy_cost: 0.62
total_flight_energy: 4.69
```

터미널 3 (mode_manager) 에 뜨는 로그는 3-C 절의 9 번 항목을 볼 것. 아래는 10-05 에
mode_switch_executor 로 돌렸을 때의 기록이다:

```
새 전환 계획: 전환점 2 개, 예상 비행 에너지 4.691 Wh
  [0] 이륙 ( 1.98,  3.83) 고도 0.80 m
  [0] 착륙 ( 2.08,  8.78) 고도 0.80 m
[0] 이륙 지점 도달 (거리 0.18 m) — /transform_to_drone 호출
```

그리고 Gazebo 에서 **암 4 개가 동시에 올라간다.** 거기까지가 이 테스트의 범위다.

`변신 실패: ... timeout ... 오차 0.2~0.3 rad` 경고는 **예상된 것**이다. 암 조인트의
`friction=5.0`(앞) / `3.0`(뒤) 과 P 게인 20 이 만드는 평형 오차가 `friction/20`
= 0.25 / 0.15 rad 이고, 실측 잔차가 거기에 맞는다. 모션이 보이면 이 테스트는 통과다.

### 로봇이 전환점 앞에서 멈추는 것은 정상이다

로컬 costmap 의 `fly_over` 가 254(LETHAL)라 바퀴로는 더 못 간다. **그 멈추는 자리가
곧 이륙 지점이다.** 글로벌은 200 으로 둬야 플래너가 AIR 모드를 고를 수 있다
(254 면 `collides()` 가 AIR 를 탐색에서 배제한다). 이 비대칭은 의도된 것이다.

### 플래너 없이 배선만 확인하기

전환점이 안 나오는 상황에서도 "전환점 → 변신" 경로만 따로 시험할 수 있다.
로봇 위치를 찍고:

```bash
ros2 run tf2_ros tf2_echo map base_footprint
```

그 좌표로 가짜 계획을 쏜다 (QoS 를 맞춰야 한다 — 플래너가 `transient_local` 로
퍼블리시하므로 구독도 그렇게 되어 있다):

```bash
ros2 topic pub --qos-durability transient_local --qos-reliability reliable -r 1 \
  /mode_switch_points drobot_msgs/msg/ModeSwitchPlan \
  "{header: {frame_id: 'map'}, switch_points: [{header: {frame_id: 'map'}, \
    position: {x: 2.0, y: 1.0, z: 0.0}, switch_type: 0, flight_altitude: 0.8, \
    estimated_energy_cost: 0.5, pair_id: 0}], total_flight_energy: 0.5}"
```

`switch_type: 1` 로 바꾸고 `pair_id` 를 다르게 주면 `/transform_to_rover` 가 불린다
(같은 `pair_id` + `switch_type` 조합은 한 번만 실행된다).

### 테스트 월드

| 월드 | 0.5 m 박스 | 틈 | 쓰임 |
|---|---|---|---|
| `base_map_h0.5` | x 0.0~4.0 | 1.90 m | 원본. default 는 지상. **derived 는 경로 여유 가중치 1.0(현재)에서 비행** — 0.85 아래로 낮추면 지상 (2026-11-29, REQUIREMENTS_TRACE F-9). 예전 '우회가 싸서 비행이 선택되지 않는다' 는 경로 여유 비용 도입 전 기록 |
| `base_map_h0.5_nogap` | x 0.0~6.0 | 없음 | **지상 경로 불가 → 비행 강제.** 배선 확인용 |
| `base_map_h0.5_narrow` | x 0.0~5.2 | 0.70 m | **지금 구성으로는 지상이 사실상 불가** (2026-11-26). 계획용 footprint 여유(양쪽 0.295 m)와 센서 칸 반올림을 빼면 통로가 0~2 칸이라, 통로 안에서 비행으로 바뀌거나 입구 모서리에 끼었다. 비교용으로 남긴다 |
| `base_map_h0.5_narrow1` | x 0.0~4.9 | 1.0 m | 지상도 가능한데 비행이 유리할 수 있음 → **'선택'을 보는 쪽** (통로 약 6 칸) |

`nogap` 은 선택지가 없으므로 "플래너가 비행을 고른다"의 증거가 되지 못한다.
연구 결과로 쓸 수 있는 건 `narrow1` 쪽이다 (`narrow` 는 위 이유로 지상이 불안정하다).

### 종료

```bash
pkill -f gz-sim; pkill -f ruby; pkill -f rviz2; pkill -f ros2
```

## 3-C. 2026-11-20 변경 확인 (푸시 전에 한 번)

11-20 에 바꾼 것을 시뮬 한 번으로 확인한다. 절차는 3-B 와 같고, 로그를 파일로 남긴다.
바뀐 것 전체는 `documents/REQUIREMENTS_TRACE.md` 를 볼 것.

### 준비

**새 패키지를 추가한 뒤에는 이미 열려 있는 터미널에서 `source install/setup.bash` 를 다시 하거나
터미널을 새로 연다.** 2026-11-29: `drobot_nav2_plugins` 를 추가한 뒤 예전 터미널에서 launch 만
다시 실행해 controller_server 가 `ModeAwareProgressChecker ... does not exist` 로 죽었다
(그 터미널의 AMENT_PREFIX_PATH 에 새 패키지가 없었다).

```bash
cd ~/drobot-research
colcon build --symlink-install --packages-select drobot_msgs drobot_costmap_2_5d \
  drobot_nav2_plugins drobot_hybrid_planner drobot_description drobot_bringup \
  drobot_controller drobot_mode_manager
source install/setup.bash
python3 tools/sdf_to_heightmap.py --check      # prior map 이 월드와 같은지 — 전부 '같음'
mkdir -p dumps/1120
```

### 터미널 1~3 — 3-B 와 같다, 로그만 남긴다

```bash
# 1. 시뮬 + Nav2
ros2 launch drobot_bringup navigation.launch.py \
  world:=base_map_h0.5_nogap planner:=proposed energy:=derived \
  robot_model:=mesh use_prior_map:=true 2>&1 | tee dumps/1120/launch.log
```

```bash
# 2. 변신 서비스
source ~/drobot-research/install/setup.bash
ros2 run drobot_controller transform_manager 2>&1 | tee dumps/1120/transform.log
```

```bash
# 3. 모드 관리자 (변신 + 비행 구간)
source ~/drobot-research/install/setup.bash
ros2 run drobot_mode_manager mode_manager --ros-args \
  --params-file ~/drobot-research/src/drobot_mode_manager/config/mode_switch_params.yaml \
  -p use_sim_time:=true -p world:=base_map_h0.5_nogap 2>&1 | tee dumps/1120/mode_manager.log
```

### SLAM 없이 돌리기 (`slam:=false`, 2026-11-26)

비행이 들어가는 실험은 SLAM 을 끄고 돌린다. 터미널 1 에 `slam:=false`, 터미널 3 에
`-p pause_slam_during_flight:=false` 를 붙인다.

```bash
ros2 launch drobot_bringup navigation.launch.py world:=base_map_h0.5_narrow planner:=proposed \
  energy:=derived robot_model:=mesh use_prior_map:=true slam:=false
ros2 run drobot_mode_manager mode_manager --ros-args \
  --params-file ~/drobot-research/src/drobot_mode_manager/config/mode_switch_params.yaml \
  -p use_sim_time:=true -p world:=base_map_h0.5_narrow -p pause_slam_during_flight:=false
```

- 왜: 시뮬의 `/odom` 은 OdometryPublisher 가 낸 **Gazebo 실제 위치**라 map = world 다. SLAM 은
  고칠 것이 없고, 비행(set_pose 순간이동) 뒤 다시 맞추다 틀어질 위험만 있다. narrow 에서 비슷한
  두 방을 헷갈려 map→odom 이 (−5.8, 8.8, −81°) 가 됐다 (EKF 는 실제 위치와 정확히 같았다).
- `slam:=false` 는 slam_toolbox 대신 map→odom 항등 TF 를 띄운다.
- **'완벽한 위치 추정' 가정이다.** 플래너의 선택(AC-4)을 보는 실험에는 영향이 없지만, 결과를 쓸 때
  밝혀야 한다. 실물과 같은 구성(바퀴 odom + 주어진 지도에서 AMCL)은 아직 없다 (S-9).

### 터미널 4 — 목표를 보내기 **전에** (로봇이 출발점에 서 있을 때)

```bash
source ~/drobot-research/install/setup.bash
# 바닥 높이 원인 — 몸체 기울기인지
python3 tools/floor_bias_probe.py --world base_map_h0.5_nogap --frames 20 | tee dumps/1120/floor.txt
# 벽 구멍이 메워졌나 — 왼쪽 벽 x 0.05 를 따라 (상자 y 4~7 구간 포함)
python3 tools/costmap_probe.py --x0 0.05 --y0 3.5 --x1 0.05 --y1 7.5 | tee dumps/1120/wall.txt
# 높이 격자 — 상자 가운데를 따라
python3 tools/costmap_probe.py --mode elevation --x0 2.0 --y0 3.0 --x1 2.0 --y1 8.0 | tee dumps/1120/height.txt
ros2 node list | grep mode_manager
```

그다음 RViz **Nav2 Goal** 로 (2.0, 10.0) 을 찍고, 끝나면:

```bash
ros2 topic echo /mode_switch_points --once --full-length > dumps/1120/sw.txt
grep -E "ElevationHeightLayer|비행 고도|prior_map 적용|레이어가 없다|천장 제약상|경로 생성|비행=" dumps/1120/launch.log | head -20
```

### 확인할 것

| # | 무엇 | 어디서 | 정상 |
|---|---|---|---|
| 1 | 높이 레이어 | launch.log | `ElevationHeightLayer 'elevation_height'` 와 `비행 고도: 레이어 'elevation_height' 의 실제 높이` 가 있고, `레이어가 없다` 경고가 **없다** |
| 2 | 천장 모델 | launch.log | `fly_over_max(…)가 천장 제약상 …` 경고가 **없다** (1.55 = 2.5 − 0.5 − 0.25 − 0.2) |
| 3 | 미관측 비행 금지 | launch.log | 플래너 시작 줄에 `비행=관측 칸 위만` |
| 4 | prior map | launch.log | `prior_map 적용: …base_map_h0.5_nogap.heightmap` 가 두 번 (local·global). local 은 출발점 주변만 심긴다 — 정상 |
| 5 | 벽 구멍 | wall.txt | x 0.05 의 y 4~7 구간이 전부 254 (예전 prior map 은 이 구간을 0.5 m 로 적어 200 이 됐다) |
| 6 | 높이 격자 | height.txt | 상자 구간(y 4~7) 0.50 m, 바닥 0 근처 |
| 7 | 전환점 | sw.txt | 2 개, 고도 0.80 m. 참고값 — Gazebo 없이 planner_server 만 띄운 실측(높이 레이어 커밋 시점, 천장 모델·prior map 수정 전): 이륙 (2.03, 3.03) → 착륙 (2.03, 7.98). 그 뒤 수정과 센서로 조금 달라질 수 있다 |
| 8 | 노드 이름 | `ros2 node list` | `/mode_manager` (예전 `/drobot_mode_manager` 는 yaml 이 적용되지 않았다) |
| 9 | 변신 순서 | mode_manager.log | `계획 수신 — 전환점 2개` → `[1/2] 이륙점 도달` → `드론 변신 요청` → `구간 순서: to_drone → fly → to_rover` → `비행 완료 → FLYING` → `[2/2] 착륙점 도달` → `→ GROUND`. 시뮬에서는 `이륙 전 변신 실패 — … timeout` · `착륙 후 로버 복귀 실패` 경고가 **정상**이다 (암 잔차) |
| 10 | 전복 | Gazebo 화면 | 상자에 올라타지 않는다 (지역 fly_over 254) |
| 11 | 도착 | launch.log / RViz | 목표 30 cm 안에서 succeeded |
| 12 | 바닥 기울기 | floor.txt | `roll` 이 +1.36° 근처, `높이 어긋남` 이 1 cm 이내면 기울기가 원인 (그러면 URDF 좌우 바퀴 높이를 맞춘다) |

`dumps/1120/` 을 통째로 넘겨주면 나머지는 거기서 확인한다.

## 3-D. 추정 에너지 세트와 상황별 맵 (2026-11-29)

실기체 실측이 없어 에너지 값을 문헌·물리식으로 추정했다. 세트가 둘이다.

| 세트 | 기체 | 주행 / 비행 | 가중치 | 날아 넘기 시작하는 우회 |
|---|---|---|---|---|
| `estimated_v1` (주) | v1 — 6.5 kg, 16 인치 x 4 | 33 W / 1025 W | 0.39 / 0.20 / 0.41 | 약 52 m |
| `estimated_v0` | v0 — 3.2 kg, 8 인치 x 4 | 29 W / 725 W | 0.44 / 0.20 / 0.36 | 약 47 m |

근거와 결과는 `documents/reports/에너지 추정값과 가중치 튜닝 결과.md`.
**시뮬 모델(URDF)과 footprint 는 두 세트 모두 v0 형상이다** — v1 URDF 는 아직 없다.
`default`·`derived` 세트의 값은 근거 없는 자리값이다.

상황별 맵은 `scn_*` 서른세 개다. 정의는 `benchmark/four_planner_lab/scenario_defs.py` 한 곳에 있고, 월드는 거기서 만든다.

- 본실험 여섯 맵 (`MAIN_SET`): `scn_open` · `scn_detour` · `scn_blocked` · `scn_mixed_wide` · `scn_loop` · `scn_tall`
- 본실험에서 뺀 두 맵: `scn_short_detour` · `scn_mixed` — 우회가 0.5 m 쯤 길 뿐이라 최단거리 방식의 선택이
  격자 오차에 걸린다 (3-F). `scn_detour` · `scn_mixed_wide` 가 같은 구성을 10 m 폭 방으로 넓힌 것이다.
- 턱 두 맵 (`STEP_SET`, 2026-11-30): `scn_sill` (4 cm 문턱 — 밟고 지나간다) · `scn_curb` (10 cm 턱 — 못 넘어 돌아간다).
- 턱이 섞인 맵 (`MIXED_STEP_SET`, 2026-12-01): `scn_mixed_step` (10 cm 단 · 그 통로의 4 cm 문턱 · 막힌 0.5 m 바리케이드 —
  돌고 · 밟고 · 난다). 3-H.
- 턱 높이 사다리 (`STEP_HEIGHT_SET`, 2026-12-01): `scn_step_2cm` · `scn_step_3cm` · `scn_step_5cm` · `scn_step_6cm` —
  턱 두 맵과 같은 자리에서 높이만 다르다. 여섯을 높이 순서로 늘어놓은 것이 `STEP_LADDER` 다. 3-H.
- 공개 맵 (`PUBLIC_SET` · `PUBLIC_VARIANT_SET` · `PUBLIC_DESIGNED_SET`, 2026-12-01): `scn_wc_*` 열여덟 개 — World Collection 의 월드
  아홉 개를 원본 그대로 옮긴 것, 변형 일곱 개 (문턱 · 바리케이드를 규칙으로 더한 `scn_wc_*_blocked` 여섯, 선반 높이를 낮춘
  `scn_wc_rp2_lowered`), 그 배치로 설계한 맵 둘 (`scn_wc_sc8_x15_low` · `scn_wc_sc7b_steps`). 3-I.
  `scn_detour` 와 같은 방에서 장애물만 바꿨다 (3-H).

```bash
python3 benchmark/four_planner_lab/make_worlds.py     # worlds/scn_*.sdf
python3 tools/sdf_to_heightmap.py                     # maps/scn_*.heightmap
./sync.sh build                                       # 새 파일을 설치본에 넣는다
```

한 번 실행 (시뮬 + 변신·모드 관리자 + 목표 전송 + 기록 + 종료):

```bash
DROBOT_ENERGY=estimated_v1 DROBOT_LAUNCH_ARGS="use_prior_map:=true slam:=false" ./sync.sh run scn_mixed
```

- `DROBOT_LAUNCH_ARGS` 는 launch 에 그대로 넘어간다. 비행이 들어가는 맵은 `use_prior_map:=true slam:=false` 가 필요하다 (3-B, 3-C).
- 방식끼리 견주는 실험은 여기에 `global_sensors:=false` 를 더하고 `DROBOT_FLIGHT_BACKEND=gz_multicopter` 로 돌린다 (3-G).
- `slam:=false` 가 들어 있으면 mode_manager 에 `pause_slam_during_flight:=false` 가 자동으로 붙는다.
- 없는 세트 이름을 주면 launch 가 바로 멈춘다 (예전에는 조용히 default 로 돌았다).
- 결과는 `benchmark/results/sim_<월드>_<세트>.json` (돌릴 때마다 덮어쓴다), 한 줄 요약은 `data/trial_summary.csv`.
  요약의 에너지 세 칸은 그 세트의 계수로 매긴 실행 에너지다 (모델 값, 3 절).
- 결과와 요약을 다른 곳에 두려면: `DROBOT_RUN_JSON=<경로>` (결과 JSON), `DROBOT_RUN_SUMMARY=<저장소 기준 경로>`
  (요약 CSV — 빈 값이면 남기지 않는다). 시험 삼아 돌릴 때 팀 기록(`data/trial_summary.csv`)에 섞이지 않게 한다.

네 방식(로버 only · 드론 only · 최단거리 하이브리드 · 제안)을 실제 플래너로 견주는 법은 3-F 에 있다.
아래는 Python 모델로 하는 빠른 계산이다 (가중치 튜닝·맵 설계용. 실제 플래너와 넘는 높이·비행 구간 제약·경로 여유가 다르다):

```bash
python3 benchmark/four_planner_lab/scenarios.py /tmp/s.json estimated_v1
python3 benchmark/four_planner_lab/tune_weights.py 33 1025 0.2      # 가중치 튜닝 다시 돌리기
```

## 3-E. 반복 실행과 집계 (2026-11-29)

같은 조합을 여러 번 돌려 평균·편차를 낼 때는 `tools/run_batch.py` 를 쓴다. 월드 × 플래너(방식) × 에너지 세트 ×
반복을 `./sync.sh run` 으로 차례로 돌리고 (시뮬은 한 번에 하나, 항상 headless), 끝나면 `./sync.sh stop` 까지 한다.

```bash
tools/run_batch.py --worlds scn_short_detour scn_blocked --energy estimated_v1 --repeats 5
tools/run_batch.py --worlds scn_mixed --energy estimated_v1 estimated_v0 --repeats 3 \
    --out benchmark/results/batch/mixed_v1_v0
tools/run_batch.py --worlds scn_mixed --planners proposed rover_only shortest_hybrid --repeats 3
```

- launch 인자는 기본이 `use_prior_map:=true slam:=false` 다. 바꾸려면 `--launch-args "..."`.
- `--flight-backend gz_multicopter` 를 주면 비행 구간을 가상 로터로 실제로 난다 (물리 비행, 3-G). 안 주면
  운동학 재생(`sim`)이다. 무엇으로 돌았는지는 `batch.json` 과 `runs.csv` 의 `flight_backend` 에 남는다 —
  실행마다 mode_manager 에 물어 적은 값이라, 돌리려던 것과 다르면 그 자리에서 경고가 찍힌다.
- `--planners` 는 `./sync.sh run <world> <planner>` 의 둘째 인자다 (기본 `proposed`). 받는 이름은 `proposed` ·
  `rover_only` · `drone_only` · `shortest_hybrid` · `smac2d` (3-F). 요약의 planner 열에도 같은 이름이
  들어간다 (`./sync.sh run` 이 `record_run --planner` 로 넘긴다). **어느 방식이든 에너지는 그 실행을 띄운 에너지 세트로
  매긴다** — 계획하는 법만 다르고 기체는 같다.
- **기동 실패는 다시 시도한다** (`--retries`, 기본 2 번 더). Nav2 가 안 올라왔거나 (2 절의 `inactive`) 목표가
  거부된 경우다. 실패한 시도는 숨기지 않고 센다 — `runs.csv` 의 `attempts`, `aggregate.csv` 의 `failed_attempts`,
  끝에 찍는 한 줄. 실패한 시도의 출력과 `sim.log` 는 `logs/` 에 남는다 (다음 시도가 덮어쓰기 전에 챙긴다).
  `aborted` · `timeout` 은 기동 실패가 아니라 실험 결과라 다시 돌리지 않는다.
- 출력은 `--out` 아래에 모인다 (기본 `benchmark/results/batch/<시작 시각>/`). `benchmark/results/sim_*.json` 은 건드리지 않는다.

  | 파일 | 내용 |
  |---|---|
  | `runs/<월드>__<플래너>__<세트>__r<반복>_a<시도>.json` | 시도마다의 기록 |
  | `runs.csv` | 실행별 한 줄 — 월드, 플래너, 세트, 반복, 시도 횟수, 결과, 기록 시간, 거리, 실제 이륙 횟수, 에너지 세 칸, 첫 계획 시간, 비행 백엔드, 뜬 시간 · 시뮬 로터 에너지 (물리 비행만) |
  | `aggregate.csv` | 월드 × 플래너 × 세트 — n, 성공률, 시간·에너지의 평균과 표준편차 (성공한 실행만, 표준편차는 2 건부터) |
  | `logs/` | 시도별 `./sync.sh` 출력, 시뮬 머신에서 돌렸으면 `sim.log` · `mode_manager.log` |
  | `batch.json` | 어떻게 돌렸는지 (인자, 시각, 실패한 시도 수) |

- **팀 실험 기록(`data/trial_summary.csv`)에는 따로 말하지 않으면 아무것도 덧붙이지 않는다.**
  남기려면 `--summary team`, 다른 파일로 받으려면 `--summary <저장소 기준 경로>`.
  나중에 넣으려면 컨테이너 안에서 플래너별로 `trial_summary.py <out>/runs/*__<플래너>__*.json --planner <플래너>` 를 돌린다.
- 에너지 칸은 모델 값이다 (측정 아님, 3 절).
- 실행 하나가 1~2 분이다. 그동안 컨테이너를 혼자 써야 한다 — `./sync.sh run` · `build` · `stop` 은 컨테이너 안의
  `planner_server` 를 이름으로 전부 죽이므로 (ROS 도메인이 달라도) `tools/planner_sensitivity.sh` 같은
  플래너 단독 실행과 겹치면 그쪽 결과가 깨진다. 2026-11-29 에 실제로 한 줄을 깼다.
- 옵션 전체와 열의 뜻은 `tools/run_batch.py` 머리말에 있다.
- **ROS 를 직접 설치한 머신(Docker · ssh 없음)에서는** `--sync tools/sync_local.sh` 를 준다 (2026-12-01).
  sync.sh 의 `run` · `stop` 을 그 머신에서 바로 한다 — 순서 · 환경 변수 · 결과 JSON 이 같다. 시작 전에 직접 띄운 시뮬을 끌 것
  (stop 이 이 머신의 시뮬 · Nav2 · 모드 관리자를 이름으로 전부 죽인다).
  ```bash
  tools/run_batch.py --sync tools/sync_local.sh --worlds scn_loop --energy estimated_v1 --repeats 10 \
      --flight-backend gz_multicopter --launch-args "use_prior_map:=true slam:=false" \
      --out benchmark/results/batch/loop_scanbias_20261201
  ```
- `batch.json` 에 그 배치를 돌린 코드의 커밋이 남는다. 몇 시간짜리 배치가 끊기면 같은 인자에 `--resume` 을 붙여
  같은 폴더에서 이어 돌린다 (끝난 실행은 건너뛴다).

**본실험 (2026-11-30)** — 본실험 여섯 맵 x 네 방식 x 10회 = 240 실행, 약 6시간 반.

```bash
nohup python3 tools/run_batch.py \
    --worlds scn_open scn_detour scn_blocked scn_mixed_wide scn_loop scn_tall \
    --planners proposed rover_only drone_only shortest_hybrid \
    --energy estimated_v1 --repeats 10 --run-timeout 330 \
    --flight-backend gz_multicopter \
    --launch-args "use_prior_map:=true slam:=false global_sensors:=false" \
    --out benchmark/results/batch/main_20261130 > benchmark/results/batch/main_20261130.log 2>&1 &
```

- `--run-timeout 330`: `scn_loop` 의 로버 only 가 69 m 를 도는 데 185 s 가 걸려 기본 180 s 로는 timeout 이 된다.
- `--flight-backend gz_multicopter` · `global_sensors:=false`: 비행 구간은 물리 비행, 전역 지도는 사전 지도만 (3-G).
  에너지 칸은 여전히 v1 세트의 모델 값이다. 시뮬 로터로 잰 값은 `flight_energy_sim_wh` 칸에 따로 남고 섞지 않는다.
- 도는 동안 이 머신에서 `./sync.sh` 를 따로 돌리지 않는다 (3-E 위 주의). 멈추려면
  `pkill -TERM -f run_batch.py` — 여기까지 집계하고 시뮬을 끈 뒤 끝난다.
- 결과 (2026-11-30 12:34 ~ 18:57, 코드 `22b3348`): 240 회 중 220 회 성공. 중단 20 회는 모두 지상 길이 없는 두 맵의
  로버 only 다. 기동 실패로 다시 돌린 실행 3 건, 끝내 못 돌린 실행 0 건. 비행 150 회 모두 착지 오차 0.01 m,
  넘을 수 없는 장애물에 닿은 비행 0 회. 표와 해석은 `documents/reports/본실험 결과.md`.
- 표와 그림: `python3 benchmark/four_planner_lab/main_experiment_tables.py` (배치 폴더를 주지 않으면 이 배치),
  `plot_main_experiment.py` · `plot_scenario_maps.py main` · `plot_flight_profile.py`.
- 첫 본실험(2026-11-29, `main_20261129`)은 운동학 재생에 전역 지도가 센서 입력을 받는 설정이었다:
  `--flight-backend` 와 `--launch-args` 없이 같은 명령. 결과와 다시 돌린 이유는 `documents/reports/본실험 결과.md`.

### 가중치만 바꿔 보기 (2026-11-30)

launch 인자 `w_energy:=` · `w_time:=` · `w_switch:=` 가 세트 파일의 비용 가중치를 덮어쓴다 (비우면 세트 값).
launch 첫머리에 `+ {...cost_weights.w_energy: ...}` 가, 플래너 로그에 `EnergyModel: wE=... wS=... wT=...` 가 찍힌다.

```bash
ros2 launch drobot_bringup navigation.launch.py world:=scn_loop planner:=proposed energy:=estimated_v1 \
  w_energy:=0.60 w_time:=0.20 robot_model:=mesh use_prior_map:=true slam:=false
```

시뮬 없이 경계를 찾을 때 (가중치 쌍 `w_energy:w_time`, w_switch 는 세트 값):

```bash
WORLDS="scn_loop" SETS="estimated_v1" WEIGHTS=keep TRADES="0.60:0.20 0.47:0.33 0.45:0.35 0.39:0.41" \
  START="11 1.5" GOAL="16 1.5" TIMEOUT=20 tools/planner_sensitivity.sh
```

`scn_loop` 은 w_time 0.33~0.35 에서 지상 → 비행으로 뒤집힌다 (REQUIREMENTS_TRACE F-10).

## 3-F. 비교 대상 — 같은 플래너에 제한만 건다 (2026-11-29)

네 방식을 견줄 때 비교 대상은 다른 플래너가 아니라 **제안 방식과 같은 플래너(GridBased)에 값 한두 개를 덮어쓴 것**이다.
지도·탐색·제어기가 같아서 차이가 방식에서만 나온다. 표는 `src/drobot_bringup/config/planner_variants.yaml` 한 곳이고,
launch · `sync.sh` · `tools/planner_methods.sh` 가 같이 읽는다.

| 이름 | 방식 | 덮어쓰는 값 |
|---|---|---|
| `proposed` | 제안 — 에너지·전환·시간 가중합을 줄인다 | 없음 |
| `rover_only` | 날지 않는다. 지상 길이 막히면 경로 없음 | `modal: rover_detour` |
| `drone_only` | 바퀴로 움직이지 않는다. 출발에서 떠서 목표에 내린다. 비행 한 구간 제약(15 m, 2026-12-02 전에는 5 m)을 풀어 한 번에 난다 | `modal: drone_only`, `max_flight_segment: 0`, mode_manager `max_flight_distance: 1000` |
| `shortest_hybrid` | 에너지를 보지 않고 가장 짧은 길. 거리 = 지상 + 비행 수평 + 이착륙 수직. 길이가 같으면 덜 나는 쪽 | `objective: distance` |
| `smac2d` | Nav2 SMAC 2D — 다른 플래너, 다른 nav2 파일 (지금은 목표가 지도 밖이라 바로 중단된다) | — |

- 어느 방식이든 에너지·시간은 **같은 에너지 세트**로 잰다. 최단거리도 거리로 고르고 에너지로 잰다.
- 최단거리의 거리에는 경로 여유 비용을 더하지 않는다 (주행에만 붙는 항이라, 더하면 필요 이상으로 난다).
  최소 여유·비행 구간 제약 같은 '갈 수 있나' 조건은 제안 방식과 같다.
- 드론 only 의 비행 한 구간 제약을 푼 이유: 제약을 두면 그 거리마다 내렸다 다시 떠서 이착륙 에너지가 여러 번 붙는다.
  비교 대상에 불리한 쪽으로 기운 비교가 된다.

**Gazebo 에서**

```bash
DROBOT_ENERGY=estimated_v1 DROBOT_LAUNCH_ARGS="use_prior_map:=true slam:=false" ./sync.sh run scn_blocked rover_only
tools/run_batch.py --worlds scn_blocked scn_loop --planners proposed rover_only drone_only shortest_hybrid --repeats 5
```

- 결과 파일은 `sim_<월드>_<방식>_<세트>.json` 이다. 제안 방식만 예전처럼 `sim_<월드>_<세트>.json`.
- 모르는 방식 이름은 `sync.sh` 와 launch 가 멈춘다. 예전에는 `proposed` 가 아닌 이름을 전부 SMAC 2D 로 돌렸다.
- 방식이 실제로 먹었는지는 planner_server 로그의 `설정 완료: modal=…, objective=…` 줄로 확인한다.
- 2026-11-29 에 한 번씩 돌려 봤다 (`scn_blocked`, v1 세트): `rover_only` 는 경로가 없어 30 s 만에 aborted,
  `drone_only` 는 18 m 를 한 번에 날아 succeeded (12.88 Wh), `shortest_hybrid` 는 비행 1회로 succeeded (4.20 Wh).
  경로가 없는 실행은 기동 실패가 아니라 결과(aborted)로 기록된다.

**Gazebo 없이 (플래너만)** — 컨테이너 안에서, 시뮬이 꺼져 있을 때

```bash
tools/planner_methods.sh                                   # 본실험 여섯 맵 x 네 방식, estimated_v1
WORLDS="scn_blocked" METHODS="proposed shortest_hybrid" SET=estimated_v0 tools/planner_methods.sh
```

- prior map 위에서 계획 한 번을 뽑아 방식별 에너지·시간·거리를 표로 낸다. 조합 하나에 10 초쯤이고 결과는 매번 같다.
- 표의 E 는 모든 방식에 같은 식으로 다시 매긴 값이다 (지면효과 배수 없음 — 실행 에너지와 같은 식, 3 절).
  플래너 로그의 E 는 스무딩에 따라 지면효과 배수가 붙기도 빠지기도 해서 방식끼리 0.09 Wh 쯤 어긋난다.
- **`경계` 가 붙은 맵은 최단거리와의 비교 근거로 쓰지 않는다.** 탐색이 8 방향 격자에서 최적이라 비스듬한 우회가
  최대 8 % 길게 재어진다. 우회와 넘어가기의 길이 차가 그 안쪽이면, 스무딩하면 더 짧았을 우회 대신 넘어가기를 고른다.
  2026-11-29 기준 `scn_short_detour` · `scn_mixed` 가 그렇다 — 우회는 0.55 m 길 뿐인데 넘어가기는 수직 1.6 m 를 더한다.
  그래서 본실험에서는 이 둘 대신 `scn_detour` · `scn_mixed_wide` 를 쓴다 (3-D).
- 출력은 `dumps/methods_<시각>.tsv` · `.json` 과 조합별 planner_server 로그다.
- 아직 등록하지 않은 맵은 `MAPS_DIR=<prior map 폴더> START="x y" GOAL="x y" WORLDS=<이름>` 으로 시험한다.

## 3-G. 방식끼리 견주는 실험의 두 설정 — 전역 지도는 사전 지도만, 비행은 물리 비행 (2026-11-30)

첫 본실험(2026-11-29, `main_20261129`)에서 나온 문제 두 가지를 없애는 설정이다. 둘 다 옵션이고 기본 동작은 그대로다.
근거와 확인 실행은 `documents/reports/본실험 결과.md`.

```bash
DROBOT_ENERGY=estimated_v1 DROBOT_FLIGHT_BACKEND=gz_multicopter \
  DROBOT_LAUNCH_ARGS="use_prior_map:=true slam:=false global_sensors:=false" ./sync.sh run scn_blocked
```

**`global_sensors:=false` — 전역(계획용) 지도를 사전 지도(정답 높이맵)만으로 만든다**

- 끄는 것: 전역 costmap 의 `obstacle_layer`, `elevation_layer` 의 카메라·LiDAR 입력. 로컬 costmap(장애물 회피)은 그대로 센서를 쓴다.
- 같이 바뀌는 것: 플래너의 `min_ground_clearance` 0.30 → 0.40 m (두 칸). 전역 지도에서 센서가 빠지면 계획이 벽에 한 칸
  더 붙는데, 로컬 costmap 은 여전히 LiDAR 로 벽을 한 칸 두껍게 봐서 컨트롤러가 모서리에서 궤적을 못 찾는다
  (`scn_tall` · 최단거리: 0.30 m 4/4 회, 0.35 m 2/3 회, 0.40 m 0/6 회).
- 왜: 센서가 전역 지도에 넣는 오차가 실행마다 달라 같은 조건의 계획이 갈렸다.
  - LiDAR 점이 칸 경계에 놓인 장애물 면의 바닥 쪽 칸을 LETHAL 로 찍는다 → 그 줄 위로는 비행도 못 넘는다
    (`scn_loop`: 첫 계획이 69 m 우회, 3 초쯤 뒤에야 넘어가기로 바뀜. 10 회 중 1 회는 끝까지 우회).
  - 카메라가 잰 바닥 높이가 거리에 비례해 뜬다 (4 m 에서 3 cm, 9 m 에서 6 cm) → 먼 바닥이 단차로 분류되어 통로가 닫힌다
    (`scn_tall` · 로버 only 1 회 중단, `scn_detour` 에서 '경로 없음' 이 잠깐씩).
- 조건: `use_prior_map:=true` 와 `maps/<월드>.heightmap`, 하이브리드 플래너 방식(`proposed` · `rover_only` · `drone_only` ·
  `shortest_hybrid`). 아니면 launch 가 멈춘다 (전역 지도가 비기 때문이다).
- 확인: launch 출력의 `global_sensors=false -> ... min_ground_clearance 0.3 -> 0.4` 한 줄.
- 고쳐진 것은 아니다 — 센서 쪽 원인(칸 경계, 바닥 높이 편향)은 그대로다. 모르는 환경을 센서로 지도화하는 실험에는 쓸 수 없다.

**`DROBOT_FLIGHT_BACKEND=gz_multicopter` — 비행 구간을 가상 로터로 실제로 난다 (물리 비행)**

- 기본(`sim`)은 운동학 재생이다: 비행 시간만큼 기다렸다가 로봇을 착륙점에 옮겨 놓는다. 비행을 시뮬레이션한 것이 아니다.
- `gz_multicopter` 는 Gazebo 의 로터 추력 모델과 속도 제어기 위에 위치 제어(`flight_controller.py`)를 얹어 계획된 공중 경로를
  따라 이륙 → 순항 → 착륙점 위 정지 → 하강 → 착지 확인까지 한다 (`documents/FLIGHT_SIM_PLAN.md` F-1 ~ F-4).
- `./sync.sh run` 이 하는 일: mode_manager 에 `-p backend:=gz_multicopter`, 그리고 `energy_logger` 를
  `air_source:=rotor_sim` 으로 띄워 로터 전력을 기록한다. `tools/run_batch.py` 에서는 `--flight-backend gz_multicopter`.
- 기록에 더 남는 것 (JSON): `flight_backend`, odom 의 높이(다섯째 칸), `air_power` (로터 전력 시계열, 0.1 s 간격),
  `flight_energy_sim_wh` (그 적분), `nav_result_s`. 비행마다의 착지 오차·경로 이탈·비행 시간은 mode_manager 로그의
  `[gz_multicopter] 착지 ...` 줄에 있다.
- **에너지 칸의 뜻은 그대로다** — v1 추정 계수를 실제로 간 궤적에 적용한 모델 값. `flight_energy_sim_wh` 는 다른 값이다:
  시뮬 기체(2.7 kg, x500 급 모터 상수)의 가상 로터 회전 속도로 잰 것이라 v1 (6.5 kg, 16 인치) 추정과 기준이 다르다.
  비행 에너지가 시간에 비례하는지 보는 용도로만 쓰고, 모델 값과 더하거나 바꿔 쓰지 않는다.
- 운동학 재생과 달라지는 것: 비행이 계획보다 오래 걸린다 (가감속, 착륙점 위 정지, 0.3 m/s 하강 — 1.9 m 비행에 계획 12.9 s,
  실행 16 s 쯤). 드론 only 는 목표 위에 온 뒤 내려와 로버로 돌아오는 시간까지 기록 시간에 든다 (3 절).
- 한계: 로터는 몸체에 고정한 가상 로터다 (팔 끝 위치, 보이지 않음). 팔 관절에 걸리는 하중은 모델링하지 않았고,
  시뮬 기체는 v0 형상이다.
- 확인 (2026-11-30, 두 설정을 같이 켜고 24 조건 1 회씩, 그 뒤 `scn_tall` · 드론 only 3 회와 `scn_blocked` · 제안 1 회):
  성공·실패와 비행 횟수가 첫 본실험과 같다. 비행 19 회 모두 착지 오차 0.01 m, 계획보다 평균 3.2 s (2.7~3.9 s) 더 걸렸다.
  기록: `benchmark/results/batch/physical_check_20261130/`.
  본실험 240 회(비행 150 회)에서도 같았다 — 착지 오차 0.01 m, 계획보다 3.2 s (2.7~3.9 s), 중단된 비행 0 회.
- 물리 비행에서만 드러난 것 하나: 넘을 수 없는 벽 옆을 도는 비행 경로(`scn_tall` · 드론 only)가 벽 모서리에서
  0.09 m 를 지나 몸체가 벽에 닿았다. 스무딩이 몸체 반경을 보지 않던 것이라 고쳤다 (5 절 표). 고친 뒤 0.34 m, 본실험의 10 회는 모두 0.35 m.

## 3-H. 턱 — 밟고 지나가기와 우회 (2026-11-30)

장애물은 세 가지로 지나간다: 낮으면 밟고 지나가고, 높으면 돌아가거나 날아 넘는다. 본실험 여섯 맵에는 밟고 지나갈 만큼
낮은 장애물이 없어서 맵 둘을 더했다 (`scenario_defs.STEP_SET`). 둘 다 `scn_detour` 와 같은 방 · 같은 출발과 목표 · 같은
통로(위쪽 1.2 m)이고, 장애물만 깊이 0.2 m 의 턱이다.

| 맵 | 장애물 | 제안 방식 · 로버 only | 최단거리 하이브리드 | 드론 only |
|---|---|---|---|---|
| `scn_sill` | 4 cm 문턱 | 밟고 지나간다 (17.7 m, 0.55 Wh) | 밟고 지나간다 | 난다 (12.96 Wh) |
| `scn_curb` | 10 cm 턱 | 돌아간다 (22.9 m, 0.70 Wh) | 날아 넘는다 (3.88 Wh) | 난다 (12.97 Wh) |
| `scn_detour` (본실험) | 0.5 m 상자 | 돌아간다 (23.2 m, 0.71 Wh) | 날아 넘는다 (4.28 Wh) | 난다 (12.97 Wh) |

값은 조건마다 10 회의 평균이다 (아래 '배치 80 회', `scn_detour` 는 본실험).

```bash
DROBOT_ENERGY=estimated_v1 DROBOT_FLIGHT_BACKEND=gz_multicopter \
  DROBOT_LAUNCH_ARGS="use_prior_map:=true slam:=false global_sensors:=false" ./sync.sh run scn_sill
```

**얼마까지 밟고 지나가나 — 단차 한계 0.05 m** (`elevation_layer` 의 `traversability.max_step_height`, 전역 · 지역 같은 값)

- 근거: 시뮬 로봇(바퀴 반지름 0.112 m, 축간 거리 0.234 m)을 Nav2 없이 0.3 m/s 로 곧장 몰았을 때 깊이 0.2 m 문턱을 2~7 cm 까지
  넘고 8 cm 에서 멈췄다. 한계는 그보다 2 cm 낮다. 넘는 시간은 평지와 거의 같다 — 문턱을 낀 2 m 구간이 2 cm 에서 6.70 s,
  7 cm 에서 7.12 s 이고 평지는 6.67 s 다. 넘는 동안 몸체는 2 cm 에서 5°, 5 cm 에서 14°, 7 cm 에서 19° 까지 기운다.
- 넘는 비용: 2026-12-01 부터 에너지 세트의 `step_over` 표(높이별 에너지 · 추가 시간)에서 읽는다 (아래 '턱의 에너지').
  그 전에 돌린 배치(턱 80 회 · 섞은 맵 40 회)는 실행 뒤에 에너지만 이 표로 다시 매겼다. 4 cm 문턱을 낀 2.5 m 구간이 6.6 s, 평지는 6.4 s 다.
- 플래너만 돌리면 (`tools/planner_methods.sh`, 깊이 0.2 m 턱): 2 · 4 · 5 cm 는 곧장 (18.0 m), 6 · 10 cm 는 우회 (23.3 m).
  15° 넘는 경사(17 · 20 · 30°)와 디딤판이 축간 거리보다 짧은 계단(4 cm 두 단, 디딤판 0.15 m)은 막히고, 14° 이하 경사 ·
  디딤판 0.3 m 이상인 계단 · 0.15 m 떨어진 문턱 둘은 지나간다.
- 맵의 문턱은 한계보다 1 cm 낮은 4 cm 다. 한계와 같은 5 cm 는 Gazebo 에서 턱 앞에 한 번 선다 (5 절 표).

**같이 고친 것 셋** — 턱이 든 맵에서만 드러난다 (5 절 표, `documents/REQUIREMENTS_TRACE.md` F-1).

- `traversability.step_span: 0.25` — 축간 거리 안에서 `max_step_height` 이하만 오르는 곳에는 경사 규칙을 적용하지 않는다.
  그 전에는 3x3 평면 경사가 수직 턱을 경사로 읽어 2.7 cm 턱부터 막았다. `0` 이면 예전 규칙.
- `level_gate` (`odom_topic: "/odom"`, `max_tilt: 1.0`, `window: 0.15`) — 몸체가 기울어 있는 동안의 카메라 · LiDAR 점을
  높이 레이어에 넣지 않는다. 기울기는 `/odom` 의 자세에서 읽는다 (시뮬의 `/odom` 은 Gazebo 가 낸 실제 자세다. 실물에서는
  IMU 자세를 `imu_topic` 에 넣는다). 두 토픽을 다 비우면 끈다. 로그: `몸체가 기울었다 (…도) — 센서 높이 반영 멈춤` /
  `몸체 수평 — 센서 높이 반영 재개`. 5 s 넘게 기울어 있으면 10 s 마다 경고한다.
- 플래너의 경로 여유 지도가 '높이는 0.15 m 아래지만 설 수 없는 칸'(5~15 cm 턱)도 장애물로 친다. 설정 값은 없다.

**확인** (2026-11-30, 코드 `31df29c` + 위 수정, 여덟 맵 × 네 방식 1 회씩, 3-G 의 설정)

- 여섯 맵 24 조건: 성공 · 실패와 비행 횟수가 본실험(240 회)과 같고, 시간 · 거리 · 에너지가 본실험 10 회의 범위 안이다.
  하나만 범위 밖이다 — `scn_tall` · 드론 only 의 에너지 13.237 Wh (본실험 13.262~13.286, 0.2 % 낮다). 공중 경로 18.774 m 와
  비행 시간 46.6 s 는 본실험과 같고, 차이는 궤적 길이를 5 cm 간격으로 다시 재는 계산에서 난다.
  플래너만 돌린 계획 24 개는 고치기 전과 완전히 같다 (확장 노드 수까지).
- `scn_sill`: 제안 57.0 s · 로버 only 56.3 s · 최단거리 55.8 s — 셋 다 멈춤 없이 넘었다 (0.542 Wh, 비행 0 회). 드론 only 60.9 s.
- `scn_curb`: 제안 67.2 s · 로버 only 66.2 s (22.9 m 우회, 멈춤 없음). 최단거리 73.4 s (비행 1 회). 드론 only 61.0 s.
- 고치기 전: 2 cm 문턱에서 123.5 · 128.4 s (30 s 정지 두 번). 경로 여유를 고치기 전에는 10 cm 턱을 돌아가다 턱 끝에 끼어
  185 s 시간 초과였다.
- 기록: `benchmark/results/batch/sill_check_20261130/all32` (실험 머신). 커밋 전의 코드로 돌린 확인 실행이다.

**배치 80 회** (2026-11-30 23:49 ~ 12-01 01:53, 코드 `caa919c`, 두 맵 × 네 방식 × 10 회, 3-G 의 설정)

```bash
nohup python3 tools/run_batch.py \
    --worlds scn_sill scn_curb \
    --planners proposed rover_only drone_only shortest_hybrid \
    --energy estimated_v1 --repeats 10 --run-timeout 330 \
    --flight-backend gz_multicopter \
    --launch-args "use_prior_map:=true slam:=false global_sensors:=false" \
    --out benchmark/results/batch/step_20261130 > benchmark/results/batch/step_20261130.log 2>&1 &
```

- 80 회 모두 목표에 닿았고 같은 조건의 10 회는 비행 횟수가 같다. 기동 실패 1 건은 두 번째 시도에 됐다.
- `scn_sill`: 제안 55.2 s · 로버 only 53.7 s · 최단거리 54.5 s (17.74 m, 0.546 Wh, 비행 0 회). 30 회 모두 멈춤 · 복구 동작 없이 넘었다.
  문턱을 낀 2.5 m 구간이 6.63~6.65 s 로 평지(`scn_open` 6.40~6.41 s)보다 0.23 s 길다. 드론 only 61.1 s, 12.96 Wh.
- `scn_curb`: 제안 67.5 s · 로버 only 66.1 s (22.95 m 우회, 0.701 Wh, 멈춤 없음). 최단거리 74.6 s (비행 1 회, 3.884 Wh) —
  제안 방식이 82 % 덜 쓴다. 드론 only 61.0 s, 12.97 Wh.
- 기울기 차단은 문턱을 넘을 때마다 한 번, 1.71~1.80 s 다. 평지에서도 5 회(80 회 중) 걸렸다 — 목표 0.5 m 앞에서 속도를 바꾸는
  순간 0.13~0.33 s. 결과에는 영향이 없다.
- 표와 그림, 읽는 법은 `documents/reports/본실험 결과.md` 14 절. 그림은 `plot_main_experiment.py step` (`fig_step_experiment`) 과
  `plot_scenario_maps.py step` (`fig_step_maps`) 이 그린다.

**턱이 섞인 맵 — `scn_mixed_step`** (2026-12-01, `scenario_defs.MIXED_STEP_SET`)

장애물이 하나인 맵에서는 가장 좋은 답이 한 가지 방법이라, 그 방법을 쓰는 비교 대상과 결과가 같다 (위 표: `scn_sill` 은 지상을
쓰는 세 방식이, `scn_curb` · `scn_detour` 는 제안 방식과 로버 only 가 같다). 이 맵은 장애물마다 맞는 방법이 달라 네 방식이 모두 갈린다.
`scn_detour` 와 같은 방 · 같은 출발과 목표에 셋을 놓았다.

- 10 cm 단 (x 9.5~10.5, 깊이 1 m) — `scn_detour` 의 상자 자리. 위쪽에 1.2 m 통로
- 4 cm 문턱 (x 9.9~10.1, 깊이 0.2 m) — 그 통로 한가운데
- 0.5 m 바리케이드 (x 14.5~15.5) — 통로 없이 방을 막는다

| 방식 | 지나가는 법 | 플래너만 (에너지 · 시간) | Gazebo 10 회 평균 (에너지 · 시간 · 비행) |
|---|---|---|---|
| 제안 | 단을 돌아 통로의 문턱을 밟고 지나가고, 바리케이드만 난다 | 4.35 Wh · 86.6 s | 4.47 Wh · 90.1 s · 1 회 |
| 최단거리 하이브리드 | 단과 바리케이드를 둘 다 난다 | 7.84 Wh · 72.9 s | 8.07 Wh · 90.4 s · 2 회 |
| 드론 only | 전 구간을 난다 | 12.87 Wh · 45.0 s | 12.97 Wh · 61.0 s · 1 회 |
| 로버 only | 바리케이드에 막힌다 | 경로 없음 | 10 회 모두 중단 (약 33 s) |

- 통로의 문턱을 10 cm 로 바꾸면(못 넘으면) 제안 방식도 두 번 날아 최단거리와 같아진다 (플래너만, 7.84 Wh).
  이 맵에서 제안 방식과 최단거리를 가르는 것은 밟고 지나가기다.
- 문턱을 통로에 둔 이유: 방 가운데에 따로 두면 통로로 가는 대각선 경로가 문턱을 40° 쯤 비스듬히 넘는다. 통로를 도는 동안에는
  진행 방향이 x 축과 거의 나란하다.

**배치 40 회** (2026-12-01 11:38 ~ 12:43, 코드 `d7f08a6`, 네 방식 × 10 회, 3-G 의 설정)

```bash
nohup python3 tools/run_batch.py \
    --worlds scn_mixed_step \
    --planners proposed rover_only drone_only shortest_hybrid \
    --energy estimated_v1 --repeats 10 --run-timeout 330 \
    --flight-backend gz_multicopter \
    --launch-args "use_prior_map:=true slam:=false global_sensors:=false" \
    --out benchmark/results/batch/mixed_step_20261201 > benchmark/results/batch/mixed_step_20261201.log 2>&1 &
WORLDS=scn_mixed_step tools/planner_methods.sh        # 플래너만 (컨테이너 안, 시뮬이 꺼져 있을 때)
```

- 제안 · 드론 only · 최단거리는 10 회씩 모두 목표에 닿았고 로버 only 는 10 회 모두 길이 없어 중단했다. 기동 실패는 없다.
- 제안 방식이 최단거리보다 45 %, 드론 only 보다 66 % 덜 썼다. 시간은 제안 방식과 최단거리가 같다 (90.1 대 90.4 s —
  계획으로는 최단거리가 14 s 빠르다. 이착륙이 계획보다 오래 걸린다, 3-G).
- 문턱 넘기 (제안 10 회): 통로를 낀 구간(x 9~11)이 5.67~5.78 s 로, 문턱이 없는 `scn_detour` 의 같은 구간(5.33~5.39 s)보다
  0.36 s 길다. 문턱 자리에 들어설 때 진행 방향이 수직에서 0~3°, 나올 때 4~8° 어긋나 있었다 (돌면서 넘는다).
  멈춤 · 복구 동작은 없고, 기울기 차단은 실행마다 한 번 1.85~1.95 s, 몸체 중심 최고 4.0 cm 다.
- 비행 40 회는 모두 착지 오차 0.01 m 이내이고 계획보다 2.7~3.8 s 더 걸렸다 (3-G 와 같다). 넘을 수 없는 장애물에 닿은 실행은 없다.
- 전력 추정값을 바꿔도 (본실험 결과 6-1 의 다섯 세트) 절감률은 최단거리 대비 43~47 %, 드론 only 대비 64~68 % 다.
- 표와 그림, 읽는 법은 `documents/reports/본실험 결과.md` 15 절. 그림은 `plot_main_experiment.py mixed` (`fig_mixed_experiment`) 와
  `plot_scenario_maps.py mixed` (`fig_mixed_maps`) 가 그린다.
- 배치 전에 방식마다 한 번씩 돌린 확인 실행은 `benchmark/results/batch/mixed_step_check_20261201` 에 있다 (실험 머신, 커밋 전의 코드).

**턱의 에너지 — 높이별 표 `step_over`** (2026-12-01)

낮은 턱을 밟고 올라설 때 한 번 더하는 에너지와 시간을 에너지 세트에 표로 둔다. 플래너의 비용과 실행 에너지가 같은 표를 읽는다.

| 높이 | 에너지 (v1) | 추가 시간 | 같은 에너지의 평지 주행 |
|---|---|---|---|
| 2 cm | 0.0010 Wh | 0.03 s | 3 cm |
| 4 cm | 0.0035 Wh | 0.23 s | 12 cm |
| 5 cm (단차 한계) | 0.0045 Wh | 0.30 s | 15 cm |

- 값은 실측이 아니라 추정이다: 에너지 = m·g·h / 0.5 + 주행 전력 33 W × 추가 시간. 추가 시간은 Gazebo 에서 잰 값이다
  (2 cm 는 Nav2 없이 곧장 몰았을 때, 4 cm 는 턱 배치 30 회, 5 cm 는 4 cm 와 7 cm 사이를 이은 값). 실측하면 표만 바꾼다.
- 설정: `energy_params_<세트>.yaml` 과 `nav2_params_hybrid_<세트>.yaml` 의 `energy_model.step_over`
  (`enabled` · `min_rise` · `heights` · `energy_wh` · `extra_time_s`). v1 · v0 는 켜져 있고 default · derived 는 꺼져 있다.
  표의 높이 사이는 직선으로 잇고, 1.5 cm(`min_rise`)보다 작은 높이 변화와 내려가는 쪽은 세지 않는다.
- 플래너: 격자에서 한 칸 옮길 때 지형 높이가 `min_rise` 이상 오르면 그 높이의 값을 한 번 더한다 (스무딩한 직선도 같은 규칙).
  계획 로그의 끝에 `턱 N 회 (… Wh)` 가 붙는다. 밟고넘기 modal(`rover_climb`)의 등반 비용과는 별개다.
- 실행 에너지(`executed_energy.py`): 지상으로 간 궤적이 지나간 칸의 높이를 그 월드의 prior map 에서 읽어 같은 규칙으로 센다.
  턱 에너지는 지상 에너지에 들어간다.
- 선택은 바뀌지 않는다. 플래너만 돌린 아홉 맵 × 네 방식 36 조건의 성공 · 비행 횟수가 모두 그대로이고, 달라진 것은 문턱을 넘는
  네 조건의 값뿐이다 (에너지 +0.0035 Wh, 시간 +0.2~0.3 s — `scn_mixed_step` 의 제안 방식은 지상 경로가 2 cm 달라졌다).
  넘을 수 있는 턱은 값이 평지 15 cm 분 이하라, 돌아가거나(+5 m) 나는 것(+3.3 Wh)과 겨루지 않는다.
- Gazebo 확인 6 회 (`scn_sill` · `scn_mixed_step` × 제안 · 로버 only · 최단거리, 커밋 전의 코드): `scn_sill` 의 세 방식이
  0.546 Wh (그 전 0.542 Wh) 로 멈춤 없이 넘었고, `scn_mixed_step` 은 제안 4.46 Wh · 최단거리 8.09 Wh · 로버 only 중단으로 배치와 같다.
  기록: `benchmark/results/batch/step_energy_check_20261201` (실험 머신).
- 이미 돌린 배치의 에너지는 새 계산으로 다시 매겼다 (`python3 tools/recompute_batch_energy.py <배치 폴더>` — 실행 기록이 있는
  실험 머신에서). `scn_sill` 의 지상 세 방식과 `scn_mixed_step` 의 제안 방식만 0.0035 Wh 늘었고 (문턱 한 번), 나머지는 그대로다.
  요약 파일과 문서의 표 · 그림이 새 값이다. 위 '확인' 에 적은 32 회의 값은 그때 찍힌 그대로다.

**턱 높이 사다리 — `scn_step_2cm` · `scn_step_3cm` · `scn_step_5cm` · `scn_step_6cm`** (2026-12-01, `scenario_defs.STEP_HEIGHT_SET`)

`scn_sill`(4 cm) · `scn_curb`(10 cm) 와 같은 방 · 같은 자리 · 같은 깊이(0.2 m)에서 턱의 높이만 바꾼 네 맵이다. 여섯 맵을 높이 순서로
늘어놓으면 (`STEP_LADDER`: 2 · 3 · 4 · 5 · 6 · 10 cm) 밟고 올라서는 값이 높이마다 다르고, 단차 한계(5 cm)를 넘으면 밟지 않는다는
것이 한 줄로 보인다. 높이별 표(`step_over`)의 추가 시간을 같은 조건에서 재는 데에도 쓴다.

| 맵 | 턱 높이 | 한계(5 cm)와 견주면 | 제안 방식 · 로버 only (플래너만) | 최단거리 하이브리드 (플래너만) |
|---|---|---|---|---|
| `scn_step_2cm` | 2 cm | 아래 | 밟고 지나간다 — 18.0 m · 0.551 Wh · 60.0 s (턱 0.0010 Wh) | 같다 |
| `scn_step_3cm` | 3 cm | 아래 | 밟고 지나간다 — 18.0 m · 0.552 Wh · 60.1 s (턱 0.0022 Wh) | 같다 |
| `scn_sill` | 4 cm | 아래 | 밟고 지나간다 — 18.0 m · 0.554 Wh · 60.2 s (턱 0.0035 Wh) | 같다 |
| `scn_step_5cm` | 5 cm | 같다 | 밟고 지나간다 — 18.0 m · 0.555 Wh · 60.3 s (턱 0.0045 Wh) | 같다 |
| `scn_step_6cm` | 6 cm | 바로 위 | 돌아간다 — 23.3 m · 0.711 Wh · 77.6 s | 날아 넘는다 — 3.79 Wh · 67.5 s |
| `scn_curb` | 10 cm | 위 | 돌아간다 — 23.3 m · 0.711 Wh · 77.6 s | 날아 넘는다 — 3.79 Wh · 67.5 s |

값은 플래너만 돌린 계획값이다 (세트 `estimated_v1`). 드론 only 는 여섯 맵 모두 같다 (12.87 Wh · 45.0 s).

```bash
WORLDS="scn_step_2cm scn_step_3cm scn_sill scn_step_5cm scn_step_6cm scn_curb" tools/planner_methods.sh   # 플래너만 (컨테이너 안, 시뮬이 꺼져 있을 때)
```

- 6 cm 와 10 cm 는 계획이 완전히 같다 — 한계를 넘으면 높이가 얼마든 '못 밟는 턱' 하나로 본다.
- 시뮬 로봇은 Nav2 없이 곧장 몰면 7 cm 까지 넘는다. 6 cm 를 돌아가는 것은 넘지 못해서가 아니라 한계를 2 cm 낮게 잡았기 때문이다.
- 5 cm 는 한계와 같아 계획은 밟고 지나가지만, Gazebo 에서는 카메라가 잰 높이가 한계에 걸쳐 턱 앞에서 한 번 설 수 있다 (5 절 표).

**Gazebo 확인 12 회** (2026-12-01 14:02 ~ 14:22, 코드 `c5851ea`, 새 네 맵 × 지상을 쓰는 세 방식 × 1 회, 3-G 의 설정)

| 턱 높이 | 지상 세 방식의 실행 | 턱을 낀 구간 (x 9.0 → 11.5 m) | 평지보다 | 멈춤 |
|---|---|---|---|---|
| 2 cm | 52.5~57.4 s · 0.543 Wh · 17.74 m | 6.51~6.54 s | +0.12 s | 없음 |
| 3 cm | 53.0~56.8 s · 0.544 Wh · 17.74 m | 6.52~6.61 s | +0.16 s | 없음 |
| 4 cm (`scn_sill`, 배치 30 회) | 53.7~55.2 s · 0.546 Wh · 17.74 m | 6.57~6.69 s | +0.24 s | 없음 |
| 5 cm (한계) | 90.9~93.2 s · 0.570 Wh · 18.5 m | 41.5~42.8 s | +35.6 s | 세 번 모두 턱 앞에서 24~27 s 섰다 |
| 6 cm | 제안 67.8 s · 로버 only 66.2 s (22.9 m 우회, 0.701 Wh) · 최단거리 74.6 s (비행 1 회, 3.885 Wh) | 밟지 않는다 | — | 없음 |
| 10 cm (`scn_curb`, 배치 30 회) | 제안 67.5 s · 로버 only 66.1 s (22.95 m 우회, 0.701 Wh) · 최단거리 74.6 s (3.884 Wh) | 밟지 않는다 | — | 없음 |

평지 기준은 본실험의 `scn_open` 30 회다 (같은 구간 6.40 s). 새 네 맵의 값은 방식마다 한 번씩 잰 것이다.

- **2 · 3 · 4 cm 는 멈춤 없이 넘고, 높을수록 조금 더 걸린다** (+0.12 → +0.16 → +0.24 s). 몸체 중심은 턱 높이만큼 올라갔다 (1.9 · 2.9 · 3.9 cm).
- **5 cm 는 계획대로 넘지 못하고 턱 앞에서 선다.** 세 번 모두 몸체 중심 x 9.57 m (턱 0.1 m 앞)에서 멈췄다가 진전 실패 1 회 ·
  뒤로 물러나기 1 회 · 지역 지도 지우기 1 회 뒤에 넘었다. 원인은 5 절 표에 적어 둔 것과 같다 — 카메라가 잰 턱 높이가 한계에 걸쳐
  지역 지도에서 막혔다 풀린다. 한계와 같은 높이는 계획(정답 높이맵)에서는 넘는 턱이고 실행(센서)에서는 넘다 말다 하는 턱이다.
  실행에서 믿을 수 있는 높이는 4 cm 까지다. 에너지 0.570 Wh 는 서 있는 동안 제자리에서 흔들린 0.76 m 가 주행 거리로 잡힌 값이다.
- **6 cm 는 10 cm 와 같은 실행이다.** 제안 방식과 로버 only 는 22.9 m 를 돌았고 턱에서 0.42~0.43 m 떨어져 지났다.
- **표(`step_over`)의 추가 시간과 견주면** 4 cm 는 맞고 (표 0.23 s) 2 cm 는 작게 잡혀 있다 (표 0.03 s — Nav2 없이 곧장 몬 값, 여기서는 0.12 s).
  3 cm 는 표의 직선 보간 0.13 s 에 0.16 s 다. 표는 10 회 배치를 돌린 뒤 한 번에 고친다 (지금 고치지 않았다).
- 기울기 차단은 넘을 때마다 한 번이다: 2 cm 1.52~1.59 s · 3 cm 1.65~1.68 s · 5 cm 1.79~1.87 s (4 cm 는 1.71~1.80 s).
- 기록: `benchmark/results/batch/step_ladder_check_20261201` (실험 머신). 구간 시간 · 멈춤 · 차단은 `benchmark/four_planner_lab/step_checks.py` 가 센다:

```bash
python3 benchmark/four_planner_lab/step_checks.py benchmark/results/batch/step_ladder_check_20261201 \
    --flat benchmark/results/batch/main_20261130
```

**한계**

- 깊이가 축간 거리보다 긴 단(깊이 1 m)은 2 cm 에서는 멈춤 없이 지났고 4 cm 에서는 단 위에서 26 s 섰다 (5 절 표).
- 기울기를 `/odom` 에서 읽는 것은 시뮬의 `/odom` 이 실제 자세이기 때문이다. 위치 추정이 주어진 조건이라는 전제는 본실험과 같다.
- 턱을 비스듬히 넘는 경우는 시험하지 않았다. 턱 두 맵은 턱과 직각으로 넘거나 돌아가고, `scn_mixed_step` 은 통로를 돌면서
  직각에서 2~7° 어긋난 방향으로 넘는다.
- 오프라인 Python 모델(`scenarios.py`)에는 단차 규칙이 없어 턱이 든 맵(`STEP_SET` · `MIXED_STEP_SET` · `STEP_HEIGHT_SET`)을 계산하지 않는다.

---

## 3-I. 공개 맵 — World Collection (2026-12-01)

우리가 만든 맵은 방식 사이의 차이가 드러나게 설계한 것이다. 남이 만든 맵에서도 같은 판단을 하는지 보려고 공개 월드 모음
World Collection (Mert Güler, Apache-2.0, 커밋 `b9702a9`) 을 가져왔다. 출처 · 허가 · 고른 규칙 · 플래너만 돌린 35 경로의 결과는
`benchmark/world_collection/README.md` 에 있다. 여기는 Gazebo 로 돌리는 맵과 돌리는 법이다.

**맵 열여덟 개** (`scenario_defs.PUBLIC_SET` 아홉 + `PUBLIC_VARIANT_SET` 일곱 + `PUBLIC_DESIGNED_SET` 둘)

벽 상자와 시작 자세는 `benchmark/world_collection/worlds.json` 에서 읽는다 (원본 SDF 에서 옮겨 적은 것 — 좌표만 왼쪽 아래 모서리가
(0, 0) 이 되게 옮겼고 형상은 같다). 월드와 높이맵은 다른 `scn_*` 맵과 같은 도구로 만든다. 벽은 2 m 이상이라 날아 넘지 못한다
(넘을 수 있는 높이 1.55 m). `SC7` 의 블록(1.2 m)과 `RP2` 의 낮은 선반(1.2 · 1.5 m)만 넘을 수 있는 높이다.
출발 · 목표는 원본이 준 시작 자세의 쌍 가운데 **지상으로 가는 길이 가장 긴 쌍**이다. 우리가 정한 것은 셋이다: 미로 둘은 시작 자세가
하나뿐이라 모서리 칸에서 맞은편 모서리 칸으로, 창고 `RP2` 는 입구(S1)에서 **오른쪽 위 사무실의 안쪽 방**으로 (문 둘을 지난다).
처음에는 직선 거리가 가장 먼 쌍으로 잡았는데 `SC3` 는 복도를 곧장, `RP2` 는 아래쪽 벽을 따라 곧장 가는 길이 되어 (맵의 구조를 지나지
않는다) 12-01 저녁에 바꿨다 — `SC3` 는 막다른 가지 안으로, `RP2` 는 선반 사이를 지나 사무실로 간다.

| 맵 | 원본 | 크기 | 출발 → 목표 | 제안 방식 (플래너만) | 최단거리 | 드론 only | 첫 계획 |
|---|---|---|---|---|---|---|---|
| `scn_wc_sc4` | SC4 office strip — 복도와 방 열 개 | 26.2 × 13.8 m | S1 → S3 | 19.6 m · 0.60 Wh · 65 s | 0.58 Wh | 13.42 Wh | 0.3 s |
| `scn_wc_sc8` | SC8 zigzag — 접힌 긴 복도 | 30.4 × 21.2 m | S1 → S3 | 128.3 m · 3.92 Wh · 428 s | 3.75 Wh | 72.26 Wh | 2.0~3.9 s |
| `scn_wc_sc2a` | SC2a narrow passage — 1.2 m 통로 | 37.2 × 16.2 m | S2 → S3 | 28.5 m · 0.87 Wh · 95 s | 0.87 Wh | 18.75 Wh | 0.6 s |
| `scn_wc_sc3` | SC3 dead-end comb — 막다른 가지 여덟 | 40.4 × 20.4 m | S1 → S3 | 25.0 m · 0.76 Wh · 83 s | 0.74 Wh | 16.33 Wh | 0.4 s |
| `scn_wc_maze_perfect` | F1 maze s08 perfect (kr) | 20.2 × 20.2 m | 모서리 → 모서리 | 31.9 m · 0.98 Wh · 106 s | 0.86 Wh | 18.65 Wh | 0.7 s |
| `scn_wc_maze_braid50` | F1 maze s08 braid 50 % (kr) | 20.2 × 20.2 m | 모서리 → 모서리 | 30.1 m · 0.92 Wh · 100 s | 0.88 Wh | 18.92 Wh | 0.4 s |
| `scn_wc_sc7a` | SC7a clutter field — 1.2 m 블록 45 개 | 30.4 × 30.4 m | S2 → S3 | 34.4 m · 1.05 Wh · 115 s | 1.01 Wh | 21.35 Wh | 0.5~1.3 s |
| `scn_wc_sc7b` | SC7b clutter field — 1.2 m 블록 90 개 | 30.4 × 30.4 m | S2 → S3 | 34.4 m · 1.05 Wh · 115 s | 1.02 Wh | 21.00 Wh | 0.7~1.2 s |
| `scn_wc_rp2` | RP2 industrial warehouse — 선반 1.2~4 m | 56.6 × 37.2 m | S1 → 사무실 안쪽 방 | 64.9 m · 1.98 Wh · 216 s | 1.93 Wh | 38.68 Wh | 1.9~3.5 s |
| `scn_wc_sc4_blocked` | SC4 + 문턱 열 개 + 바리케이드 | 26.2 × 13.8 m | S1 → S3 | 18.5 m + 비행 1 회 · 3.79 Wh · 73 s (문턱 1 회) | 3.77 Wh | 13.43 Wh | 0.3~0.6 s |
| `scn_wc_sc8_blocked` | SC8 + 바리케이드 + 문턱 | 〃 | 〃 | 127.4 m + 비행 1 회 · 7.11 Wh · 436 s (문턱 1 회) | 6.93 Wh | 72.18 Wh | 2.0~3.9 s |
| `scn_wc_sc2a_blocked` | SC2a + 바리케이드 + 문턱 (1.2 m 통로 안) | 〃 | 〃 | 27.5 m + 비행 1 회 · 4.06 Wh · 103 s (문턱 1 회) | 4.06 Wh | 18.75 Wh | 0.6~1.1 s |
| `scn_wc_sc3_blocked` | SC3 + 바리케이드 + 문턱 | 〃 | 〃 | 23.9 m + 비행 1 회 · 3.95 Wh · 91 s (문턱 1 회) | 3.93 Wh | 16.33 Wh | 0.2~0.5 s |
| `scn_wc_maze_perfect_blocked` | 미로 perfect + 바리케이드 + 문턱 | 〃 | 〃 | 31.0 m + 비행 1 회 · 4.17 Wh · 115 s (문턱 1 회) | 4.05 Wh | 18.65 Wh | 0.5~1.2 s |
| `scn_wc_maze_braid50_blocked` | 미로 braid + 바리케이드 + 문턱 | 〃 | 〃 | **36.7 m 를 돌아간다 (비행 0 회)** · 1.12 Wh · 122 s | **날아 넘는다** 4.07 Wh · 103 s | 18.97 Wh | 0.3~0.4 s |
| `scn_wc_rp2_lowered` | RP2 + 선반 셋을 0.5 m 로 + 문 둘에 문턱 | 〃 | 〃 | **64.9 m 를 돌아간다 (비행 0 회)** · 1.99 Wh · 217 s (문턱 2 회) | **선반 하나를 날아 넘는다** 6.83 Wh · 209 s | 36.62 Wh | 2.0~3.5 s |
| `scn_wc_sc8_x15_low` | SC8 을 1.5 배로 + 복도 사이의 벽을 0.5 m 로 (설계) | 45.6 × 31.8 m | 같은 자리 (1.5 배) | **벽 둘을 골라서 날아 넘는다** — 54.5 m + 비행 2 회 · 8.22 Wh · 204 s (로버 only 는 186.8 m · 5.71 Wh · 623 s) | 네 번 넘는다 15.49 Wh · 191 s | 29.80 Wh | 4.6~6.2 s |
| `scn_wc_sc7b_steps` | SC7b 의 블록 90 개를 4 cm 로 (설계) | 30.4 × 30.4 m | S1 → S3 | 32.2 m (블록을 밟고 곧장, 턱 4 번) · 1.00 Wh · 108 s | 1.00 Wh | 20.94 Wh | 0.1~1.0 s |

값은 플래너만 돌린 계획값이다 (세트 `estimated_v1`, 한 번에 하나씩 돌린 계획 시간).

- **원본 아홉 맵에서는 제안 방식과 로버 only 의 계획이 완전히 같다** (비행 0 회). 최단거리도 날지 않고 벽에 붙어 0~12 % 짧게 간다.
  드론 only 만 18~23 배를 쓴다. 우회가 손익분기(약 60 m)보다 짧고 벽은 넘을 수 없으니 날 이유가 없다 —
  이 맵들이 보이는 것은 '공개 맵에서 쓸데없이 날지 않는다' 는 것이다.
- **변형 `scn_wc_sc4_blocked`** 에는 규칙 둘만 더했다: 문 열 개 모두에 4 cm 문턱, 복도를 막은 0.5 m 바리케이드 (출발과 목표 방 문의 중간 x 10.2 m).
  로버 only 는 길이 없고, 제안 방식은 바리케이드만 날아 넘은 뒤 목표 방의 문턱을 밟고 들어간다. 최단거리도 같은 방법이다 (경로만 0.5 m 짧다) —
  이 층에는 돌아갈 길이 없어 '우회냐 비행이냐' 를 가르는 장면이 없다.
- **나머지 변형 여섯** (12-01 저녁) — 원본에서는 날거나 밟을 일이 없어, 좁은 통로가 경로에 있는 맵마다 상자 둘을 더했다. 자리는 규칙으로 정한다
  (`make_worlds_json.py`, 결과는 `worlds.json` 의 `variant`):
  - 바리케이드 0.5 m — 경로의 한가운데에 가장 가까운 좁은 통로(벽에서 벽까지 4 m 이하)를 막는다.
  - 문턱 4 cm — 그 뒤로 4 m 넘게 떨어진, 경로의 3/4 지점에 가장 가까운 좁은 통로에 놓는다 (뒤에 자리가 없으면 앞쪽 1/4 지점).
  - 경로가 곧게 지나고 양쪽 벽이 받치는 곳에만 둔다 (돌면서 넘는 턱은 Gazebo 에서 확인한 적이 없다). 깊이는 0.2 m.
  - '경로' 는 장애물에서 0.4 m 떨어진 0.1 m 격자의 가장 짧은 지상 길이다 — 플래너의 에너지 값 · 가중치와 무관하게 자리가 정해진다.
  - 블록 들판 `SC7a` · `SC7b` 는 좁은 통로가 없어 만들지 않았다.
- **창고 `RP2` 만 높이를 바꾼 변형이다** (`scn_wc_rp2_lowered`). 위 규칙대로 선반 사이 통로에 바리케이드를 놓으면 옆 통로로 0.3 m 만
  돌면 돼 네 방식 모두 원본과 같다. 그래서 상자를 더해 막는 대신:
  - 출발 - 목표 직선이 지나는 **선반 셋(3 m)을 0.5 m 로 낮춘다** — 넘을 수도 있고 돌아갈 수도 있는 장애물이 된다.
  - 사무실의 **문 둘(폭 1.2 m)에 4 cm 문턱**을 놓는다 (문 폭을 다 채우고 깊이는 벽 두께).
  - 높이를 정한 근거 (플래너만): 선반을 1.2 m 로 낮추면 어느 방식도 넘지 않는다 (그 높이를 넘으려면 1.85 m 까지 올라가야 해 최단거리
    방식에도 손해다. 드론 only 만 그 위를 지나 2 Wh 를 덜 쓴다). 0.5 m 면 최단거리 방식이 하나를 넘는다.
  - **제안 방식은 선반을 낮추는 것만으로는 날지 않는다.** 비행 한 번이 주행 약 60 m 값이고 선반을 도는 길은 그보다 훨씬 짧다.
    제안 방식이 날려면 지상 길이 끊겨야 한다. 사무실 바깥 문을 0.5 m 로 막으면 제안 방식이 한 번 날고 한 번 밟지만 (5.18 Wh),
    **계획 한 번에 12 s 가 걸려** (확장 172~186 만 노드, 상한 200 만) 쓰지 않았다 — 목표 바로 앞에서 막히면 탐색이 창고 전체를 훑는다.
- **설계한 두 맵 — '꼭 날아야 하는 곳에서만 난다' 를 넘어서 보려고** (12-01 저녁). 변형들에서 제안 방식의 비행은 모두 길이 막힌 곳의
  것이다. 제안 방식에게 비행 한 번은 주행 약 60 m 값이라 (가중치 0.39 / 0.20 / 0.41, 3-D 의 손익분기), 벽을 넘어 아끼는 길이 그보다
  길어야 막히지 않아도 난다. 공개 맵의 벽 높이만 낮춰 본 결과 (플래너만, `benchmark/world_collection/height_candidates.py`):
  - 미로의 안쪽 벽을 0.5 m 로: 제안 방식은 그대로 31.9 m 를 돈다 (0.98 Wh). 돌아가는 길이 30 m 안쪽이라서다. 최단거리는 한 번 넘는다 (3.98 Wh).
  - `SC8` 의 복도 사이 벽을 0.5 m 로: 제안 방식은 그대로 128 m 를 달린다 (3.92 Wh · 428 s). 벽 하나를 넘어 아끼는 길이 52 m 로
    손익분기에 조금 못 미친다. 최단거리는 네 번 넘는다 (14.69 Wh · 138 s). 1.2 m 로 낮추면 두 번 (7.65 Wh).
  - **`SC8` 을 1.5 배로 키우고 벽을 0.5 m 로** (`scn_wc_sc8_x15_low`): 벽 하나에 79 m 를 아낀다. **제안 방식이 스스로 두 번 넘는다** —
    벽 넷 가운데 돌아가는 길이 긴 둘만. 로버 only 보다 에너지를 44 % 더 쓰고 시간은 1/3 이다. 최단거리보다는 47 % 덜 쓰고 14 s 더 걸린다.
    네 방식의 결과가 모두 다르다. 공개 맵을 원본 그대로 쓴 것이 아니라 그 배치로 설계한 맵이다.
  - 블록 들판의 1.2 m 블록을 4 cm 로 (`scn_wc_sc7b_steps`): 계획으로는 지상을 쓰는 세 방식이 블록을 돌지 않고 밟고 지나간다
    (턱 4 번, 경로가 34.4 → 32.2 m). **Gazebo 에서는 통하지 않았다** (아래 확인 실행 — 블록 가장자리마다 선다). 본실험에 쓰지 않는다.
    블록을 0.5 m 로 낮추면 어느 방식도 날지 않는다 — 블록 하나를 도는 길은 1 m 도 안 된다.
- 변형에서 플래너만 돌리면 세 갈래다.
  - **길이 하나뿐인 맵** (`SC8` · `SC2a` · `SC3` · 미로 perfect, 그리고 `SC4`): 로버 only 는 길이 없다. 제안 방식은 바리케이드를 한 번 날아 넘고
    문턱을 한 번 밟는다. 최단거리도 같은 방법이다 (벽에 붙어 조금 짧게).
  - **돌아갈 길이 있는 미로** (braid 50 %): 제안 방식은 6.6 m 를 더 돌아 날지 않고 (1.12 Wh · 122 s), 최단거리는 날아 넘는다 (4.07 Wh · 103 s).
    제안 방식이 72 % 덜 쓰고 19 s 더 걸린다 — 공개 배치에서 두 방식이 갈리는 맵이다. 로버 only 는 제안 방식과 같다.
  - **선반을 낮춘 창고** (`RP2`): 제안 방식은 낮은 선반을 돌아가고 문턱 둘을 밟는다 (1.99 Wh · 217 s, 로버 only 와 같다). 최단거리는
    선반 하나를 4.3 m 날아 넘는다 (6.83 Wh · 209 s) — 제안 방식이 71 % 덜 쓰고 7 s 더 걸린다.

**launch 가 공개 맵에서 하는 일 셋**

- **전역 지도를 키운다.** nav2 파일의 전역 지도는 30 × 20 m (원점 (-2, -2)) 로 고정이다. 정답 높이맵이 그것을 1 m 여유로 덮지 못하면
  덮게 키운다 — `[INFO] 전역 지도 30 x 20 -> 34 x 25 m (…)` 가 찍힌다. 우리가 만든 맵은 모두 들어가므로 바뀌지 않는다
  (`test_param_consistency.py` 가 맵마다 본다). `tools/planner_methods.sh` 도 같은 규칙이다.
- **`planner_timeout:=<초>`** — 계획 한 번에 쓸 수 있는 시간. 안 주면 nav2 파일의 2 s. `scn_wc_sc8` 은 첫 계획이 2.0~3.9 s,
  `scn_wc_rp2` 의 드론 only 는 2.0 s 라 2 s 로는 길을 내지 못한다. 공개 맵은 8 s 로 돌린다.
- **`controller_lookahead:=<m>`** — 컨트롤러(DWB)가 한 번에 보는 경로의 길이. 앞쪽(`FollowPath.forward_prune_distance`)과
  지나온 쪽(`prune_distance`)을 같은 값으로 덮어쓴다. 안 주면 둘 다 2.0 m (DWB 기본값, 기존 실험과 같다).
  공개 맵은 1.2 m 로 돌린다. 이유는 아래 '벽 끝을 U 자로 도는 자리'.

```bash
# 하나 돌려 보기
DROBOT_ENERGY=estimated_v1 DROBOT_FLIGHT_BACKEND=gz_multicopter \
  DROBOT_LAUNCH_ARGS="use_prior_map:=true slam:=false global_sensors:=false planner_timeout:=8.0 controller_lookahead:=1.2" \
  ./sync.sh run scn_wc_sc4_blocked

# 플래너만 (컨테이너 안, 시뮬이 꺼져 있을 때)
WORLDS="scn_wc_sc4 scn_wc_sc8 scn_wc_sc2a scn_wc_sc3 scn_wc_maze_perfect scn_wc_maze_braid50 scn_wc_sc7a scn_wc_sc7b scn_wc_rp2" \
  TIMEOUT=10 tools/planner_methods.sh
WORLDS="scn_wc_sc4_blocked scn_wc_sc8_blocked scn_wc_sc2a_blocked scn_wc_sc3_blocked scn_wc_maze_perfect_blocked scn_wc_maze_braid50_blocked scn_wc_rp2_lowered" \
  TIMEOUT=10 tools/planner_methods.sh
WORLDS="scn_wc_sc8_x15_low scn_wc_sc7b_steps" TIMEOUT=30 tools/planner_methods.sh
```

`scn_wc_sc8` 은 지상 경로가 128 m 라 한 번에 7 분쯤 걸린다 — 배치에는 `--run-timeout 700` 을 준다.

**벽 끝을 U 자로 도는 자리에서 서던 문제** (2026-12-01, 인자는 코드 `60b1ffe` · `d30e722`)

첫 확인 실행(기본 설정)에서 `scn_wc_maze_perfect` · 제안 방식이 68 s 에 (11.7, 18.0) 에서 서서 705 s 시간 초과가 났다.
경로는 0.2 m 두께의 벽 끝을 돌아 반대쪽으로 내려가는 U 자였다. 계획은 정상이고 (벽에서 0.9 m, 2 Hz 로 계속 같은 경로) 지역 지도의 그 길도
비어 있었는데, 컨트롤러가 전진 0 · 회전 ±0.04 rad/s 를 냈다. '진전 실패 → 지역 지도 지우기 → 뒤로 물러나기' 가 18 번 되풀이됐다.

- 서 있을 때 DWB 가 매긴 궤적 점수를 받아 보면 (`/evaluation`): 819 개 가운데 합법 419 개, 가장 낮은 점수가 서 있는 궤적이다.
  어느 속도로 나아가도 점수가 같거나 높다.
- DWB 는 로봇에서 2 m(직선) 안의 경로 끝을 지역 목표로 삼고, 궤적 끝에서 그 점까지의 격자 거리(GoalDist)를 점수에 넣는다.
  U 자 경로에서는 그 끝이 벽 건너편(오른쪽 뒤)에 놓인다. 경로를 따라 벽 끝 위로 올라가면 그 거리가 늘고 (43 → 52 칸),
  경로를 벗어나 곧장 가려 하면 PathDist · PathAlign 이 더 는다. 서 있는 것이 최솟값이다. 왼쪽 회전은 Oscillation 이 막고 있었다.
- 보는 길이를 줄이면 지역 목표가 늘 경로의 바로 앞에 있어 나아갈수록 거리가 준다. 같은 맵 · 같은 방식이 1.0 m 에서 99.1 s,
  1.2 m 에서 88.8 s 에 도착했다 (둘 다 멈춤 · 진전 실패 0 건).
- **1.2 m 를 쓴다.** 1.0 m 는 느려진다 — 궤적이 내다보는 거리(1.5 s × 0.4 m/s = 0.6 m)에 PathAlign 의 앞점 0.5 m 를 더한 1.1 m 가
  보는 길이를 넘어, 빠른 궤적일수록 점수가 나빠진다. 변형 맵의 직선 구간이 0.39 → 0.31 m/s 로 느려졌고 (전체 76.7 → 87.2 s),
  미로의 전진 명령 평균은 1.0 m 에서 0.34, 1.2 m 에서 0.38 m/s 였다.
- **지나온 쪽 길이도 같이 줄여야 한다.** 앞쪽만 1.2 m 로 줄였더니 `scn_wc_sc8` · 제안 방식이 195 s (128 m 중 50 m) 에 중단됐다 —
  `Resulting plan has 0 poses in it` 가 되풀이됐다. 이 맵은 계획 한 번에 약 3 s 가 걸려 (매번 30 만 노드) 경로가 올 때는 로봇이
  그 시작보다 1.2 m 쯤 앞에 있다. DWB 는 받은 경로에서 로봇과 `prune_distance`(2.0) 안에 있는 첫 점부터, 로봇에서 1.2 m 보다 멀어지는
  첫 점 앞까지를 쓰는데, 첫 점이 이미 1.2 m 밖이라 쓸 점이 남지 않는다. 둘을 같은 값으로 줄이자 339.3 s 에 도착했다 (복구 동작 0).
- nav2 파일의 값은 2.0 그대로 두었다 — 기존 360 회와 같은 컨트롤러로 남겨 두려는 것이다. 우리가 만든 맵에는 얇은 벽을 도는 U 자가 없어
  이 문제가 드러나지 않았다. 기본값을 바꾸려면 기존 맵을 다시 확인해야 한다.

**Gazebo 확인 실행** (2026-12-01, 조건마다 1 회, 3-G 의 설정 + `planner_timeout:=8.0 controller_lookahead:=1.2`, `--run-timeout 700`)

원본 아홉 맵 × 제안 · 드론 only, 변형과 설계한 맵은 아래 표대로. 반복이 없는 확인이다 — 평균이 아니라 한 번의 값이다.
`scn_wc_sc3` · `scn_wc_rp2` 줄은 도착 지점을 바꾼 뒤의 실행이다 (아래 묶음 ⑤ · ⑦).

| 맵 | 제안 — 계획 | 제안 — 실행 | 멈춤 · 복구 | 드론 only — 계획 | 드론 only — 실행 | 비행 중 벽까지 · 최고 높이 | 계획 한 번 (가장 긴 것) |
|---|---|---|---|---|---|---|---|
| `scn_wc_sc4` | 0.60 Wh · 65 s | 0.58 Wh · 62 s · 19.1 m | 없음 | 13.42 Wh · 47 s | 13.60 Wh · 63 s | 0.36 m · 0.85 m | 0.35 s |
| `scn_wc_sc8` | 3.92 Wh · 428 s | 3.88 Wh · 339 s · 127.0 m | 없음 | 72.26 Wh · 254 s | 72.93 Wh · 273 s | 0.34 m · 0.85 m | 3.39 s |
| `scn_wc_sc2a` | 0.87 Wh · 95 s | 0.86 Wh · 82 s · 28.2 m | 없음 | 18.75 Wh · 66 s | 18.89 Wh · 82 s | 0.35 m · 0.85 m | 0.85 s |
| `scn_wc_sc3` | 0.76 Wh · 83 s | 0.75 Wh · 74 s · 24.6 m | 없음 | 16.33 Wh · 57 s | 16.53 Wh · 74 s | 0.36 m · 0.85 m | 0.52 s |
| `scn_wc_maze_perfect` | 0.98 Wh · 106 s | 0.94 Wh · 89 s · 30.7 m | 없음 | 18.65 Wh · 65 s | 19.05 Wh · 82 s | **0.28 m (벽에 닿았다)** · 0.85 m | 0.74 s |
| `scn_wc_maze_braid50` | 0.92 Wh · 100 s | 0.90 Wh · 87 s · 29.4 m | 없음 | 18.92 Wh · 66 s | 19.04 Wh · 83 s | 0.32 m · 0.85 m | 0.45 s |
| `scn_wc_sc7a` | 1.05 Wh · 114 s | 1.04 Wh · 98 s · 34.1 m | 없음 | 21.35 Wh · 75 s | 21.57 Wh · 93 s | 0.32 m · 0.85 m | 1.62 s |
| `scn_wc_sc7b` | 1.05 Wh · 115 s | 1.03 Wh · 100 s · 33.8 m | 없음 | 21.00 Wh · 73 s | 21.09 Wh · 95 s | 1.90 m · 1.85 m | 1.48 s |
| `scn_wc_rp2` | 1.98 Wh · 216 s | 1.96 Wh · 180 s · 64.2 m | 없음 | 38.68 Wh · 136 s | 38.92 Wh · 157 s | 0.32 m · 0.85 m | 4.33 s |

'멈춤 · 복구' 는 3 s 넘게 선 구간 · 진전 실패 · 복구 동작이다. '벽까지' 는 떠 있는 동안 그 높이로 넘을 수 없는 장애물까지 몸체 중심의 최소 거리다.

- **제안 방식은 아홉 맵 모두 도착했고 한 번도 날지 않았다.** 멈춤 · 복구 동작이 없다. 에너지는 계획보다 0.9~3.9 % 적고,
  시간은 계획보다 짧다 (계획은 지상 속도를 0.3 m/s 로 잡고 실제는 0.38 m/s 쯤이다 — `scn_wc_sc8` 은 428 s 계획에 339 s).
- **드론 only 도 아홉 맵 모두 도착했다.** 에너지는 계획보다 0.4~2.1 % 많고 시간은 16~21 s 더 걸린다 (변신 · 이착륙). 착지 오차는 0.01 m 이하다.
  `scn_wc_rp2` 에서는 폭 1.2 m 의 사무실 문 둘을 날아서 지났다. 좁은 곳에서는 벽에 0.28~0.36 m 까지 붙고, **`scn_wc_maze_perfect` 에서는 벽에 닿았다** (요가 16.6° 돌아갔다, 도착은 했다).
  `scn_wc_sc7b` 에서는 1.2 m 블록 위를 1.85 m 높이로 날았다 — 0.85 m 를 넘는 높이의 물리 비행은 이것이 처음이다.
- **제안 방식은 드론 only 보다 94.7~95.7 % 덜 쓴다** (아홉 맵 합 11.9 Wh 대 241.6 Wh). 시간은 짧은 맵에서는 비슷하고
  (−1 ~ +7 s), 긴 맵에서는 드론 only 가 빠르다 (`scn_wc_rp2` +23 s, `scn_wc_sc8` +67 s).
- **계획 시간**: `scn_wc_sc8` 의 제안 방식은 165 번 계획 가운데 49 번이 2 s 를 넘었다 (가장 긴 것 3.4 s, 중앙값 0.8 s — 목표에 가까워지면 짧아진다).
  `scn_wc_rp2` 는 첫 계획이 4.2~4.3 s 다. 나머지는 1.7 s 아래다. 계획 제한 시간이 2 s 면 이 두 맵은 돌지 못한다.

변형 `scn_wc_sc4_blocked` × 네 방식:

| 방식 | 결과 | 시간 · 에너지 · 비행 | 지나간 법 |
|---|---|---|---|
| 제안 | 도착 | 76.5 s · 3.909 Wh · 1 회 | 바리케이드만 날아 넘고 (복도 가운데, 벽까지 1.42 m) 목표 방의 문턱을 밟고 들어갔다. 복구 동작 없음 |
| 로버 only | 중단 | 33.7 s 에 중단 | 길이 없다 |
| 드론 only | 도착 | 63.3 s · 13.571 Wh · 1 회 | 전 구간 비행. 폭 1.2 m 문을 날아 지날 때 벽까지 0.36 m |
| 최단거리 하이브리드 | 도착 | 119.4 s · 3.939 Wh · 1 회 | 제안 방식과 같은 방법. 벽에 붙어 달리다 문 앞에서 30 s 섰다 (궤적 없음 2 회 · 진전 실패 1 회) |

- 제안 방식은 드론 only 보다 71 % 덜 썼고 최단거리와는 1 % 안이다. 이 층에는 돌아갈 길이 없어 둘을 가르는 장면이 없다.
- 문턱은 문 가운데를 직각에서 5~8° 어긋나게 넘었다 (몸체 중심 4.0 cm). 비스듬히 넘는 것은 여기서 처음 돌려 본 것이다.
- 최단거리 방식은 문 앞에서 선 시간이 실행마다 달랐다 (아래 ① ② ③ 에서 2.5 · 0.3 · 30.4 s) — 벽에서 0.33 m 로 붙는 경로를 컨트롤러가
  따라가기 어려워서다 (본실험 `scn_tall` 에서도 본 것이다).

이 절의 표에 이르기까지 여덟 묶음을 돌렸다 (모두 실험 머신의 `benchmark/results/batch/public_*check*_20261201`).

| 묶음 | 컨트롤러가 보는 길이 | 돌린 것 | 결과 |
|---|---|---|---|
| ① `public_variant_check` · `public_check` (코드 `4ec56f6`) | 기본 2.0 m | 변형 4 회 + 원본 7 회 | 10 회는 정상, `scn_wc_maze_perfect` · 제안이 68 s 에 서서 시간 초과 → 중단 |
| ② `…check2` (`60b1ffe`) | 앞쪽 1.0 m | 변형 4 회 | 도착하지만 느리다 (제안 76.7 → 87.2 s) → 중단 |
| ③ `…check3` (`2006c70`) | 앞쪽 1.2 m | 변형 4 회 + 원본 18 회 | 20 회 도착. `scn_wc_sc8` · 제안이 195 s 에 중단 (변형의 로버 only 중단은 길이 없는 것) |
| ④ `public_check4` (`d30e722` 의 코드, 커밋 전) | 앞뒤 1.2 m | `scn_wc_sc8` · 미로 · 변형 × 제안 | 3 회 모두 도착 |
| ⑤ `public_check5` · `5b` (`cc70c8f`) | 앞뒤 1.2 m | 도착 지점을 바꾼 `scn_wc_sc3`, 통로를 막은 변형 다섯 × 제안, 미로(braid) 변형 × 최단거리 · 로버 only | 9 회 모두 도착 |
| ⑥ `public_check6` (`cc70c8f` + 커밋 전 수정) | 앞뒤 1.2 m | `scn_wc_rp2_lowered` × 네 방식 | 4 회 도착. **뒤의 두 회(로버 only · 드론 only)는 과부하 속에서 돌아 버렸다** — 아래 |
| ⑦ `public_check7a` · `7b` · `7c` (같은 코드) | 앞뒤 1.2 m | 버린 것을 다시: `scn_wc_rp2_lowered` × 로버 only · 드론 only, `scn_wc_rp2` × 제안 · 드론 only, `scn_wc_sc3` × 드론 only | 5 회 모두 도착 |
| ⑧ `public_check8a` · `8b` (같은 코드, `planner_timeout:=12.0`) | 앞뒤 1.2 m | 설계한 두 맵 × 네 방식 | 8 회 모두 도착. 블록 맵의 지상 세 방식은 계획의 두 배 걸렸다 (아래) |

원본 아홉 맵의 표는 ③ 이고, `scn_wc_sc8` 의 제안 방식만 ④, `scn_wc_sc3` 은 ⑤ · ⑦, `scn_wc_rp2` 는 ⑦ 이다. ③ 의 나머지 맵은 계획이 1.7 s 안에
끝나 지나온 쪽 길이가 결과에 걸리지 않는다 (④ 의 미로 88.9 s · 변형 77.1 s 가 ③ 의 89.0 s · 76.5 s 와 0.6 s 안이다).

**과부하 속에서 돈 실행은 버렸다 (18:44 ~ 19:05).** ⑥ 의 뒤 두 회와 그 뒤에 돌린 네 회(`public_check6b`)는 실험 머신의 부하 평균이
2000 을 넘는 동안 돌았다 — 저장소 폴더 안에 파이썬 환경(파일 8 천 개)을 만들자 열려 있던 편집기가 파일 찾기 프로세스를 589 개 띄웠다 (4-10).
그동안 플래너의 탐색 속도가 절반(초당 6.7 만 → 3.5 만 노드)이 되어 `scn_wc_rp2` · 제안은 계획이 8 s 제한을 일곱 번 넘겼고 (180 s 걸릴 길에 306 s),
드론 only 들은 35~37 s 씩 더 걸렸다. 부하를 걷어 낸 뒤 ⑦ 로 다시 돌렸고 탐색 속도가 돌아온 것을 로그로 확인했다. 표에는 ⑦ 의 값만 썼다.

통로를 막은 변형 다섯 × 제안 방식 (⑤) — 계획은 플래너만 돌린 값:

| 맵 | 계획 | 실행 | 비행 (벽까지) | 문턱 | 이착륙 말고 선 곳 · 복구 | 계획 한 번 (가장 긴 것) |
|---|---|---|---|---|---|---|
| `scn_wc_sc8_blocked` | 7.11 Wh · 436 s | 7.22 Wh · 358 s · 127.7 m | 1 회, 1.11 m · 11.1 s (1.92 m) | 0.37 m/s 로 넘음, 직각에서 5.8° | 없음 | 3.81 s |
| `scn_wc_sc2a_blocked` | 4.06 Wh · 103 s | 4.18 Wh · 101 s · 29.0 m | 1 회, 1.15 m · 11.7 s (**0.54 m** — 폭 1.2 m 통로 안) | 0.38 m/s, 0.6° | 없음 | 1.32 s |
| `scn_wc_sc3_blocked` | 3.95 Wh · 91 s | 4.08 Wh · 94 s · 24.9 m | 1 회, 1.12 m · 11.7 s (0.97 m) | 0.37 m/s, 2.3° | 없음 | 0.64 s |
| `scn_wc_maze_perfect_blocked` | 4.17 Wh · 115 s | 4.27 Wh · 108 s · 31.3 m | 1 회, 1.09 m · 11.8 s (0.80 m) | 0.37 m/s, 8.0° | 없음 | 1.41 s |
| `scn_wc_maze_braid50_blocked` | 1.12 Wh · 122 s | 1.08 Wh · 101 s · 35.4 m | 날지 않고 돌아갔다 | 지나지 않는다 | 없음 | 0.41 s |

- 길이 하나뿐인 네 맵에서 제안 방식은 계획대로 바리케이드만 한 번 날아 넘고 (최고 0.85 m) 문턱을 멈추지 않고 밟았다 (몸체 중심 3.9~4.1 cm).
  진전 실패 · 복구 동작이 없다. 에너지는 계획보다 1.5~3.4 % 많다 (난 거리가 계획보다 조금 길다).
- 미로(braid) 변형의 세 방식 — **제안 1.081 Wh · 101.4 s** (35.4 m 를 돌아감), 로버 only 1.081 Wh · 98.4 s (같은 길),
  **최단거리 4.184 Wh · 100.5 s** (바리케이드를 날아 넘음, 벽까지 0.42 m, 그 뒤 문턱도 밟음). 제안 방식이 74 % 덜 쓰고 1 s 더 걸렸다.

선반을 낮춘 창고 `scn_wc_rp2_lowered` × 네 방식 (제안 · 최단거리는 ⑥, 로버 only · 드론 only 는 ⑦):

| 방식 | 계획 | 실행 | 지나간 법 |
|---|---|---|---|
| 제안 | 1.99 Wh · 217 s | **1.993 Wh · 184.2 s** · 64.9 m · 비행 0 회 | 낮은 선반을 돌아가고 문턱 둘을 밟았다 (직각에서 10~12°). 바깥 문의 문턱에서 '갈 수 있는 궤적 없음' 1 회 → 뒤로 물러나기 1 회 (3.5 s) |
| 로버 only | 1.99 Wh · 217 s | 1.968 Wh · 175.4 s · 64.2 m | 제안 방식과 같은 길. 복구 동작 없음 |
| 최단거리 하이브리드 | 6.83 Wh · 209 s | **7.001 Wh · 223.9 s** · 62.2 m · 비행 1 회 | 낮춘 선반을 4.31 m 날아 넘었다 (18.4 s, 선반 윗면에서 0.28~0.30 m 위). 사무실 바깥 문 앞에서 30 s 섰다 (진전 실패 1 · 뒤로 물러나기 1) — 벽에 붙는 경로가 문을 비스듬히(42°) 지난다 |
| 드론 only | 36.62 Wh · 128 s | 36.717 Wh · 152.5 s · 60.0 m | 전 구간 비행. 낮춘 선반과 1.2~1.5 m 짐 위를 지난다 (최고 1.85 m), 벽까지 0.34 m |

- **제안 방식은 최단거리보다 71.5 % 덜 쓰고 40 s 빨랐다** (빠른 것은 최단거리가 문 앞에서 선 탓이 크다 — 계획으로는 7 s 느리다).
  드론 only 보다는 94.6 % 덜 썼다.
- 문턱이 놓인 폭 1.2 m 문은 비스듬히 들어가면 한 번에 못 지날 수 있다 (제안 방식 1 회 복구, 최단거리 30 s). 문턱 없는 같은 문(`scn_wc_rp2`)은
  제안 방식이 복구 없이 지났다.

설계한 두 맵 × 네 방식 (⑧, `planner_timeout:=12.0` — 큰 맵이라 첫 계획이 8 s 에 가깝다):

| 맵 · 방식 | 계획 | 실행 | 지나간 법 |
|---|---|---|---|
| `scn_wc_sc8_x15_low` · 제안 | 8.22 Wh · 204 s | **8.496 Wh · 202.7 s** · 57.9 m · 비행 2 회 | 첫째 벽을 왼쪽 끝에서, 넷째 벽을 오른쪽 끝에서 넘었다 (각각 1.1 m · 뜬 시간 11.7~11.9 s). 가운데 두 벽은 틈으로 돌아갔다. 멈춤 · 복구 없음 |
| 〃 · 로버 only | 5.71 Wh · 623 s | 5.734 Wh · 495.6 s · 187.6 m | 지그재그를 다 달렸다. 복구 없음 |
| 〃 · 최단거리 하이브리드 | 15.49 Wh · 191 s | 16.075 Wh · 223.3 s · 52.2 m · 비행 4 회 | 벽 넷을 다 넘었다 (각각 1.5~1.7 m). 복구 없음 |
| 〃 · 드론 only | 29.80 Wh · 105 s | 29.885 Wh · 123.6 s · 48.0 m | 전 구간 비행 |
| `scn_wc_sc7b_steps` · 제안 | 1.00 Wh · 108 s | 1.071 Wh · **240.6 s** · 34.5 m | 블록 다섯을 밟았지만 **가장자리마다 섰다** — 1 s 넘는 멈춤 23 번(106 s), 진전 실패 4 · 복구 6 |
| 〃 · 로버 only | 1.00 Wh · 108 s | 1.057 Wh · 200.4 s · 34.0 m | 같은 길 — 멈춤 21 번(80 s), 진전 실패 3 · 복구 3 |
| 〃 · 최단거리 하이브리드 | 1.00 Wh · 108 s | 1.076 Wh · 197.3 s · 34.5 m | 같은 길 — 멈춤 21 번(68 s), 진전 실패 3 · 복구 3 |
| 〃 · 드론 only | 20.94 Wh · 73 s | 21.050 Wh · 90.5 s · 32.5 m | 전 구간 비행 |

- **`scn_wc_sc8_x15_low` 에서 제안 방식은 막히지 않았는데도 날았다 — 벽 넷 가운데 돌아가는 길이 긴 둘만.** 로버 only 보다 에너지를 48 % 더 쓰고
  2.4 배 빨랐다 (293 s 를 줄였다). 최단거리보다는 47 % 덜 쓰고 21 s 빨랐다 (비행 한 번에 변신 · 이착륙으로 20 s 남짓이 들어, 네 번 넘는 쪽이
  계획과 달리 더 느리다). 드론 only 보다는 72 % 덜 썼다. 네 방식의 결과가 모두 다르다. 계획이 도중에 뒤집히지 않았다 (비행 2 회 → 1 회 → 0 회로만 줄었다).
  첫 계획이 7.4 s 걸린다 — 제한 시간 8 s 로는 빠듯해 12 s 로 돌렸다.
- **`scn_wc_sc7b_steps` 는 실행에서 통하지 않았다.** 계획은 블록을 밟고 곧장 가는 108 s 인데 지상을 쓰는 세 방식이 197~241 s 걸렸다.
  블록(0.5~2 m 크기의 4 cm 판)에 비스듬히 올라설 때 한쪽 바퀴만 걸려 몸체가 기울고, 그때마다 섰다가 물러나 다시 간다 (기울기 차단 9~10 회).
  0.2 m 깊이의 문턱을 곧게 넘는 것은 되지만 넓은 판을 비스듬히 오르는 것은 지금의 지역 지도 · 컨트롤러가 다루지 못한다. **본실험에 쓰지 않는다.**

```bash
ARGS="use_prior_map:=true slam:=false global_sensors:=false planner_timeout:=8.0 controller_lookahead:=1.2"
python3 tools/run_batch.py --worlds scn_wc_sc4_blocked --planners proposed rover_only drone_only shortest_hybrid \
    --energy estimated_v1 --repeats 1 --run-timeout 700 --flight-backend gz_multicopter --launch-args "$ARGS" \
    --out benchmark/results/batch/public_variant_check3_20261201
python3 tools/run_batch.py --worlds scn_wc_sc4 scn_wc_sc2a scn_wc_sc3 scn_wc_maze_perfect scn_wc_maze_braid50 \
    scn_wc_sc7a scn_wc_sc7b scn_wc_rp2 scn_wc_sc8 --planners proposed drone_only \
    --energy estimated_v1 --repeats 1 --run-timeout 700 --flight-backend gz_multicopter --launch-args "$ARGS" \
    --out benchmark/results/batch/public_check3_20261201
```

**한계**

- 원본 아홉 맵은 방식 사이의 차이를 만들지 않는다. 차이를 보는 맵은 3-D · 3-H 의 우리 맵과 여기의 변형 · 설계한 맵이고,
  그것들은 우리가 고친 것이다. '공개 맵에서의 결과' 로 말할 수 있는 것은 원본 아홉 맵까지다.
- 벽을 넘을 수 있다고 가정한 계산(천장 3.5 m)은 플래너만 돌린 것이고 Gazebo 에서 그 높이로 날아 본 적은 없다 (`README.md`).
- 미로 두 개와 `RP2` 는 규칙 없이 고른 것이고, 미로와 `RP2` 의 출발 · 목표는 우리가 정했다.
- 제안 방식의 계획 시간은 '꼭 날아야 하는 자리가 목표 가까이에 있는 큰 맵' 에서 크게 늘어난다 (창고의 사무실 문을 막으면 12~13 s).
  휴리스틱이 필수 비행의 값을 모르기 때문이다 — 그런 변형은 쓰지 않았다.
- 시뮬 로봇은 v0 형상이다. 1.2 m 문과 통로를 지나는 것은 v0 의 폭(0.39 m)으로 본 것이다.
- Gazebo 실행은 조건마다 한 번이고, 원본 맵의 로버 only · 최단거리와 통로를 막은 변형의 다른 방식은 돌리지 않았다. 반복한 배치는 아직 없다.
- 공개 맵은 컨트롤러가 보는 길이를 1.2 m 로 줄여 돌린다. 우리 맵의 실험(기본 2.0 m)과 컨트롤러 설정이 다르다.

### 3-J. 실행을 3D 로 다시 보기 — 정지 그림과 영상 (2026-12-01)

시뮬은 화면 없이 돌리고, 그 기록(`runs/*.json`)을 따로 그린다. 다시 돌릴 필요가 없다. 발표 · 대표 그림용이다.

```bash
# 한 번만: 그리는 환경. ★ 저장소 폴더 밖에 둔다 (4-10) ★
python3 -m venv ~/.venvs/drobot-viz && ~/.venvs/drobot-viz/bin/pip install pyvista imageio imageio-ffmpeg

# 실행 하나 — 맵 전체 그림, 첫 비행을 가까이서 본 그림, 영상
~/.venvs/drobot-viz/bin/python benchmark/four_planner_lab/render_run_3d.py benchmark/results/batch/<배치> <맵> <방식> --video
# 배치 전체 — <배치>/render3d/ 에 그림들과 index.html (브라우저로 연다)
~/.venvs/drobot-viz/bin/python benchmark/four_planner_lab/render_batch_3d.py benchmark/results/batch/<배치>
```

- **`tools/run_batch.py` 가 배치를 마치면 자동으로 그린다** (`--render3d`, 기본: 조건마다 1 회차의 정지 그림 + 제안 방식은 영상).
  그리는 환경이 없으면 건너뛴다. 시뮬을 끈 뒤에 그리고, 다 그린 뒤에 돌아오므로 이어서 도는 배치와 겹치지 않는다. `--render3d off` 로 끈다.
- **로봇은 Gazebo 의 모델 그대로다** — `drobot_description` 의 URDF 와 메시를 읽는다. 몸체 자세는 기록의 odom (변신할 때 10.5 cm 내려앉는 것도
  기록에 있다), 팔 각도는 기록의 `arm_joints` 다. `record_run` 이 12-01 저녁부터 팔 관절 넷의 각도를 남긴다 (바뀔 때만).
  그 전의 기록은 몸체 높이에서 되짚는다: 팔이 접히면 바퀴 밑이 올라가 몸체가 그만큼 내려앉고 32° 에서 배가 닿는다 — 그때까지는 높이에서
  각도가 정확히 나오고, 배가 닿아 있는 동안(32~90°)은 서보 속도(0.5 rad/s)로 이어 그린다. 프로펠러는 그리지 않는다 (URDF 에 형상이 없다).
- **궤적의 색**: 주행 파랑, 비행 주황 (다른 그림과 같다), **턱을 밟고 지나가는 구간 초록** (`#00b894`). 초록은 색각 이상에서도 주황과
  갈리는 값으로 골랐다 — 순수한 초록은 적 · 녹 색각에서 주황과 구분되지 않는다.
- 영상은 주행을 8 배속, 변신 · 비행 · 턱 구간을 2 배속으로 돌리고 화면 아래에 시뮬 시간 · 모드 · 그때까지의 에너지를 적는다.
  에너지는 모델로 매긴 값을 시간에 나눠 쌓은 것이다 (끝 값이 `runs.csv` 와 같다). 따라가는 시점은 로봇이 벽에 가리면 위로 올라간다.
- `render3d/` 는 git 이 무시한다. 시뮬 로봇(v0)의 모습이지 논문의 기체(v1)가 아니다.
- **본실험 배치가 도는 동안에는 따로 돌리지 않는다** — GPU 와 코어 하나를 쓴다.

---

## 3-J. 2026-12-02 밤 — 논문용 재실행 전에 바꾼 것

12-02 배치 다섯(724 회, `d55eb11`, 중간 결과: `documents/reports/중간 결과 2026-12-02.md`)에서 찾은 것을 고치고
다섯 배치를 처음부터 다시 돌린다 (`dumps/run_paper_batches_20261203.sh` — 배치 이름 `*_20261203`).

| 바꾼 것 | 왜 | 커밋 |
|---|---|---|
| 드론 only: 공중 경로가 `/plan` 에 아직 없으면 이륙 전에 최대 2 s 기다린다 (`air_route_wait`) | 출발점이 곧 이륙점이라 `/plan` 이 오기 전에 이륙해 직선으로 날았다 — 4 회, SC3 막은 변형 1 회 실패 | `ff4e6d7` |
| 최단거리에도 벽 여유 비용 — 경로 전체(비행 구간 포함)에 (`distance_clearance`, `planner_variants.yaml`) | 모퉁이를 0.23~0.29 m 로 스쳐 공개 SC8 · SC3 에서 7 회 멈춤 실패. 주행에만 붙이면 복도 위를 날았다 | `e82d9a2`, `07142cd` |
| 비행 합류를 곧게 (`join_route`) | 계획 이륙점에서 0.1~0.3 m 옆에 서고 공중에서 옆걸음 → S 자 | `e82d9a2`, `07142cd` |
| 2 cm 턱의 추가 시간 0.03 -> 0.10 s | 턱 사다리 배치에서 잰 값 | `e82d9a2` |
| 비행 한 구간 최대 거리 5 -> 15 m (`robot_physical.yaml`) | 5 m 는 근거 없는 초기값 (REQUIREMENTS_TRACE D-11, 팀 합의) | `e82d9a2`, `5fb10e3` |
| `heuristic_map: true` (은서의 두 층 하한 지도) | 같은 길인데도 계획 시간만큼 로버보다 늦게 출발 (+2.1 s 중앙값) | `e6a0863` |
| `mode_switch.transform_time` 3.3 s (v0 · v1) | 비행 한 번이 계획 12.9 s · 실제 22.5 s — 변신(3.26 s x 2)이 모델에 없었다 | `e6a0863` |
| 국소 지도만 `max_step_height` 0.06 | 정확히 5 cm 턱이 254 로 찍혀 DWB 가 ~30 s 섰다 — 턱이 든 2 m 구간 40.8 -> 5.4 s (12-02 · 재실행 각 30 회 중앙값, 재실행은 멈춤 0) | `e6a0863` |
| 계획 제한 시간: 공개 맵 8 -> 12 s, 설계 맵 12 -> 20 s (배치의 `--launch-args`) | 최단거리의 계획이 길어졌다 (플래너만 최대 10 s) | 재실행 스크립트 |

확인 실행 (`benchmark/results/batch/fixcheck2_*` · `stepcheck*_20261202`, 조건마다 1 회): 14 회 모두 도착.
공개 SC8 최단거리 340 s (예전 3/3 실패), 넓은 혼합 맵 최단거리 11 m 한 번 비행, 5 cm 턱 멈춤 0.

**재실행 결과** (2026-12-02 23:39 ~ 12-03 23:53, 코드 `2062410`, 고친 파일 0): 다섯 배치 748 회, 도착 703 회.
못 간 45 회는 모두 지상 길이 없는 맵의 로버 only, 제안 방식은 187/187. 기동 실패로 다시 돌린 실행 5 회.
요약은 `benchmark/results/final_20261203/` (`tools/collect_final_results.py 20261203` 이 만든다), 해석은
`documents/reports/최종 결과 2026-12-03.md`. 실행마다의 기록 · 로그 · 3D 영상은 이 머신의 `~/drobot_final_20261203/` 에만 있다.

## 4. 함정 (전부 실제로 겪은 것)

### 4-1. Gazebo 가 조용히 멈춘다

증상: `gz 토픽 0`, `/clock` 안 나옴, Nav2 는 정상인데 아무것도 안 움직임.
로그 마지막 줄이 `Loading plugin [gz-rendering-ogre]`.

원인 두 가지를 찾아 고쳤다.

- **렌더 엔진 — 판단이 틀렸었다 (2026-10-02 정정)**: 처음엔 `ogre2` 가 RTX 5070 Ti 에서
  멈춘다고 보고 월드 12개를 `ogre`(v1) 로 바꿨다. 그런데 아래 `-u` 문제를 고친 뒤 다시 재니
  `ogre2` 가 3/3 정상이었다. 두 원인을 동시에 고쳐서 섞어 판단한 것이다.
  지금은 launch 가 `render_engine:=ogre2` 를 기본으로 월드 사본에 덮어쓴다 (track-b).
  `ogre`(v1) 는 RTX 4070 SUPER 에서 라이다가 모든 빔에 0.5 m 를 내 쓸 수 없었다.
- **실행 사용자 — 이것도 지금은 재현되지 않는다 (2026-10-02 정정)**: 처음엔 `-u` 로 띄우면
  멈추고 root 면 된다고 봤다. ogre2 기준으로 `-u` 도 3/3 정상이었다.
  그래도 시뮬은 root 로 띄운다 — 붙는 도구(mode_manager·record_run·확인 명령)가 전부
  root 라서 같은 사용자여야 하기 때문이다 (4-9). **빌드는 `-u` 를 유지한다**
  (산출물이 root 소유가 되면 호스트에서 못 지운다).

재발하면 진단 스크립트를 쓴다.

```bash
docker exec drobot_ros2 bash /app/tools/diag_gz.sh world   # 월드만
docker exec drobot_ros2 bash /app/tools/diag_gz.sh file    # + 로봇(-file)
docker exec drobot_ros2 bash /app/tools/diag_gz.sh topic   # + 로봇(-topic)
```

**이미 제거한 가설 — 다시 밟지 말 것**: LD_LIBRARY_PATH, GZ_SIM_RESOURCE_PATH,
HOME, 브리지와 카메라 구독, WorldControl unpause, 스폰 타이밍, 스폰 방식,
UID 그룹과 /dev/dri 권한, 컨테이너·GPU 재시작, 노드 기동 지연.

### 4-2. 고친 게 반영 안 된 채로 시험하게 된다

오늘 세 번 당했다. 매번 "고쳤는데 안 된다" 로 한참을 돌았다.

- `PKGS` 에 패키지가 빠져 있어 설치본이 안 바뀜 → `drobot_bringup`·`description` 추가함
- 데탑이 옛 브랜치에 있었음 → **`git pull` 먼저**
- `worlds/` 가 rsync 제외였음 → 제외를 풀고 LFS 포인터 검사로 대체함

**바꾼 걸 시험하기 전에 설치본에 들어갔는지 확인하는 습관을 들일 것.**

```bash
grep -m1 render_engine ~/Desktop/drobot-research/sim.log   # [INFO] render_engine=ogre2 -> ...
```

월드 파일에는 아직 `ogre` 가 적혀 있지만 launch 가 사본을 만들어 덮어쓴다.
그래서 설치본 월드를 grep 하면 안 되고, 실제로 쓴 값은 `sim.log` 에서 본다.

### 4-3. 파이프에 물리면 출력이 안 보인다

`ros2 topic hz`, `ros2 topic echo`, `gz sim` 을 `| head` 나 `| grep` 에 물리면
블록 버퍼링 때문에 `timeout` 으로 죽일 때 출력이 통째로 사라진다.
**파일로 받고 나서 읽을 것.**

```bash
timeout 6 ros2 topic hz /clock > /tmp/hz.txt 2>&1; cat /tmp/hz.txt
```

`--once` 는 정상 종료하므로 파이프에 물려도 된다.

### 4-4. pkill 이 자기 자신을 죽인다

`pkill -f "gz sim"` 은 명령줄에 "gz sim" 이 들어 있는 **자기 셸까지** 죽인다.
대괄호를 쓴다: `pkill -f "gz[ ]sim"`.

### 4-5. GUI 는 원격에서 쓰지 말 것

Gazebo GUI + RViz 가 X 서버와 GPU 를 점유해 원격 데스크톱 입력이 먹통이 되고
SSH 까지 끊긴 전례가 두 번 있다. 데탑 앞에 직접 앉아 있을 때만 쓴다.

이미 떠 있는 headless 서버에 GUI 만 붙이려면 (서버는 그대로 산다):

```bash
docker exec -it -e DISPLAY=:0 drobot_ros2 bash -lc '
  source /opt/ros/jazzy/setup.bash
  ruby /opt/ros/jazzy/opt/gz_tools_vendor/bin/gz sim -g --force-version 8
'
```

---

## 4-6. 화면으로 보기 (Gazebo / RViz)

둘 다 **이미 떠 있는 시뮬에 붙는** 방식이다. 시뮬을 다시 띄울 필요 없고,
창을 닫아도 서버는 계속 돈다. 실패하면 Ctrl+C 로 빠지면 된다.

⚠ **원격 작업 중이면 쓰지 말 것** (4-5 참고). 데탑 앞에 앉아 있을 때만.

### RViz — 로봇·맵·경로·TF (이쪽을 먼저 권함)

```bash
docker exec -it -e DISPLAY=:0 drobot_ros2 bash -lc '
  source /opt/ros/jazzy/setup.bash && source /app/install/setup.bash
  rviz2 -d /app/src/drobot_bringup/config/navigation/display.rviz --ros-args -p use_sim_time:=true
'
```

보이는 것: RobotModel · LaserScan · Map · Path · TF · MarkerArray(시작/목표)

`use_sim_time:=true` 를 빼면 안 된다. TF 는 시뮬 시각으로 찍히는데 RViz 가 벽시계로
찾아서 로봇 모델이 '변환 없음' 으로 나온다 (런치는 이 값을 넘기지만 따로 붙일 때는 직접 줘야 한다).

경로 비교만 볼 때는 전용 설정이 있다.

```bash
  rviz2 -d /app/src/drobot_bringup/config/navigation/paths_view.rviz --ros-args -p use_sim_time:=true
```

### Gazebo GUI — 3D 월드

```bash
docker exec -it -e DISPLAY=:0 drobot_ros2 bash -lc '
  source /opt/ros/jazzy/setup.bash
  ruby /opt/ros/jazzy/opt/gz_tools_vendor/bin/gz sim -g --force-version 8
'
```

`-g` 는 **GUI 만** 띄워서 돌고 있는 서버에 붙는다.

창이 안 뜨거나 멈추면 GUI 쪽 렌더 엔진이 `ogre2` 라서일 수 있다
(센서용은 월드에서 `ogre` 로 고쳤지만 GUI 는 별도 설정을 쓴다).

```bash
  ruby /opt/ros/jazzy/opt/gz_tools_vendor/bin/gz sim -g --render-engine ogre --force-version 8
```

### 화면이 안 뜰 때

```bash
echo $DISPLAY                       # 호스트의 디스플레이 번호 확인
xhost +local:docker                 # 컨테이너에 X 접근 허용 (호스트에서)
```

`DISPLAY` 가 `:0` 이 아니면 위 명령의 `-e DISPLAY=:0` 을 그 값으로 바꾼다.

### 멈췄을 때 복구

```bash
./sync.sh stop        # SSH 로 들어가서
```

---

## 4-7. 높이나 cost 가 이상할 때

2026-10-02 에 빈 바닥이 0.25 m 로 보여 하루를 썼다. 원인은 URDF 의
`base_footprint` 높이였다 (HANDOFF 2절).

**URDF 를 바꿨으면** 맥에서 바로 확인한다 (ROS 불필요). `OK` 가 나와야 한다.

```bash
python3 tools/urdf_ground_check.py
```

**센서 점이 전역 어디에 떨어지는지** — 빈 바닥은 z ≈ 0 이어야 한다.

```bash
python3 /app/tools/cloud_probe.py --frame map --min-z -0.5 --max-z 3.0
```

**costmap 값을 읽을 때** — `/global_costmap/costmap` 토픽은 쓰지 말 것.
Nav2 가 0~255 를 0~100 으로 환산해서 rover(100)=39, fly_over(200)=77, LETHAL=100 으로
보이고 inflation 과 구분이 안 된다. 프로브는 원본(`costmap_raw`)을 읽는다.

```bash
python3 /app/tools/costmap_probe.py --x0 2.12 --y0 1.5 --x1 2.12 --y1 5.0              # master — 플래너는 충돌만 본다
python3 /app/tools/costmap_probe.py --topic /global_costmap/elevation_layer_raw \
  --x0 2.12 --y0 1.5 --x1 2.12 --y1 5.0                                                # 플래너가 읽는 지형 등급
python3 /app/tools/costmap_probe.py --mode elevation --x0 2.12 --y0 1.5 --x1 2.12 --y1 5.0   # 높이 (m)
```

플래너는 지형을 `elevation_layer_raw` 에서, 충돌(253·254)만 master 에서 읽는다.
같은 칸이 master 에서는 `free` 인데 지형 격자에서는 `미관측` 일 수 있다 —
장애물 윗면이 그렇다. 플래너는 그런 칸으로 주행은 하지만 착륙은 하지 않는다.

`elevation_grid` 는 cost 가 아니라 **높이**다 (`--mode elevation`).

**플래너가 '해 없음' 을 낼 때** (2026-11-29) — 플래너가 그 순간의 master·레이어별 cost,
높이, 지상·이륙·착륙 가능 칸, 탐색이 닿은 칸을 `dumps/planfail/planfail_*.bin` 에 남긴다
(`failure_dump_dir`, 실행한 위치 기준 — 저장소 루트에서 띄울 것. 한 번 띄울 때 최대 20 개).
로그에 `해 없음 순간의 지도·탐색 범위를 남겼다: …` 가 찍히면:

```bash
python3 tools/plan_failure_view.py dumps/planfail/planfail_<시각>_1.bin --around 11.6 9.3 --radius 2
```

탐색이 닿은 영역(파랑 지상 · 주황 공중) 바로 바깥의 막힌 칸(빨강)이 왜 막혔는지
(어느 레이어의 253·254 인지, 여유 부족인지) 개수로 찍고 같은 이름의 `.png` 를 남긴다.
타임아웃·취소는 남기지 않는다 — 막힌 게 아니라 시간이 모자란 것이다.

---

## 4-8. 시뮬을 두 개 띄우면 시간이 거꾸로 간다

2026-10-02 에 겪었다. 헤드리스 시뮬(`sync.sh sim`)이 떠 있는 채로 GUI 런치를 하나 더
띄웠더니 Gazebo 서버와 브리지가 둘씩 생겨 `/clock` 이 두 값을 오갔다.

증상: 모든 노드가 `Detected jump back in time. Clearing TF buffer.` 를 초당 수백 번
낸다. RViz 는 그때마다 리셋돼 **로봇 모델이 처음엔 보이다가 사라진다.**
EKF·SLAM·Nav2 도 두 벌이라 무엇을 재든 믿을 수 없다.
기동 중에 겹치면 Nav2 기동이 실패한다 (`Failed to bring up all requested nodes.
Aborting bringup.`). bt_navigator 가 inactive 로 남아 **RViz 의 Goal Pose 가 먹지 않는다.**
나중에 두 번째 런치를 꺼도 이 상태는 돌아오지 않는다 — 다시 띄워야 한다.

`sync.sh sim` 끼리는 안 겹친다 (`stop_sim` 이 먼저 다 죽인다). 겹친 건 `sync.sh` 를 거치지
않고 `ros2 launch` 를 직접 띄웠을 때다. 런치는 `sync.sh` 로만 띄운다.

확인:

```bash
docker exec drobot_ros2 bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 topic info /clock | grep Publisher'
# Publisher count: 1 이어야 한다
docker exec drobot_ros2 bash -c 'ps -eo pid,lstart,cmd | grep "[g]z sim"'   # 한 줄이어야 한다
```

화면이 필요하면 **새로 런치하지 말고 떠 있는 시뮬에 붙는다** (4-6). 처음부터 GUI 로
띄우려면 `./sync.sh stop` 으로 끈 다음 `./sync.sh sim <world> <planner> gui`.

---

## 4-9. ROS 노드는 같은 사용자로 띄운다

2026-10-02 에 겪었다. 시뮬(root) 에 record_run 을 `-u`(사용자)로 붙였더니 액션 서버는
'발견' 했지만 토픽을 하나도 못 받았고, 보낸 목표는 bt_navigator 에 닿지도 않았다
(bt_navigator 로그에 수신 기록 없음). 반대로 사용자로 띄운 시뮬에 root 쪽 `ros2 lifecycle get`
은 빈 응답이었다. DDS(공유메모리) 가 다른 사용자끼리 통신하지 못한 것으로 본다.

규칙: 시뮬·mode_manager·record_run·확인 명령은 전부 `docker exec drobot_ros2 ...`
(= root) 로. `-u` 는 빌드에만 쓴다. 결과 파일은 끝나고 `chown` 한다 (`sync.sh run` 이 그렇게 한다).

---

## 4-10. 시뮬이 도는 동안 저장소 폴더 안에 파일을 한꺼번에 많이 만들지 않는다

2026-12-01 18:44 에 저장소의 `dumps/` 안에 파이썬 환경(venv, 파일 8 천 개 · 1 GB)을 만들었다. 저장소를 열어 둔 VS Code 의 확장이
파일이 바뀔 때마다 테스트 파일 찾기(`rg --files ... --no-ignore --follow`)를 다시 돌리는데, 그것이 **589 개** 한꺼번에 떴다.
부하 평균이 2600 까지 올라 20 분 동안 내려오지 않았고, 그동안 돌린 Gazebo 실행 여섯 회는 플래너가 절반 속도로 돌아 쓸 수 없었다
(계획 제한 시간 초과 · 복구 동작 — 3-I 의 '과부하 속에서 돈 실행은 버렸다').

- `git` 이 무시하는 폴더(`dumps/`)여도 편집기는 본다. venv · `pip install` · 압축 풀기처럼 파일이 수천 개 생기는 일은 **저장소 밖**에서 한다
  (3D 그리는 환경은 `~/.venvs/drobot-viz`).
- 결과가 이상하면 시뮬 로그에서 플래너의 탐색 속도를 본다 — `경로 생성: ... N 노드 확장, ... s` 의 N ÷ 시간. 제안 방식이 평소 초당 6.7~7.5 만 노드다.
  `uptime` 의 부하 평균과 `pgrep -c -x rg` 도 같이 본다.
- 남은 검색 프로세스는 `pkill -x rg -P <VS Code 의 node 서비스 pid>` 로 끝낼 수 있다 (파일 목록을 뽑는 일이라 죽여도 잃는 것이 없다).

## 5. 지금 알려진 문제

| 트랙 | 문제 | 상태 |
|---|---|---|
| A | 빈 바닥이 0.25 m 로 측정돼 fly_over 로 분류됨 — URDF `base_footprint_joint` z=0.25 가 원인 (gz 실측 z=-0.2518) | 수정, 시뮬 검증 완료 |
| 공동 | 카메라(실제 0.36 m)가 0.5 m 장애물 윗면·뒤를 못 봄 → 착륙만 관측 칸으로 제한했다 | **대가: 카메라보다 높은 장애물 뒤로는 날아서 착륙할 수 없다.** 비행이 거의 안 나올 수 있음 — 팀 결정 필요 (HANDOFF 2-2) |
| B | 플래너가 inflation 값을 지형 등급으로 읽음 — 벽에서 0.45 m 이내가 fly_over 로 읽힘 | 수정, 테스트·시뮬 확인 |
| B | 출발 칸이 벽 옆(253)이면 계획 실패 (위 수정의 부작용) | track-b 에서 출발점 0.35 m 안 253 완화. 테스트 없음 |
| B | 컨트롤러에 듬성한 꺾임점 + yaw 0 경로를 넘겨 로봇이 좌우로 흔들림 | track-b 에서 0.05 m 간격·진행 방향 yaw 로 수정 (회전만 76% -> 7%, B 측정) |
| A | ElevationLayer 가 rolling window 를 지원하지 않아 local costmap 에 높이가 엉뚱하게 쌓임 | track-b 에서 local costmap 에서 제외 (회피). `updateOrigin` 구현이 근본 해결 |
| B | derived 에서 출발→목표 19.4 m 를 한 번에 날았다 / 휴리스틱이 admissible 하지 않았다 | track-b 에서 비행 1구간 5 m 제약 + 휴리스틱 하한 수정 |
| B | 경로가 상자·벽에 붙어 로봇이 상자 모서리에 박혔다 (3회 중 2회) | **수정** (`fix/path-clearance`) — 3회 모두 충돌 없음, 상자까지 0.65 m 이상 |
| C | 비행 착륙 직후 aborted (1회) | 원인 미확인 — 로그를 남기며 재현 필요 |
| 공동 | `xy_goal_tolerance: 0.75` 라 목표 0.75 m 앞에서 succeeded | **0.30 으로 수정** (checker·DWB 둘 다) — 0.27~0.28 m 에서 도착 |
| A | 목표 표시 원판(goal_marker)이 지형으로 읽혀 목표 칸이 막힌다 → 목표가 0.3~0.4 m 옮겨짐 | **원판 2 mm 로 수정** (생성기 + 월드 6개) |
| B | medium_open 에서 로봇이 한 곳을 맴돈다 | 원인: 계획 시간 초과 → 복구가 costmap 삭제 → ElevationLayer 기억 소실 → 벽 뚫는 경로. `clear_on_reset: false` 로 맴돌기는 없앰 |
| B | **벽을 아는 미로(medium_open)에서 우회 경로를 2 s 안에 못 찾는다** → aborted | 진짜 병목. 휴리스틱 개선·timeout 등 결정 필요 (HANDOFF 0-3) |
| 공동 | launch 가 출발점 (2, 1)·마커 목표 (2, 10) 를 모든 월드에 고정 — `spawn_positions.yaml` 을 안 읽는다 | 미수정 |
| B | 경로 여유 비용이 계획 시간을 2~7 배 늘린다 (휴리스틱에 안 들어감) | 큰 맵에서 가중치·timeout 조정 검토 |
| B | 플래너가 21 cm 구간에 이착륙을 건다 (전환 1회 11.2 Wh) | 바닥 수정 후 재측정 필요 |
| B | 재계획이 잦고 전환점이 매 계획마다 튄다 | 바닥 수정 후 재측정 필요 |
| B | 착륙점이 장애물 한가운데로 잡힌다 | 원인은 미관측 → free. 위 착륙 제한으로 대응, 재측정 필요 |
| 공동 | 설정 파일의 에너지 값 31개가 전부 버려져 `DROBOT_ENERGY=derived` 가 적용되지 않았다 (이전 derived 기록은 default 로 계획된 것) | 수정 (`fix/floor-offset`) — derived 결과는 다시 낼 것 |
| B | `scripts/test_maps.py` 린터 실패 (flake8 94 · pep257 2, 대부분 작은따옴표 규칙) | 동작 무관, 미수정 |
| A | 렌더 엔진 — RTX 5070 Ti 에서 ogre2 가 멈춘다던 판단 | 틀렸음. ogre2 3/3 정상 (2026-10-02). 기본값 ogre2 |
| 공동 | `angular_dist_threshold: 0.1`(5.7°)이라 제자리 회전이 수렴하지 못하고 yaw 회전이 과다했다 | 0.785(45°)로 수정 (`fix/floor-offset`), 재측정 필요 |
| 공동 | 규약은 TF 를 `base_link` 로 정했는데 실제는 `base_footprint` (바닥 수정 후 둘은 같은 자리) | 문서만 맞추면 됨 |
| C | `sync.sh stop` 이 mode_manager·record_run 을 안 꺼서 관리자가 중복됐다 / `sync.sh run` 이 record_run 을 `-u` 로 띄워 통신 불가 / mode_manager 없이 돌아 비행이 실행되지 않았다 | 수정 (2026-10-02) |
| C | INA226 실측 — 지금은 `reference_power.yaml` 추정값 | Phase 2 |
| A | LiDAR 점이 칸 경계에 놓인 장애물 면의 바닥 쪽 칸을 LETHAL 로 찍는다 → 그 줄 위로 비행도 못 넘고, 벽이 한 칸 두꺼워진다 (`scn_loop` 첫 계획이 69 m 우회) | 미수정. 방식 비교 실험은 `global_sensors:=false` 로 돈다 (3-G) |
| A | 카메라가 잰 바닥 높이가 거리에 비례해 뜬다 (9 m 에서 6 cm) → 먼 바닥이 단차로 읽혀 통로가 닫힌다 (`scn_tall` · `scn_detour`) | 미수정. 위와 같다 |
| B | 스무딩의 직선 지름길이 비행 구간을 검사할 때 중심 칸의 높이만 봐서, 탐색이 몸체 반경(0.35 m)만큼 떨어뜨린 비행 경로를 넘을 수 없는 벽 한 칸 옆으로 다시 당겼다 (`scn_tall` · 드론 only: 3 m 벽 모서리에서 0.09 m — 물리 비행에서 몸체가 벽에 닿아 170° 돌았다) | **수정** (2026-11-30, `airOkAtZ`) — 0.34 m, 3/3 회 닿지 않음. 여유는 몸체 외접 0.30 m 에서 5 cm 뿐이다 |
| A | 턱을 넘으면 로봇이 30 s 씩 선다. 넘는 동안 몸체가 기울어도 (2 cm 문턱 ±4.9°, 4 cm ±10°) TF 는 EKF two_d_mode 라 그걸 모른다 → 그동안의 카메라 점이 앞쪽 바닥을 −0.19 ~ +0.17 m 로 옮긴다. 높이 통계는 쌓이기만 해서 그 칸들이 지역 지도에서 '거칠다 · 높다' 로 막히고, 카메라가 다시 못 보는 0.83 m 안의 칸은 복구가 지도를 지울 때까지 남는다. 복구의 후진이 뒷바퀴를 턱에 다시 올려 한 번 더 선다 | **수정** (2026-11-30, `level_gate`) — 기울어 있는 동안의 센서 점을 버린다. 4 cm 문턱: 126.6 s (정지 47 %) → 53.5 s (정지 0 %). 3-H |
| A | 단차 한계가 5 cm 인데 2.7 cm 턱부터 막힌다 — 3x3 평면 경사가 수직 턱 h 를 atan(h / 0.1 m) 로 읽는다 (REQUIREMENTS_TRACE F-1) | **수정** (2026-11-30, `traversability.step_span`) — 축간 거리 안에서 5 cm 이하만 오르는 곳에는 경사 규칙을 적용하지 않는다. 플래너 단독: 2 · 4 · 5 cm 문턱은 곧장, 6 · 10 cm 는 우회. 3-H |
| B | 5~15 cm 턱을 돌아가는 경로가 턱 끝에 바짝 붙어 로봇이 거기 낀다 (10 cm 턱: 185 s 시간 초과). 그런 칸은 등급이 fly_over 인데 높이는 주행 가능 높이(0.15 m) 아래라, 높이만 보는 경로 여유 지도에서 장애물이 아니었다 | **수정** (2026-11-30, `ProblemSpec::groundObstacle`) — 우회·하이브리드에서는 등급도 본다. 10 cm 턱 68.0 s, 6 cm 턱 67.8 s (정지 0 %) |
| B | 경로가 얇은 벽 끝을 U 자로 돌면 컨트롤러(DWB)가 제자리에 선다 — 2 m 앞의 경로 끝(지역 목표)이 벽 건너편에 놓여, 경로를 따라갈수록 거기까지의 거리가 는다 (`scn_wc_maze_perfect`: 68 s 에 서서 705 s 시간 초과) | **피해 가는 인자** (2026-12-01, `controller_lookahead:=1.2`) — 88.8 s 에 도착. 기본값(2.0 m)은 그대로다. 3-I |
| A | 한계와 같은 5 cm 턱 앞에서 한 번 선다 (26 s, 전체 93 s) — 카메라가 잰 높이가 한계에 걸쳐 지역 지도에서 막혔다 풀린다. 축간 거리보다 깊은 단(깊이 1 m)도 4 cm 에서 단 위에 26 s 선다 (전체 96 s) — 단 위에 수평으로 서면 TF 가 그 높이를 몰라 앞쪽 바닥을 4 cm 낮게 잰다 | 미수정. 턱 맵은 4 cm · 깊이 0.2 m 로 잡았다 (3-H) |
| 공동 | `scn_*` 월드에는 Gazebo IMU 시스템이 없어 `/imu` 가 나오지 않는다 (EKF 는 `/odom` 만으로 돈다) | 관찰. `level_gate` 는 그래서 `/odom` 의 자세에서 기울기를 읽는다 |
| C | 물리 비행에서 Nav2 가 로봇이 목표 위에 오는 순간(아직 떠 있다) 성공을 낸다 → 기록이 착륙 전에 끝나고 그 비행의 에너지가 0 으로 매겨졌다 | **수정** (2026-11-30) — record_run 이 지상 모드로 돌아올 때까지 기록한다 (3 절) |

상세와 근거는 `HANDOFF.md` 2절·3절.
