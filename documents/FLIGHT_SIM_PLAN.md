# 시뮬 물리 비행 구현 계획 (eunseo 기준)

작성 2026-11-29 · 브랜치 `flight-sim` (= `eunseo` `cd30212` 에서 분기)

비행 방식은 **가상 로터**다. 로터 4개를 팔이 아니라 몸체에 고정하고 보이지 않게 둔다.
Gazebo 내장 `MulticopterMotorModel` ×4 + `MulticopterVelocityControl` 로 실제 추력·자세 제어를 한다.
변신(팔)과 비행 물리는 떼어 놓는다. 이 방식은 `track-b` 에서 시험해 봤다 (`a768c7d`, 아래 F-1).

---

## 0. 지금 상태 — 무엇이 있고 무엇을 바꾸나

eunseo 에는 비행 **순서**가 다 있다. 비어 있는 것은 **실제로 날리는 부분** 하나다.

| 단계 | 담당 | 상태 |
|---|---|---|
| 전환점 도달 → 정지 (STOPPING) | `mode_manager` · `switch_tracker` | 구현됨 |
| 드론 변신 `/transform_to_drone` | `transform_manager` (`flight_sequence.run_segment` 가 부름) | 구현됨 |
| **비행 구간 실행** | `backends.py` → `GazeboBackend` | **운동학 재생** — `set_pose` 로 자세를 박는다. 추력 없음 |
| 로버 변신 `/transform_to_rover` | `transform_manager` | 구현됨 |
| 비행 중 Nav2 멈춤 | `drobot_nav2_plugins` `FlightModeWatcher` (`/mode_state`) | 구현됨 |
| 공중 경유점·착륙 방향 | `flight_profile.air_route_from_path` (`/plan` 의 z>0 구간) | 구현됨 (`f7232fa`) |
| 이착륙점 여유 0.45 m · 비행 몸체 반경 0.35 m | 플래너 | 구현됨 (`80062a6`, `bab8241`, `68f8a01`) |

바꾸는 것: **백엔드 하나** (`Backend.execute(seg, log, sleep) -> bool`).
`flight_sequence` 의 순서와 실패 처리(변신 실패 → 안 뜸 / 비행 실패 → 로버 복귀 / 같은 자리 3회 → 중단)는 그대로 쓴다.

참고로 지금 eunseo 의 운동학 재생은 `/world/<이름>/set_pose` 가 ROS 브리지에 없어 gz CLI 로 떨어지고,
`flight_style` 을 `animate` 에서 `hop`(순간이동)으로 낮춘다. 물리 비행으로 바꾸면 이 경로는 비교 기준으로만 남는다.

### 백엔드가 받는 것 — `FlightSegment`

| 필드 | 뜻 | 물리 비행에서 쓰는 법 |
|---|---|---|
| `x0, y0` → `x1, y1` | 이륙점 → 착륙점 (map) | 위치 목표의 시작·끝 |
| `waypoints` | 플래너 공중 경로의 경유점 | 순항 중 따라갈 꺾인 경로 |
| `altitude` | 비행 고도 | 이륙 목표 z (F-2 에서 기준면 확인) |
| `yaw`, `landing_yaw` | 이륙 방향, 착륙 방향 | 요 각도 목표 |
| `takeoff_time`, `landing_time`, `speed` | 0.5 m/s, 5 s, 4 s (energy_params 와 같음) | 기준 궤적의 시간 |

`flight_profile.pose_at(seg, t)` 가 "t 초에 있어야 할 자리" 를 이미 낸다.
**물리 백엔드는 이것을 기준 궤적으로 쓰고, 실제 위치가 따라가게 제어한다.**

---

## 1. 단계별 작업

### F-1. 가상 로터 모델 (0.5~1일) — track-b 에서 가져와 다시 잰다

`a768c7d` 를 cherry-pick 한다 (`flight-sim` 에 충돌 없이 적용됨을 확인).

- `rotors.xacro`: 로터 4개(visual·collision 없음, 질량 5 g), 반경 0.18 m X 배치,
  제어 기준 링크 `flight_com` (원점 = 질량중심, `preserveFixedJoint`)
- `gazebo.xacro`: OdometryPublisher `dimensions 3` (`/odom` 에 z). EKF 는 `two_d_mode` 라 지상 주행에 영향 없음
- `ros_gz_bridge.yaml`: `/drobot/cmd_vel` (Twist, 몸체 프레임) · `/drobot/enable` (Bool)
- `tools/rotor_layout.py`: 두 자세의 질량중심·팔 끝 계산

**다시 잴 것** — eunseo 는 모델이 다르다.
- 팔 관절 마찰 5 → 0.1 N·m, PID 20 → 100 (`4c11639`): 팔이 목표각까지 펴진다.
  track-b 에서 계산한 드론 자세 질량중심에 맞추면 오히려 나빠졌던 원인(팔이 덜 펴짐)이 줄었을 것이다.
- 좌우 바퀴 높이 맞춤 (`5a1ed4e`).
- 시험: 빈 월드에서 `transform_to_drone` 한 뒤 → 이륙 → 호버 10 s → 하강.
  명령 0 에서 수평 드리프트와 요 rate 를 잰다 (track-b: 0.12 m/s 빈 월드, 0.45 m/s base_map).
  `flight_com` 을 두 자세의 가운데 (0.007, 0) 와 드론 자세 질량중심 중 나은 쪽으로 정한다.

완료 기준: 호버 기울기 < 3°, 착지 후 모터 끄기·로버 변신까지 넘어지지 않음.

**결과 (완료 2026-11-29)** — `ff659cc` (cherry-pick) + 기준점 조정

- eunseo 모델 질량중심: 로버 (+0.0069, −0.0023) / 드론 (+0.0069, **+0.0013**) — 바퀴 높이 수정으로 y 가 2.1 → 1.3 mm.
- 팔 4개 모두 1.5708 rad 에 정확히 닿는다 (`/joint_states`). track-b 와 달리 계산한 질량중심이 맞는다.
- `flight_com` 을 드론 자세 질량중심 (0.0069, 0.0013) 으로 — 빈 월드 3회 반복:

  | 기준점 | 이륙 중 옆으로 | 호버 드리프트 | 요 rate |
  |---|---|---|---|
  | (0.007, 0.000) | 0.39 m | 0.165 m/s | 0.84 °/s |
  | **(0.0069, 0.0013)** | **0.02 m** | **0.007 m/s** | **0.09 °/s** |

- 빈 월드 전체 주기 (팔 펴기 → 이륙 → 호버 → 전진 → 정지 → 하강 → 착지 → 끄기 → 팔 접기):
  비행 중 최대 기울기 2.8°, 팔 접은 뒤 z 0.00 · roll 0.3° (로버 자세 정상 복귀).
  최대 roll 22° 는 땅 위에서 팔을 펼 때 몸체가 기우는 것 — 비행과 무관.
- `base_map_h0.5` 전체 시뮬 (Nav2·브리지, `slam:=false`), rclpy 로 시각 맞춰 명령:
  1.00 m 에 수렴, 6 s 호버 수평 0.03 m, 전진 0.3 m/s 4 s → 약 1 m, 정지 1 s 안, 기울기 ≤ 0.2°.
  시험 경로를 상자 가장자리(y 3.97) 위로 잡아 내려앉다 상자 모서리(0.5 m)에 걸쳤다가 미끄러져 내려왔다 —
  충돌 물리는 정상. 실제 비행에서는 F-2 SETTLE 과 플래너 착륙점 여유(0.45 m)가 막아야 한다.
- 주의: `ros2 topic pub` / `echo` CLI 는 실행마다 1~2 s 지연이 있어 명령 시간이 늘어난다
  (CLI 로 시험하다 2.9 m 까지 올라감). 시험은 rclpy 로 sim time 에 맞춰 보낸다.
- 위치 루프가 없어도 드리프트가 거의 없지만, 외란(접촉·바람 없음 가정) 대비로 F-2 의 PI 는 그대로 둔다.

### F-2. 물리 비행 백엔드 `GzMulticopterBackend` (3~4일) — 핵심

gz 제어기는 **속도만** 맞추고 적분항이 없다. 위치를 붙잡는 바깥 루프가 꼭 필요하다
(track-b 의 base_map 시험에서 위치 루프 없이 호버하다 0.45 m/s 로 흘러 벽에 부딪혔다).

**구조** (지금 `backends.py` 와 같은 원칙: ROS 를 모르는 로직 + 주입받는 입출력)

- `flight_controller.py` (새 파일, ROS 모름)
  - 입력: 기준 자세 `pose_at(seg, t)`, 실제 상태 (x, y, z, yaw, 속도)
  - 출력: 몸체 프레임 속도 명령 (vx, vy, vz, yaw_rate)
  - 수평·수직: **PI** + 기준 궤적의 속도 feedforward. 속도·가속 제한
  - 요: 각도 P → yaw rate (이륙 `seg.yaw`, 착륙 `seg.final_yaw`)
  - map 프레임 속도를 현재 요로 돌려서 몸체 프레임으로 보낸다
- 단계: `ENABLE → TAKEOFF → CRUISE → SETTLE (착륙점 위 호버) → DESCEND → TOUCHDOWN → DISABLE`
  - SETTLE: 착륙점에서 수평 오차 < 0.10 m, 속도 < 0.1 m/s 가 0.5 s 유지되면 내려간다
    (mode_manager 의 `arrival_radius` 0.35 m, 착륙점 여유 0.45 m 안에 들어야 한다)
  - TOUCHDOWN: 하강 명령 중 z 가 더 안 내려가고 |vz| < 0.05 m/s 가 0.5 s → 착지.
    **착지 확인 전에는 모터를 끄지 않는다** — 공중에서 끄면 그대로 떨어진다 (track-b 에서 확인)
- 실패 판정 → 그 자리 호버 → 수직 하강 → `False` (로버 복귀는 `flight_sequence` 가 한다)
  - 추종 오차 > 0.5 m, 기울기 > 30°, 단계마다 시간 초과
- `make_backend("gz_multicopter", ...)` + `mode_switch_params.yaml` 의 `backend` 값으로 고른다.
  기존 `sim`(운동학 재생)은 그대로 둔다 — 비교 기준.
- `mode_manager` 쪽: 최신 `/odom` 을 주는 함수, `/drobot/cmd_vel`·`/drobot/enable` 퍼블리셔를 넘긴다.
  **시간은 노드 시계(sim time)로** 잰다. 지금 `execute` 는 `time.sleep`(벽시계)을 받는데,
  RTF < 1 이면 벽시계 기준 타이밍이 어긋난다.

**확인할 것**
- `seg.altitude` 의 기준 — 지면 기준인지 map z 인지 (`16a3328` 높이 레이어 뒤로 플래너가 실제 높이를 쓴다).
  지금 운동학 재생은 `z = altitude` 를 그대로 박는다.
- 착륙점이 상자 윗면일 수 있나 (`land_only_on_observed`). 그러면 착지 높이가 0 이 아니다.

테스트: 가짜 동역학(1차 지연 + 일정 외란)으로 정상상태 오차 → 0, 착지 판정, 실패 경로.

**결과 (완료 2026-11-29)**

파일
- `drobot_mode_manager/flight_controller.py` (새, ROS 모름) — 단계·기준 궤적·PI 제어
- `backends.py` `GzMulticopterBackend` — sim time 루프, 상태 끊김 시 제자리 하강, 착지 확인 뒤에만 모터 끄기
- `mode_manager.py` — `backend: gz_multicopter` 연결, `/odom` → 상태(map 프레임 속도·기울기),
  map←odom TF 적용, 물리 비행 뒤에는 위치추정 재설정을 건너뛴다 (실제로 날아왔으니 EKF 가 이미 맞다)
- `mode_switch_params.yaml` — `backend` 옵션에 `gz_multicopter` (기본은 `sim` 유지, 켜기: `-p backend:=gz_multicopter`)
- `rotors.xacro` — gz `velocityGain` 2.7 → 6 (아래 4)
- `test/test_flight_controller.py` — 12개 (드리프트 외란, 경유점, 착륙 방향, 상자 윗면 착지,
  큰 외란 중단, 상태 끊김, 몸체 프레임, 넘침 없음). mode_manager 전체 58 통과

`base_map_h0.5_nogap` (`use_prior_map:=true`, `slam:=false`, `energy:=derived`) — 비행 → 로버 변신 → 목표 도착:

| 조정 | 착륙점 지나침 | 이륙 고도 (0.80 m) | 뒤처짐 | 경로 옆 | SETTLE | 착지 오차 | 비행 |
|---|---|---|---|---|---|---|---|
| 처음 | 0.33 m | 0.93 m | 0.30 m | 0.02 m | 6.6 s | 0.04~0.06 m | 26.3 s |
| 최종 (2회) | 0.04~0.09 m | 0.85 m | 0.12 m | **0.01 m** | 1.1 s | **0.01 m** | 22.1 s |

조정하며 알게 된 것
1. 적분항이 큰 오차를 쌓으면 넘친다 — 순항 중 뒤처짐(경로 방향)과 이륙 중 고도 뒤처짐을 쌓았다가
   기준이 멈춘 뒤 밀어냈다. 순항 중에는 경로 옆 성분만, 이륙 중에는 고도를 적분하지 않는다.
   오차가 `i_zone`(0.4 m) 보다 크면 쌓지 않는다.
2. 기준 속도를 뚝 끊지 않는다 — 순항은 사다리꼴(가감속 0.3 m/s², 순항 시간 약 1.7 s 늘어남),
   이륙은 smoothstep. 거리·착륙점·고도는 계획 그대로.
3. 추종 오차는 '옆(cross)' 과 '뒤처짐(along)' 을 나눠 본다. 벽에 걸리는 것은 옆이다.
   중단 기준도 옆 0.6 m (전체 1.2 m). 경로 방향은 기준 속도가 아니라 경로 모양에서 — 순항 끝(속도 0)에
   속도로 구하면 지나친 양이 전부 '옆' 으로 잡혔다.
4. gz 속도 제어기의 응답 시간상수 ≈ 질량 / `velocityGain` — 2.7 이면 약 1 s 로 느려 바깥 루프가 넘쳤다.
   6 으로 올려 약 0.45 s. 뒤처짐 0.25 → 0.12 m, 넘침 0.19 → 0.09 m.
   F-1 의 호버 측정(0.007 m/s)은 2.7 에서 잰 값이다 — 게인이 커지면 드리프트는 더 준다.

남은 것
- `hard_corridor` (공중 경유점이 꺾이는 경로) 는 시험하지 못했다 — 21 m 목표에 플래너가 시간 초과
  (약 30만 노드, 고도 후보 3개). 플래너 성능 문제(HANDOFF 의 기존 과제)이고 백엔드와는 무관.
  꺾인 경로 추종은 단위 테스트로만 확인했다.
- 실행: 시뮬은 `use_prior_map:=true slam:=false`, mode_manager 는 `-p pause_slam_during_flight:=false`,
  `transform_manager` 를 같이 띄운다. prior map 없이는 nogap 에서 비행 해가 안 나온다
  (카메라 0.36 m 로는 0.5 m 상자 윗면이 안 보여 그 위를 날 수 없다 — `fc407ea`).

### F-3. mode_manager · 위치추정과 맞물리기 (1~2일)

- 시뮬은 `slam:=false` (map→odom 항등)로 돌린다 — `/odom`(Gazebo 실제 자세)이 곧 map 좌표.
  mode_manager 는 `pause_slam_during_flight:=false`.
- `reset_localization_after_flight`: 실제로 날아왔으니 EKF 가 `/odom` 을 따라 이미 맞다.
  켜 둬도 해는 없지만, 끄고 착륙 뒤 TF 가 맞는지 본다.
- Nav2: `FlightModeWatcher` 가 비행 중 컨트롤러를 멈춘다. DiffDrive 의 `/cmd_vel` 이 0 인지 확인한다.
- 변신: 시뮬 기본 `require_transform_success: false` 를 유지한다. 가상 로터라 팔이 덜 펴져도 뒤집히지 않는다.
  모터는 `/transform_to_drone` 호출이 **끝난 뒤** 켠다 (`run_segment` 순서가 이미 그렇다).
- ElevationLayer 는 팔이 로버 자세일 때만 카메라 높이를 넣는다 (`816d64a`) — 비행 중 관측은 안 쓴다.

### F-4. 비행 에너지 실측 (2일)

- `/joint_states` 의 로터 관절 속도(×`rotorVelocitySlowdownSim` 10)로 ω 를 얻고,
  P ≈ Σ k_P·ω³ 로 전력을 추정해 구간 적분 → `actual_energy_wh`.
- `energy_logger` · `trial_summary` 에 비행 구간 실측 칸을 추가한다.
- 목적: 지금 비행 에너지는 전부 모델(`hover_power` 50 W, `energy_per_meter` 0.6 Wh/m)에서 나온다.
  물리 비행 값과 비교해 `energy_params_derived` 를 보정할 근거로 쓴다
  (모터 상수가 실물과 같아야 의미가 있다 — 5절 1).

**결과 (완료 2026-11-29)**

계산 (`drobot_energy_model/rotor_power.py`, gz MulticopterMotorModel 과 같은 식)
- ω = 관절 속도 × `rotorVelocitySlowdownSim`(10), 추력 T = motorConstant·ω², 반토크 Q = momentConstant·T
- 축 전력 P_shaft = Q·ω = momentConstant·motorConstant·ω³ — 시뮬이 로터에 실제로 쓴 일률
- 전기 전력 = P_shaft / η (η 0.8, 모터+ESC 가정 — 시뮬 밖의 값)
- 2.74 kg 호버: ω 887 rad/s, 축 약 380 W, **전기 약 480 W** (energy_params `hover_power` 50 W 의 약 10배.
  `reference_power.yaml` 주석이 짐작한 280 W 보다도 크다)

배선
- `energy_logger`: `air_source: rotor_sim` 옵션 (기본은 `reference` 유지, 켜기: `-p air_source:=rotor_sim`) — `/joint_states` 로터 속도로
  air 채널을 만들고 `/energy/air_power` (W, 20 Hz) 로 낸다. reference 합성은 노드 시계(sim time)로 적분
  (벽시계로는 RTF < 1 일 때 부풀려졌다). `/battery_state` serial 은 `SIM-ROTOR+REFERENCE`.
- `mode_manager`: 비행 구간 동안 적분해 계획값과 나란히 찍는다.
- `record_run`: 실험 전체 적분 → JSON `flight_energy_sim_wh`, 계획 `plan_flight_energy_wh`.
- `trial_summary`: 열 `flight_energy_sim_wh` 추가 (logging_config.yaml 스키마도).

**고친 버그 (예전부터)** — 계획 비행 에너지를 이착륙점의 `estimated_energy_cost` 합으로 냈는데,
그건 전환 비용뿐이고 순항은 `ModeSwitchPlan.total_flight_energy` 에만 있다 (hybrid_astar_planner.cpp).
nogap 에서 1.44 Wh 로 적혔지만 실제 계획은 4.63 Wh. `trial_summary.flight_energy_wh` 를 total 로 고쳤다
(예전 JSON 은 예전 방식). mode_manager 비교도 total 로 — 쌍이 여럿이면 구간별 순항이 메시지에 없어 비교하지 않는다.

`base_map_h0.5_nogap` (`energy:=derived`), 3회:

| | 실측 (시뮬 로터) | 계획 (energy_params_derived) |
|---|---|---|
| 비행 에너지 | **2.915 / 2.918 / 2.921 Wh** | 4.63 Wh (그중 이착륙 전환 1.44) |
| 비행 시간 | 22.1 s (변신 제외) | 18.8 s |
| 평균 전력 | **약 475 W** | — |

해석 — 계획 모델이 **전력은 작게, 거리당 에너지는 크게** 잡는다
- 실측은 시간에 비례한다 (저속 0.5 m/s 에서는 순항도 호버와 거의 같은 전력 — 약 475 W).
  4.85 m 를 0.5 m/s 로 날면 순항만 약 1.3 Wh (0.27 Wh/m).
- derived 의 `energy_per_meter` 0.6 Wh/m 는 0.5 m/s 에서 1080 W 에 해당하고, `hover_power` 50 W 와는 20배 어긋난다
  (같은 파일 주석이 이미 지적). 합계가 실측보다 1.6배 큰 건 이 둘이 섞인 결과다.
- 보정 제안: air_mode 를 **전력(W) × 시간** 으로 — hover ≈ 480 W (전기, η 0.8),
  energy_per_meter ≈ 480 W / 0.5 m/s ≈ 0.27 Wh/m, 이착륙은 각자 시간 × 480 W (5 s → 0.67 Wh, 4 s → 0.53 Wh).
  **단 모터 상수가 같은 급 쿼드 일반값(x500)이라, 실물 사양으로 다시 잰 뒤에 바꿀 것** — 지금 바꾸면 플래너의
  지상/비행 선택이 근거 없이 뒤집힌다 (F-9, D-10 민감도 기록).

### F-5. 통합 시험 (2~3일)

| 월드 | 왜 |
|---|---|
| `base_map_h0.5_nogap` | 비행이 강제 — 이륙·순항·착륙 전체 |
| `base_map_h0.5_narrow1` | 지상도 가능 — 비행을 고를 때만 |
| `hard_corridor` | 공중 경유점이 문·벽 모서리를 돈다 (`f7232fa`) |

- 기준: 계획 고도 ±0.1 m, 순항 중 경로 이탈 < 0.15 m, 착륙점 0.3 m 안 착지, 로버 복귀 → 목표 도착. 월드마다 3회.
- 기록: 비행 시간, 실측 에너지, 착지 오차, 최대 기울기, 벽까지 최소 거리.
  운동학 재생(`backend: sim`) 결과와 나란히 둔다.
- `RUN.md` 에 물리 비행 실행 절, `HANDOFF.md` 에 결과.

### F-6. (선택) PX4 SITL 백엔드

`Px4Backend` 를 Offboard 로 채우는 실물 쪽 길. 이번 범위 밖.

---

## 2. 위험

| 위험 | 대응 |
|---|---|
| 정상상태 드리프트 (gz 제어기에 적분항 없음) | F-2 위치 PI. F-1 에서 `flight_com` 을 다시 맞춰 외란 자체를 줄인다 |
| 벽·장애물 근접 — 플래너는 몸체 반경 0.35 m 만 비워 둔다 | 순항 추종 오차 < 0.15 m 목표. 넘으면 실패로 보고 그 자리 착륙 |
| 공중에서 모터 끄기 | 착지 판정 뒤에만 `enable false` |
| 이륙 때 바퀴·팔이 바닥을 차서 옆으로 튐 | TAKEOFF 초반 수평 PI 를 켜 두고, 0.2 m 까지는 천천히 |
| 벽시계와 sim time 차이 | 백엔드 시간을 노드 시계로 |
| 팔 하중 미모델링 | 보고서에 "가상 로터로 근사, 팔 관절 하중은 모델링하지 않음" 명시 |

## 3. 일정

F-1 1일 → F-2 4일 → F-3 2일 → F-4 2일 → F-5 3일 ≈ **2.5주**.

## 4. 순서 제안

F-1 (cherry-pick + 재측정) → F-2 의 `flight_controller.py` 와 단위 테스트 → 빈 월드에서 백엔드 단독 시험 →
mode_manager 연결 → `nogap` 월드.

## 5. 정해야 할 것

1. 실물 모터·프롭 사양 (KV, 프롭 지름·피치, 추력표) — F-1 모터 상수와 F-4 에너지의 근거. 없으면 같은 급 쿼드 일반값.
2. 비행 중 지도 갱신(비행 고도에서 본 칸에 착륙 허용)을 이번 범위에 넣을지.
3. 운동학 재생 비교 기준을 `hop` 으로 둘지, track-b 의 set_pose 브리지(`7af3d0f`)를 가져와 `animate` 로 둘지.
