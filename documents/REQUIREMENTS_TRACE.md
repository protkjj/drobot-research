# 요구사양 추적표 — 무엇이 되어 있고 무엇이 안 되어 있나

**작성** 2026-11-20 · **기준 커밋** `b3f27bf` (eunseo, integration 병합 직후) · 같은 날 '바로 고칠 수 있는 것' 5 건 반영
**기준 문서** 「드로봇 빌드 매니페스트」(2026-09-26) · 「드로봇 인터페이스 규약」(2026-09-26)

사양은 9/26 문서를 그대로 옮겼다. 현재 코드에 맞춰 사양을 고쳐 쓰면 "하기로 했는데 안 된 것"이
표에서 사라지기 때문이다. 사양과 코드가 다르면 둘 중 하나로 정리한다.

- **의도된 변경** → 사양을 고치고 이유를 적는다
- **의도하지 않은 차이** → 코드를 고친다

정리가 안 된 항목은 전부 [5. 결정 필요](#5-결정-필요)에 모았다. 그 목록이 다음 작업 목록이다.

**범례** ✅ 구현·근거 있음 · 🟡 구현, 검증 부분적 또는 사양과 다름(사유 있음) · 🔴 문제 있음 또는 사양 위반 · ⬜ 없음

**이 표의 근거 범위** — 코드·설정은 `b3f27bf` 에서 직접 읽었다. 테스트는 2026-11-20 로컬에서
돌렸다 (기능 테스트 gtest 63 · pytest 26 전부 통과, 실패 106 건은 전부 린트). 시뮬 동작은
새로 돌리지 않았고, 커밋 메시지·HANDOFF·디버깅 기록의 실측을 근거로 적었다. 시뮬이 필요한
항목은 "미검증" 으로 표시했다.

---

## 0. 요약

| 영역 | 상태 | 한 줄 |
|---|---|---|
| 메시지 | ✅ | 규약과 필드 단위로 일치 |
| 2.5D 코스트맵 (A) | 🟡 | 동작은 하나 **패키지에 기능 테스트 0 개**, 전체 격자 검증 없음 |
| TF 프레임 이름 (A) | 🟡 | 규약은 `base_link`, 저장소 전체가 `base_footprint`. **규약을 개정하기로 결정** (D-4) |
| 플래너 (B) | ✅ | gtest 63 개 통과, nogap 에서 전환점 생성 |
| 에너지 모델 | 🟡 | 코드는 됨. 계수는 실측 전 추정값 (두 세트) |
| 컨트롤러 | 🔴 | 계획서는 **MPPI 확정**, 저장소는 처음부터 **DWB**. 사유 기록 없음. **MPPI 를 시도하기로 결정** (D-1) |
| 파라미터 관리 | 🟡 | 런타임은 nav2_params 인라인 값만 읽는다. 어긋난 2 건은 맞췄고, 다시 어긋나면 실패하는 테스트를 넣었다 (D-5 (c)) |
| 모드 전환 실행 (C) | 🟡 | 운동학 재생(set_pose)으로 동작. 실제 비행 없음 |
| 변신 모션 | 🟡 | 동작하나 목표 각도 미도달 |
| 연구 결론 ("비행을 선택하는가") | 🟡 | narrow1(틈 1.0 m): default 는 지상, derived 는 비행 (2026-11-29). 단 derived 의 비행은 **에너지가 아니라 시간·경로 여유 비용**으로 이긴다 — 결론이 `clearance_weight` 에 민감하다 (F-9, D-10) |

---

## 1. 착수 전 구조 항목 (매니페스트 「착수 전」 ①~⑧)

| ID | 사양 | 현재 | 상태 | 근거 / 비고 |
|---|---|---|---|---|
| S-1 | ① 인터페이스 계약 4 개 | 2 절 참조 | 🟡 | A→B·B→C·C→B 는 형식 일치. A→전원(TF) 위반 |
| S-2 | ② 토픽·QoS 표 | 2 절 참조 | ✅ | 규약 토픽 전부 존재 |
| S-3 | ③ TF 트리 `map→odom→base_link→센서` | `base_link` 대신 `base_footprint` | 🟡 | `ekf.yaml` `base_link_frame: base_footprint`, `slam_params.yaml` `base_frame: base_footprint`. **규약을 `base_footprint` 로 개정하기로 결정** — 규약 PDF 갱신 필요 ([D-4](#5-결정-필요)) |
| S-4 | ④ 파라미터 흐름 규칙 — "nav2_params 에는 플러그인 **이름만**, 세부 값은 각 패키지 config 에서 참조" | 세부 값 전부 nav2_params 에 인라인. launch 는 패키지 config 를 하나도 읽지 않는다 | 🟡 | 같은 값이 여러 곳에 손으로 복사돼 있다 — 패키지 config(벤치마크·test_maps.py 가 읽는다), nav2_params 2 개, 그리고 각 파일 안의 local·global 블록. elevation 파라미터는 5 벌이다. 어긋났던 2 건(`fly_over_max` 2.0 vs 1.2, 지역 `fly_over` 200 vs 254)은 2026-11-20 에 맞췄고 `drobot_bringup/test/test_param_consistency.py` 가 지킨다. 원천 일원화는 [D-5](#5-결정-필요) |
| S-5 | ⑤ SSOT — 공유 상수를 `robot_physical.yaml` 한 곳에 | 파일은 있다 (`drobot_description/config/robot_physical.yaml`) | 🟡 | **그 파일을 읽는 코드가 없다.** 다른 파일은 `← SSOT` 주석만 달고 값을 복사해 쓴다. 현재 값은 일치 |
| S-6 | ⑥-1 컨트롤러 DWB vs MPPI — "계획서 = MPPI 확정" | `RotationShimController` + `DWBLocalPlanner` | 🔴 | 첫 시뮬 자산 커밋(`29ee27a`)부터 DWB. MPPI 는 구현된 적이 없고 바꾼 사유도 없다. 전복·코너 교착이 전부 DWB 에서 나왔다. 설정 주석의 "MPPI 가 …" 는 2026-11-20 에 실제(DWB) 로 고쳤다. **MPPI 를 시도하기로 결정** ([D-1](#5-결정-필요)) |
| S-7 | ⑥-2 elevation_layer 를 local 에도 | 넣었다 | ✅ | `updateOrigin()` 구현 후 복귀 (`94c0e41`) |
| S-8 | ⑦ grid_map vs 자체 구현 | 자체 높이 격자 | ✅ | grid_map 의존 없음 |
| S-9 | ⑧ 런치 — sim/real, mapping/localization 분리, use_sim_time | sim + mapping 만. use_sim_time 처리됨 | 🟡 | real·localization 구성 없음. 월드별 출발점(`spawn_positions.yaml`)을 launch 가 읽지 않고 (2.0, 1.0) 고정. nogap·narrow 는 yaml 에 항목도 없다 (같은 출발점이라 지금은 문제없음) |

---

## 2. 인터페이스 규약

### 2-1. TF (규약 ①)

| ID | 사양 | 현재 | 상태 | 비고 |
|---|---|---|---|---|
| T-1 | `map → odom` — slam_toolbox | slam_toolbox | ✅ | |
| T-2 | `odom → base_link` — robot_localization | `odom → base_footprint` | 🟡 | 규약 개정으로 해소 ([D-4](#5-결정-필요)). EKF 주기도 사양 30 Hz → 현재 50 Hz 이고, 50 Hz 를 못 맞춘다 (1 회 251 ms, 2026-10-05). [D-9](#5-결정-필요) |
| T-3 | `base_link → 센서` — URDF 정적 | URDF | ✅ | |
| T-4 | "비행 중 map→odom 정지, 착륙 후 재보정" | mode_manager 가 `/slam_toolbox/pause_new_measurements` + EKF `/set_pose` 호출 | 🟡 | C 트랙 구현. 운동학 재생 기준으로만 확인 |
| T-5 | 계획·costmap·제어는 map 기준 | 전환점 거리 비교를 TF(map) 로 | ✅ | `mode_switch_executor`, `mode_manager` 둘 다 |

### 2-2. 토픽·QoS (규약 ②)

| ID | 토픽 | 상태 | 비고 |
|---|---|---|---|
| Q-1 | `/scan`, `/camera/depth/points`, `/imu`, `/odom`, `/cmd_vel` | ✅ | ros_gz_bridge 에 전부 있음. 추가로 `/camera/*`, `/joint_states`, arm `cmd_pos` 4 개 |
| Q-2 | 센서 토픽은 `sensor_data` QoS | 🟡 | ElevationLayer 구독은 `SensorDataQoS` 확인. 나머지 구독자는 미확인 |
| Q-3 | `/plan` | ✅ | Nav2 |
| Q-4 | `/mode_switch_points` reliable + transient_local | ✅ | 발행(플래너) transient_local, 구독 2 곳(mode_manager `LATCHED`, executor transient_local) |
| Q-5 | `/mode_switch_points` 구독자 = mode_manager | ✅ | 2026-11-20 부터 변신도 mode_manager 가 부른다 (D-6). 그 전에는 **구독자가 둘이었다.** 규약에 없는 `mode_switch_executor`(변신)가 추가됐다. 도달 판정 반경도 다르다 (0.35 m vs 0.9 m). 지금은 둘 다 수동 실행이라 같이 뜬 적이 없다. [D-6](#5-결정-필요) |
| Q-6 | `/battery_state` energy_logger → mode_manager | 🟡 | 코드상 배선됨. INA226 이 없어 실제 값은 흐른 적 없음 |
| Q-7 | `/fmu/*` PX4 | ⬜ | 사용 안 함. px4_msgs 는 체크아웃돼 있으나 빌드 OOM (HANDOFF) |

### 2-3. 메시지

| ID | 사양 | 상태 |
|---|---|---|
| M-1 | `ModeSwitchPoint` — header, position, GROUND_TO_AIR/AIR_TO_GROUND, switch_type, flight_altitude, estimated_energy_cost, pair_id | ✅ 필드 단위 일치 |
| M-2 | `ModeSwitchPlan` — header, switch_points[], total_flight_energy | ✅ 필드 단위 일치 |

### 2-4. 트랙 간 계약 (규약 ③)

| ID | 계약 | 상태 | 비고 |
|---|---|---|---|
| C-1 | A→B cost 값 0 / 100 / 200 / 254 | ✅ | 6 절 표 참조 |
| C-2 | A→B 레이어 이름 `elevation_layer`, 플러그인 `drobot_costmap_2_5d::ElevationLayer` | ✅ | 플래너가 `terrain_layer: "elevation_layer"` 로 읽는다 |
| C-3 | A→B **global·local 둘 다** | ✅ | 10/5 이전에는 local 에서 빠져 있어 위반 상태였다 |
| C-4 | A→B — `NO_INFORMATION`(255) 의 의미 | 🔴 **사양에 없음** | 플래너가 "주행 가능" 으로 낙관한다. 높이 관측률 4.8 % 에서 전환점이 영원히 안 생긴 원인. 지금은 prior map 으로 우회. [D-3](#5-결정-필요) |
| C-5 | A→B — 지역 지도의 `fly_over` 값 | 🟡 **사양에 없음** | default 200 / derived 254 로 갈라져 있던 것을 2026-11-20 두 파일 모두 254 로 맞췄다. 값 자체는 [D-2](#5-결정-필요) 보류 |
| C-6 | B→C ModeSwitchPlan 발행, pair_id 짝 | ✅ | nogap 에서 이륙·착륙 1 쌍 (2026-10-05) |
| C-7 | C→B 에너지 yaml 스키마 (ground_mode, air_mode, climb_mode, mode_switch, idle_power) | ✅ | 키 일치. 값은 실측 전 (E-2) |
| C-8 | A→전원 TF·프레임 이름 | 🟡 | T-2 와 같음 — 규약 개정으로 해소 |
| C-9 | (2026-11-20 추가) A→B 실제 높이 | ✅ | 레이어 `elevation_height` (`drobot_costmap_2_5d::ElevationHeightLayer`, global 만). 값 0~250 = 높이 / 0.01 m, 255 = 모름. master 는 건드리지 않는다. 플래너가 비행 고도를 정할 때 읽는다. 이름·단위 일치는 `test_param_consistency.py` 가 검사. **인터페이스 규약 ③ 에 추가할 것** |

### 2-5. 공통 규약

| ID | 사양 | 상태 | 비고 |
|---|---|---|---|
| U-1 | 단위 m · Wh · W · s · rad (설정의 각도만 deg) | ✅ | 확인한 범위에서 일치 |
| U-2 | map ENU, z 는 지면 기준 절대 고도 | ✅ | |
| U-3 | use_sim_time 전 노드 통일 | ✅ | launch 인자 |
| U-4 | SSOT 0.8 / 0.5 / 5.0 | 🟡 | S-5 와 같음 |

---

## 3. 패키지별 (매니페스트)

### drobot_msgs (B) — ✅
메시지 2 개, rosidl 등록. M-1·M-2.

### drobot_costmap_2_5d (A)

| ID | 사양 | 상태 | 비고 |
|---|---|---|---|
| P-A1 | `ElevationLayer` 플러그인, `costmap_plugins.xml` | ✅ | |
| P-A2 | 높이 4 단계 분류 + 경사·거칠기·단차 + cost 매핑 | ✅ | `classify()` |
| P-A3 | `fly_over_max: 2.0` | 🟡 | 런타임은 **1.55** (2026-11-20). 천장 2.5 − 천장 여유 0.5 − 로봇 높이 0.25 − 최소 비행 여유 0.2. 플래너(`airOkAt`·`z_max`)·오프라인 벤치마크와 같은 모델로 통일했다 — 예전 1.2 는 '장애물 + 0.8 + 0.5' 라는 costmap 만의 모델이었다. 사양(매니페스트)을 고칠 것. 일치는 `test_param_consistency.py` 가 검사 |
| P-A4 | 센서 입력 (pointcloud + scan) | ✅ | LiDAR 는 높이를 넣지 않고 `hit_by_scan` 플래그만 남긴다 (`94c0e41`) |
| P-A5 | (추가) rolling window | ✅ | `updateOrigin()`. 실측 기록은 없음 |
| P-A6 | (추가) prior map | ✅ | `use_prior_map:=true`. `clear_on_reset: false` 와 함께 써야 복구 동작에 안 지워진다 |
| P-A7 | (추가) 병합 규칙 — 올리기 자유, 내리기는 카메라 확인 시 200 까지만 | ✅ | |
| P-A8 | 테스트 | 🔴 | **기능 테스트 0 개.** 플래너 쪽 `test_costmap_terrain_contract`(9 개)가 간접 검증할 뿐 |
| P-A9 | 알려진 구조 문제 | 🔴 | `max_z` 만 누적 (나쁜 프레임 영구 잔류), 바닥 노이즈 0.04~0.08 m (여유 0.15 의 1/3), `fly_over: 253` 이면 벽 254 를 253 으로 끌어내림 |

### drobot_hybrid_planner (B)

| ID | 사양 | 상태 | 비고 |
|---|---|---|---|
| P-B1 | energy_model / state_space / planner | ✅ | |
| P-B2 | 테스트 test_energy_model, test_state_space | ✅ | 18 · 25 개 통과 (경로 여유 테스트 7 개 추가). 그 외 contract 9 · nav2_params 7 · path_msg 4 |
| P-B3 | `scripts/test_maps.py` | ✅ | |
| P-B4 | 탐색 파라미터 (timeout 2.0, modal hybrid, flight_clearance 0.8, max_flight_segment 5.0, …) | ✅ | 사양값과 일치. `modal`·`max_climb_angle` 은 nav2_params 에 없어 코드 기본값(hybrid, 45°) 으로 동작 |
| P-B5 | (추가) 경로 여유 `min_ground_clearance 0.30` | ✅ | 팀원 10/2, 충돌 2/3 → 0/3 |
| P-B6 | 계획 시간 ≤ timeout 2 s | 🔴 | medium_open 에서 미로 우회를 2 s 안에 못 찾는다 (팀원 10/2) |
| P-B7 | 로그 `경로 생성: C=… E=… T=…` | 🟡 | C 는 스무딩 후, E·T 는 스무딩 전 경로 값이었다 (예: C 5.4224 인데 E·T 로 계산하면 5.852). 2026-11-20 에 E·T 도 실제로 내보내는 경로 값을 찍게 고쳤다. 시뮬 로그로 재확인 필요 |
| P-B10 | (2026-11-20) 비행 고도를 실제 높이로 | 🟡 | 예전에는 fly_over 칸을 대표 높이 0.60 m 하나로 읽어 1.0 m 장애물 위로 0.8 m(충돌 고도)를 계획했다. 또 고도 후보를 플래너 시작 때 한 번만(빈 지도로) 만들어 사실상 0.8 m 하나였다. 높이 격자를 읽고 후보를 계획마다 다시 만들게 고쳤다. 단위 테스트 7 개 통과. 실제 planner_server(Gazebo 없이, prior map) 로 0.5 m 상자 nogap 에서 플러그인 로드·레이어 발견·0.8 m 비행 확인. 1.0 m 상자 비교 실행은 남았다 |
| P-B11 | 계획 시간 | 🔴 | Gazebo 없이 planner_server 만: nogap + derived 1.517 s (206,324 노드). **Gazebo·RViz 와 같이 돌리면 출발점→목표 계획이 2 s 도 6 s 도 넘었다** (2026-11-20 실행, 32~35 만 노드에서 시간 초과, 경로 0 개 — 로봇은 Nav2 복구 동작으로만 움직였다). 상자 앞에서 출발하면 10~11 만 노드·약 2 s 로 나왔다. 원인 추정: CPU 부하로 노드 확장 속도가 절반 이하 + 바닥 오차(F-6)로 0.9 m 고도 후보가 생겨 비행 상태가 1.5 배. `prune_air_levels` 추가(아래) — 재확인 필요. 그 실행에서 timeout 을 임시로 6.0 s 로 올렸다(커밋 안 함) |
| P-B12 | (2026-11-20) 고도 후보 가지치기 | 🟡 | `prune_air_levels: true` — 더 낮은 후보로 이미 넘을 수 있는 높이에는 후보를 만들지 않는다. 0.5 m 상자 + 바닥 오차 맵에서 후보 3 개(0.8·0.9·1.3) → 1 개(0.8), 고르는 고도는 같다. 1.0 m 장애물 후보는 남는다. 장애물 위를 낮게 날 때 ground effect(+15 %) 때문에 더 높이 나는 편이 싼 드문 경우는 놓친다 — B 트랙 탐색 동작 변경이라 공유 필요. 계획 로그에 `고도 후보 N개 (…)` 를 찍는다. 테스트 2 개 |
| P-B9 | `scripts/test_maps.py` 가 `elevation_params.yaml` 을 읽는다 | 🔴 | **지금 실행이 안 된다.** yaml 최상위 키를 `elevation_costmap_layer` 로 찾는데 실제는 `elevation_layer` 다 (`KeyError`). 월드를 다시 생성하려면 먼저 고쳐야 한다. 고치면 `fly_over_max` 1.2 로 분류가 바뀐다 |
| P-B8 | 착륙 지점 | 🟡 | 장애물 끝(y 7.0) 보다 1.8 m 뒤 (y 8.775). 원인 미확인 |

### 에너지 모델 값 (energy_params)

| ID | 사양 | 상태 | 비고 |
|---|---|---|---|
| E-1 | 가중치 0.5 / 0.2 / 0.3 | ✅ | 990 회 sweep 완료 (RESEARCH_LOG3) |
| E-2 | 모드별 계수 `← 실측` | 🟡 | 실측 없음. default 의 이착륙 5.0 Wh 는 hover_power 로 계산한 값의 72 배. derived 세트를 함께 유지 |
| E-3 | 결론 민감도 | — | 손익분기 우회거리: default 17.1 m, derived 3.3 m (폭 1 m·높이 0.5 m 장애물). 결론은 가중치보다 이착륙 에너지가 정한다 |

### drobot_mode_manager (C)

| ID | 사양 | 상태 | 비고 |
|---|---|---|---|
| P-C1 | 구독 → 정지 확인 → **PX4 이착륙** → SLAM 재개 | 🟡 | PX4 대신 `backend: sim` (Gazebo set_pose 운동학 재생). "비행 시뮬레이션" 이 아니다 (backends.py 경고) |
| P-C2 | mode_switch_params 값 | 🟡 | 사양 6 개 값 일치. **단 이 파일은 2026-11-20 전까지 적용되지 않았다** — 노드 이름이 `drobot_mode_manager` 라 yaml 최상위 키(`mode_manager`)와 달라 `--params-file` 이 통째로 무시되고 코드 기본값만 쓰였다. 기본값이 yaml 과 같아 드러나지 않았다. 노드 이름을 `mode_manager` 로 고쳤다 |
| P-C3 | 테스트 | ✅ | pytest 26 개 통과 |
| P-C4 | 전 사이클 | 🟡 | GROUND→TAKING_OFF→FLYING→LANDING→GROUND, 착륙 오차 17 cm (C 트랙 기록) |

### drobot_energy_model (C)

| ID | 사양 | 상태 | 비고 |
|---|---|---|---|
| P-E1 | `energy_logger.py` INA226 100 Hz 로깅 | 🟡 | 코드 있음. 하드웨어가 없어 실제 측정은 없다 |

### drobot_description (A)

| ID | 사양 | 상태 | 비고 |
|---|---|---|---|
| P-D1 | URDF·meshes·worlds·rviz | ✅ | nogap·narrow 월드 추가 (10/5) |
| P-D2 | CMake install | 🟡 | `maps/` 가 설치 목록에 없었다 (수정이 stash 에만 있었다). 2026-11-20 에 커밋했다. 깨끗한 클론에서 재확인 필요 (AC-10) |
| P-D3 | (비행에 필요) 프로펠러 링크·추력 플러그인 | ⬜ | 링크 16 개에 rotor/prop 없음 |
| P-D4 | (2026-11-20) prior map | ✅ | `tools/sdf_to_heightmap.py` 로 월드 SDF 에서 만든다 (충돌 상자 윗면, 겹치면 최댓값). 예전 생성 도구는 커밋된 적이 없었다. 다시 만들면서 찾은 것: ① nogap·narrow — 상자가 벽을 덮어써 벽 240·120 칸이 0.5 m 였다 (prior 칸이라 LiDAR 254 도 200 으로 내려갔다) ② base_map 6 종 — `.npz` 에서 만들어 SDF 보다 위쪽 벽이 한 줄 두꺼웠다 ③ 벤치마크 월드 6 종은 prior map 이 아예 없어 `use_prior_map:=true` 여도 센서만으로 돌았다. 14 개 전부 다시 만들었고 `test_prior_maps.py` 가 월드와 같은지 검사한다 |
| P-D5 | 오프라인 벤치마크 격자 ↔ Gazebo 월드 | 🟡 | 장애물 높이는 14 개 월드 전부 칸 단위로 같다. 벽만 오프라인 쪽이 한 칸(5 cm) 두껍다 (맵마다 116~1,492 칸, 전부 3.0 m vs 0 m). 오프라인 통로가 Gazebo 보다 5 cm 좁다 — AC-4 비교 때 감안할 것 |
| P-D6 | 표시 원판 | ✅ | nogap·narrow 만 4 cm 로 남아 있던 것을 2 mm 로 (팀원 0e7fa88 과 같게) |
| P-D7 | 월드 이름 | ✅ | nogap·narrow 의 `<world name>` 이 복사 원본 그대로 `base_map_h0.5` 였다. mode_manager 는 `/world/<파일 이름>/set_pose` 로 로봇을 옮기므로 서비스가 없어 비행 구간이 매번 '자세 전송 실패 — 응답 없음' 으로 실패했고, 변신→실패→로버 복귀를 3 번 반복했다 (2026-11-20 실행). 파일 이름과 같게 고쳤고 `test_worlds.py` 가 14 개 월드를 검사한다 |

### drobot_bringup (공동·B)

| ID | 사양 | 상태 | 비고 |
|---|---|---|---|
| P-G1 | `navigation.launch.py`, `start_goal_markers.py` | ✅ | |
| P-G2 | 컨트롤러 MPPI, `vx_max 0.4` | 🔴 | DWB. S-6 |
| P-G3 | local `["obstacle_layer","elevation_layer","inflation_layer"]` | 🟡 | `obstacle_layer` 대신 `voxel_layer` |
| P-G4 | global `["static_layer","elevation_layer","inflation_layer"]` | 🟡 | `static_layer` 제거 — 미탐색 영역이 costmap 밖이 돼 목표를 못 찍는 문제 (주석에 사유). 의도된 변경 |
| P-G5 | EKF frequency 30, base_link_frame base_link | 🔴 | 50 Hz, base_footprint. T-2 |
| P-G6 | SLAM max_laser_range 8.0, loop_closure true | 🟡 | 12.0, `do_loop_closing: false`. 사유 미확인 — [D-8](#5-결정-필요) |
| P-G7 | ros_gz_bridge | ✅ | Q-1 |
| P-G8 | spawn_positions.yaml | 🟡 | 파일은 있으나 launch 가 안 읽는다. S-9 |
| P-G9 | BT 복구에서 global costmap 통째 삭제 금지 | ✅ | (사양 외) 10/5 수정, 병합 후 유지 확인 |

### drobot_experiments (C)

| ID | 사양 | 상태 | 비고 |
|---|---|---|---|
| P-X1 | `record_run.py`, `publish_paths.py`, `logging_config.yaml` | ✅ | `trial_summary.py` 추가. `record_run --goal` (10/2) |

### drobot_controller (공동·유틸)

| ID | 사양 | 상태 | 비고 |
|---|---|---|---|
| P-U1 | `teleop_keyboard.py` | ✅ | |
| P-U2 | (사양 외) `transform_manager` | 🟡 | arm 4 개 동시 구동. 예전엔 목표 미도달 (드론 잔차 0.15~0.30, 땅 위 로버 복귀 0.3~0.55 rad — 몸체가 최대 10 cm 내려앉고 5° 기울어 카메라·LiDAR 가 바닥을 장애물로 찍었다). **2026-11-26** 원인은 관절 마찰 5 N·m(실물 서보 토크보다 큼) 대비 P 20, 그리고 STL 바퀴의 접지 걸림. 마찰 0.1·감쇠 0.5·PID p100 i20·바퀴 원통 충돌로 바꿔 격리 Gazebo 0.00 rad. 시뮬 전용 값이다. 테스트 0 개 |
| P-U3 | (사양 외) `mode_switch_executor` | 🟡 | nogap 에서 이륙점 0.18 m 앞 호출 확인. 기능 테스트 0 개. 린트는 2026-11-20 에 정리 (controller 패키지 린트 테스트 전부 통과) |

### px4_msgs · px4-ros2-interface-lib (C) — ⬜
체크아웃돼 있으나 쓰지 않는다. 빌드 OOM.

---

## 4. 동작 기준 (수용 기준) — 초안

매니페스트는 "어떤 파일에 어떤 값" 까지만 정하고 "제대로 동작한다" 의 기준이 없다. 아래는 그 빈칸을
채우는 초안이다. **`__` 는 팀이 정할 값이다.**

| ID | 기준 | 방법 | 현재 |
|---|---|---|---|
| AC-1 | prior map 에서 코스트맵 지형 등급이 정답 높이맵 등급과 칸 단위 일치율 ≥ `__` % | `/global_costmap/elevation_layer_raw` 덤프 ↔ 정답 높이맵에 같은 `classify()` 규칙 적용 | ⬜ 미측정 |
| AC-2 | base_map_h0.5 에서 박스에 올라타지 않음 (전복 0 회 / `__` 회) | 주행 + bag | 🟡 지역 200 에서 전복 실측, 254 에서 통과 (10/5). 2026-11-20 부터 두 파일 모두 254 — 재확인 필요 |
| AC-3 | nogap 에서 전환점 1 쌍 생성, 이륙점 반경 안에서 변신 호출 | 런치 로그 + `/mode_switch_points` | ✅ derived + prior map (10/5) |
| AC-4 | narrow 에서 에너지 세트별 비행 선택 여부가 오프라인 벤치마크와 같다 | 계획만 (주행 완주 불필요) | 🟡 시뮬 쪽만: narrow1 default 지상 / derived 비행 (주행 완주, 2026-11-29). 원래 narrow(0.70 m)는 통로가 0~2 칸이라 판정 불가 — narrow1 로 대신한다. 오프라인 벤치마크 비교는 아직. 결론이 경로 여유 가중치에 민감하다 (F-9) |
| AC-5 | 도착 오차 ≤ 0.30 m | record_run | 🟡 팀원 10/2 측정. 병합 후 재측정 안 함 |
| AC-6 | 계획 시간 ≤ 2.0 s (모든 벤치마크 월드) | 런치 로그 | 🔴 medium_open 초과 |
| AC-7 | 코너 통과 — 교착 없이 `__` s 안에 | bag | 🔴 미해결 (`No valid trajectories out of 819`) |
| AC-8 | 변신 각도 오차 ≤ `__` rad | `/joint_states` | 🟡 2026-11-26 시뮬 관절 수정 뒤 격리 Gazebo 에서 드론·로버 모두 0.00 rad (변신 8 회, 주행 중 유지). 전체 시뮬 재확인 필요. 이전: 드론 0.15~0.30, 로버(땅 위) 0.3~0.55 rad |
| AC-9 | 로그·기록의 에너지 = 실제 주행 경로의 에너지 | C 를 E·T 로 재계산 | 🟡 코드 수정함, 시뮬 로그로 재확인 필요 |
| AC-10 | 새로 클론해 빌드해도 prior map 이 로드된다 | 깨끗한 클론 | 🟡 설치 규칙 수정함, 깨끗한 클론에서 재확인 필요 |
| AC-11 | 기능 테스트 전부 통과 | `colcon test` | ✅ 2026-11-20 |

---

## 5. 결정 필요

상태: **결정됨** · **보류** (논의 중) · **미결**

| ID | 무엇을 | 상태 | 내용 |
|---|---|---|---|
| D-1 | 컨트롤러 | **결정됨 (2026-11-20)** | **MPPI 를 시도한다.** `nav2_mppi_controller` 는 ROS Jazzy 에 이미 설치돼 있다(로컬 확인, 데탑 컨테이너는 미확인) — 새로 짜는 것이 아니라 설정·critic 튜닝 작업이다. DWB 와 같은 월드에서 전복(AC-2)·코너(AC-7)를 비교한다 |
| D-2 | 지역 `fly_over` 값 | **보류 (임시 254)** | 2026-11-20 두 파일 모두 254 로 맞췄다 (DWB 를 쓰는 동안의 임시값). 값은 논의 중: (a) 254 — 지역 지도는 지상 컨트롤러만 읽으므로 지금 잃는 정보가 없다 (b) 200 유지 — 의미를 지도에 남기고 컨트롤러가 모드에 따라 해석. 단 DWB 는 200 을 '조금 비싼 바닥' 으로만 읽어 밟는다 (전복 실측). D-1(MPPI) 결과를 보고 정해도 된다 |
| D-3 | `NO_INFORMATION` 해석 | **적용 (2026-11-20)** | 지상은 낙관(가 보고 센서로 판단), 비행은 금지(`fly_only_over_observed: true`), 착륙도 금지(기존). 결과: 센서만으로는 카메라(0.36 m)보다 높은 물체의 윗면이 안 보여 그 위로 날 수 없다 — 비행은 사실상 prior map 이 있을 때만 나온다. 착륙 제한 때문에 예전에도 거의 그랬다 |
| D-4 | 프레임 이름 | **결정됨 (2026-11-20)** | **규약을 `base_footprint` 로 개정한다.** 모든 노드가 이미 `base_footprint` 를 쓰고 REP-120 에도 맞다. 할 일: 인터페이스 규약 PDF ①·③ 갱신, 매니페스트 ekf·slam 예시 갱신, `mode_switch_params.yaml` 의 "규약 정렬은 A 트랙 몫" 주석 정리 |
| D-5 | 파라미터 원천 | **(c) 적용 (2026-11-20)** | 일치 테스트를 넣었다. (a)/(b) 는 MPPI 작업 뒤에 정한다. 아래 설명 |
| D-6 | 전환점 도달 판정 주체 | **적용 (2026-11-20)** | mode_manager 하나로. 변신 호출을 이륙 직전·착륙 직후로 옮겼다. 아래 설명 |
| D-7 | 수용 기준의 `__` 값 | 미결 | 팀 |
| D-8 | SLAM loop closure 끔, 레이저 범위 12 m | 미결 | 사유 확인 |
| D-9 | EKF 50 Hz (사양 30, 실측 미달) | 미결 | 30 시험. TF 지연이 의심된 적 있으나 원인은 아니었다 (반증된 가설) |
| D-10 | 경로 여유 가중치 `clearance_weight` (현재 1.0) | 미결 — **(b) 추천** (2026-11-29) | 장애물 바로 옆 1 m 당 1.0 — 평지 주행 1 m(약 0.8)보다 크다. 이 값이 두 가지 일을 한다: ① 지상 경로 모양(모서리를 넓게 돌기) ② 지상/비행 선택 (F-9). **h0.5 시뮬 비교 (둘 다 지상 주행, 왕복)**: 가중치 1.0(default) — 상자 모서리와 몸체 최소 63 cm, 끼임 0 / 가중치 0.25(derived) — 가는 길 14.5 cm, 오는 길 8.6 cm, 그 자리에서 1 회 끼임('No valid trajectories' → 후진 거부 → 회전 뒤 탈출). 그래서 (a) 그냥 낮추기는 10-02 모서리 문제를 되살린다. 후보: (a) 0.1~0.25 로 낮추기 — 위 결과로 비추천 (b) **역할 나누기** — 경로 모양은 1.0 그대로, 지상/비행은 여유 비용을 뺀 C(E·T·전환)로 비교. 목표마다 '지상만'·'장애물 위 비행' 탐색(89ad254)을 둘 다 돌려 고르고 그 목표 동안 유지. 과제: derived 의 비행 필수 탐색이 2 s 안에 안 끝난다, 첫 계획이 늦어진다, B 트랙 구조 변경 (c) 좁은 곳 감속(시간 증가)으로 바꾸기 — 크기가 가중치 약 0.25 수준이라 모서리 문제가 다시 생길 수 있다. 측정: `dumps/1129/corner_h05_*.txt` (gitignore, 몸체 외곽-상자 최소 거리) |

### D-5 파라미터 원천 — 무엇을 정해야 하나

지금 같은 값이 여러 벌 있다. 런타임(Gazebo)은 nav2_params 만 읽고, 오프라인 벤치마크는 패키지
config(`energy_params*.yaml`)를 읽는다. **이 연구는 오프라인 결과와 Gazebo 결과를 비교하므로(AC-4),
두 쪽이 같은 숫자를 읽는다는 보장이 필요하다.** 지금은 손으로 맞춰서 우연히 같을 뿐이다.

| 안 | 내용 | 장점 | 단점 |
|---|---|---|---|
| (a) 패키지 config 가 원천 | launch 가 `elevation_params.yaml`·`energy_params.yaml` 을 읽어 노드에 넘긴다 | 매니페스트 원칙 그대로. 벤치마크와 런타임이 같은 파일을 읽는다 | launch 작업 필요. 노드 이름 아래로 키를 옮겨야 한다 (`global_costmap.elevation_layer.*` 등). local·global 두 곳에 같은 블록을 넘겨야 한다 |
| (b) nav2_params 가 원천 | 패키지 config 는 지우거나 설명만 남긴다. derived 는 에너지 블록만 담은 덮어쓰기 파일로 | Nav2 의 보통 방식이라 단순하다. launch 를 거의 안 바꾼다 | 벤치마크가 nav2_params 를 읽도록 고쳐야 한다. 안 고치면 다시 어긋난다 |
| (c) 지금 구조 + 일치 테스트 | 파일은 그대로 두고, 값이 다르면 실패하는 테스트를 추가 | 가장 적은 작업. 어긋나면 바로 안다 | 복사본이 계속 남는다 |

권장: **(c) 를 먼저** 넣어 더 어긋나지 않게 막고, (a)/(b) 는 MPPI 작업(D-1) 이 끝난 뒤 정한다.
MPPI 로 바꾸면 컨트롤러 블록이 통째로 바뀌므로 그때 함께 정리하는 편이 덜 번거롭다.

### D-6 전환점 도달 판정 — 두 노드의 차이

둘 다 `/mode_switch_points` 를 받아 "로봇이 전환점에 왔나" 를 판정한다. 판정 방식과 판정 뒤에 하는 일이 다르다.

| | `mode_manager` (C, `switch_tracker.py`) | `mode_switch_executor` (A) |
|---|---|---|
| 도달 반경 | 0.35 m (주행 해상도의 3~4 배) | 0.9 m (footprint 길이의 약 2 배) |
| 순서 | 전환점을 **순서대로** 하나씩. 상태(GROUND/FLYING)가 안 맞으면 건너뛰고 기록 | 순서 없음. 반경 안에 들어온 점은 아무거나. `(pair_id, switch_type)` 로 중복만 막음 |
| 정지 확인 | 속도 ≤ 0.05 m/s 인지 **기록만** 한다 (막지는 않음) | 없음 |
| 배터리 | 이륙 전에 잔량 검사 (착륙에는 안 건다) | 없음 |
| 착륙 후 쿨다운 | 3 s | 없음 |
| 도달 뒤 하는 일 | 이륙 → 비행 구간 운동학 재생(set_pose) → 착륙, SLAM 정지·재개, EKF 재설정, 속도 제한 | `/transform_to_drone` · `/transform_to_rover` 호출 (암 회전) |

정리하면 **mode_manager 는 비행 상태기계, executor 는 변신 모션 트리거** 다. 둘을 같이 띄우면 같은
이륙점에서 0.9 m 에 변신이, 0.35 m 에 이륙이 따로 걸린다. 순서도 보장되지 않는다
(변신이 끝나기 전에 이륙할 수 있다).

**적용 (2026-11-20)**: 판정은 mode_manager 하나로 한다 — 순서·상태·배터리 검사가 이미 있다.
변신 호출을 mode_manager 의 이륙 직전·착륙 직후로 옮겼다 (`flight_sequence.py`, 테스트 11 개).
executor 는 비행 없이 배선만 볼 때 쓰는 시험용으로 남기고, mode_manager 가 떠 있으면 경고한다.

- 실패 처리는 HANDOFF 계약대로: `require_transform_success: true` 면 이륙 전 변신 실패 시 뜨지 않고
  로버로 되돌린다. 비행이 실패하면 로버로 되돌린다. 시뮬 기본은 `false` — 암이 마찰로 목표각에
  늘 못 미쳐 transform_manager 가 매번 timeout 을 주기 때문이다 (AC-8).
- 같은 이륙 자리에서 3 번 실패하면 더 시도하지 않는다 (`max_takeoff_attempts`). 연기 시험에서
  실패한 뒤 3 s 마다 끝없이 재시도하는 것을 확인하고 넣었다.
- 연기 시험 (2026-11-20, 로컬, backend null + 가짜 변신 서비스): 정상이면
  `to_drone → fly → to_rover` 후 FLYING → 착륙점에서 GROUND. 엄격 모드에서 변신 실패면
  `to_drone → to_rover` 로 3 회 후 중단. 실제 시뮬(Gazebo) 확인은 남았다.

### 2026-11-20 반영한 것 (결정 불필요 5 건)

| 항목 | 한 일 |
|---|---|
| P-D2 | stash 에만 있던 `CMakeLists.txt` 한 줄(`maps` 설치)과 `gazebo.xacro` PID 주석 커밋 |
| P-B7 | 로그의 E·T 가 실제로 내보내는 경로(스무딩 채택 시 스무딩 경로)의 값을 찍게 |
| P-A3 | `elevation_params.yaml` 의 `fly_over_max` 2.0 → 1.2 |
| S-6 | nav2_params 두 파일의 "MPPI 가 …" 주석을 실제(DWB) 로, elevation_params 가 런타임에 안 읽힌다는 점 명시 |
| P-U3 | `mode_switch_executor.py` import 순서, 두 파일 docstring 형식, `teleop_keyboard.py` 줄 끝 공백 — controller 린트 테스트 전부 통과 |

### 2026-11-20 지형 판단을 읽다 찾은 것 (미결)

| ID | 무엇 | 근거 | 제안 |
|---|---|---|---|
| F-1 | 단차 한계 0.05 m 와 주행 가능 높이 0.15 m 가 어긋난다 | 5~15 cm 물체는 단차로 걸려 200 이 되고, 링 방지가 0.15 m 넘는 이웃만 빼서 둘레 바닥도 200 이 된다 | 바퀴 반지름 0.112 m 기준 실제로 넘는 턱을 Gazebo 에서 재고(3/5/7/9 cm) 한 값으로 맞춘다. 링 방지 기준도 그 값으로<br>**대부분 해결 (2026-11-30)** — 깊이 0.2 m 문턱을 2~8 cm 로 늘어놓고 0.3 m/s 로 곧장 몰았다 (Nav2 없이): 2~7 cm 를 넘고 8 cm 에서 멈춘다. 단차 한계 0.05 m 는 그대로 둔다 (실측보다 2 cm 낮다). 그 한계까지 실제로 지나가게 세 군데를 고쳤다 — ① 3x3 평면 경사가 수직 턱을 경사로 읽어 실제 한계가 2.7 cm 였다 → 축간 거리 안에서 한계 이하만 오르면 경사 규칙을 적용하지 않는다 (`traversability.step_span`). ② 5~15 cm 물체는 등급만 200 이고 높이는 0.15 m 아래라 플래너가 경로 여유를 두지 않았다 → 여유 지도가 등급도 본다 (`ProblemSpec::groundObstacle`). 10 cm 턱을 돌아가는 길에서 로봇이 턱 끝에 끼던 것 (185 s 시간 초과 → 68 s). ③ 턱을 넘는 동안 몸체가 기울어 지역 지도에 가짜 장애물이 쌓였다 → 기울어 있는 동안의 센서 점을 버린다 (`level_gate`, RUN.md 5 절). 플래너 단독: 2 · 4 · 5 cm 문턱은 곧장, 6 · 10 cm 는 우회. Gazebo: 2 · 4 cm 는 멈춤 없이 넘는다. 턱 두 맵의 80 회 배치(12-01)에서 4 cm 문턱을 넘은 30 회와 10 cm 턱을 돌아간 20 회 모두 멈춤 · 복구 동작이 없었다 (`documents/reports/본실험 결과.md` 14 절). 턱이 섞인 맵의 40 회 배치(12-01)에서도 통로의 4 cm 문턱을 돌면서 넘은 10 회 모두 멈춤이 없었다 (같은 문서 15 절). **남은 것** — 한계와 같은 5 cm 턱은 지역 지도에서 한 번 막혔다 풀린다 (카메라가 잰 높이가 한계에 걸친다, 26 s 정지). 축간 거리보다 깊은 단(깊이 1 m)은 4 cm 에서 26 s 선다 — 단 위에 수평으로 서면 TF 가 그 높이를 몰라 앞쪽 바닥을 4 cm 낮게 잰다. 5~15 cm 물체 둘레의 바닥 한 칸이 200 이 되는 링은 그대로다 (장애물이 한 칸 두꺼워질 뿐이다) |
| F-2 | 0.6~1.2 m 장애물은 LiDAR 에 맞으면 못 넘는다 | `confident_flyover_max` 0.6 — 카메라(높이 0.36 m, 수직 시야 약 47°)는 0.55 m 안의 물체를 0.6 m 위로 못 본다. 가까운 3 m 벽을 0.6 m 로 잘못 읽는 것을 막는 장치인데, prior map 처럼 높이가 정확해도 걸린다. h1 월드(1.0 m)에서 비행이 안 나온다 | **해결 (2026-11-29)** — prior map 칸은 제외(`from_prior`). 센서 칸은 점마다 같은 깊이·같은 열의 화면 위쪽 끝 높이를 기록하고(`fov_top`), 잰 높이가 그보다 `confident_fov_margin` 0.10 m 이상 낮으면 윗면을 본 것으로 믿는다. 계기: hard_corridor 에서 0.75 m 상자 앞면 칸(LiDAR 는 늘 앞면만 맞는다)이 문 폭 전체에 254 가 되어 비행으로도 못 넘어 목표 실패. 테스트 `test_fov_truncation` |
| F-3 | 비행 중 몸체 검사가 없다 | `airOkAt` 은 중심 칸 높이만 본다 (지상은 footprint·여유 검사) | 비행 상태에도 벽·장애물까지 수평 여유를 건다 |
| F-4 | 미관측 칸 위를 날 수 있다고 본다 | 높이 0 으로 읽는다 (D-3) | **해결 (2026-11-20)** — 비행 금지, 지상 낙관. 테스트 `UnobservedIsNotFlownOver` |
| F-6 | 바닥이 4~8 cm 떠 보인다 (**원인 확인됨 2026-11-20**: `floor_bias_probe` 평면 맞춤 roll +1.20°, pitch 0.01°, 높이 어긋남 0.2 cm — 옆 거리에 비례해 오른쪽 +, 왼쪽 −) | 시뮬 깊이 카메라에는 노이즈가 없어 '노이즈의 최댓값' 은 원인이 아니다. URDF 계산: 바퀴 바닥이 왼쪽 −2.0 mm, 오른쪽 +5.1 mm (간격 0.30 m) → 평지에서 몸체 roll 약 1.36°. EKF two_d_mode 라 TF 는 수평으로 보고, 옆 2 m 바닥 점이 4.7 cm 틀어진다. 최댓값 누적이 위로 틀어진 쪽만 남긴다 (추정) | `tools/floor_bias_probe.py` 로 확인 (RUN 3-C 12). 맞으면 URDF 좌우 바퀴 높이를 맞추고, 실물용으로는 IMU roll·pitch 를 TF 에 반영. 평균으로 바꾸는 것은 안 된다 — 장애물 옆면 점이 섞여 높이를 절반으로 잰다<br>**2026-11-26 시뮬(mesh) 수정**: 네 바퀴 바닥을 0 mm 로 맞췄다 (왼쪽 +2.0 mm, 오른쪽 −5.1 mm). 격리 Gazebo 정지 자세 roll +1.19° → 0.00°. narrow 에서 이 기울기의 가짜 턱 때문에 틈 경로가 비행으로 바뀐 것을 계기로 고쳤다. `drobot_primitives` 모델은 같은 원래 값이지만 형상이 달라 손대지 않았다. 실물용 IMU roll·pitch TF 반영은 남았다 |
| F-8 | (조사 끝) TF 지연 | 분석 스크립트가 점군 시각의 TF 를 못 찾아 '0.7 s 지연' 으로 보였으나, C++ `tf2_monitor`(use_sim_time) 로는 체인 평균 5 ms·EKF 20 ms, 센서 시각은 ROS 시계보다 20~30 ms 과거(정상)였다. Python 쪽 TF 수신이 무거운 점군 처리에 밀린 측정 도구 문제로 결론. 단 EKF 는 설정 50 Hz 에 못 미치는 약 30 Hz, 간격 최대 0.38 s | 해결할 것 없음. EKF 주기는 D-9 |
| F-7 | 지역 지도의 prior map 은 출발점 주변뿐 | launch 가 `prior_map` 키를 전부 치환해 local 도 읽지만, 4×4 m 창이 움직이면 새 칸은 빈칸이다 (`updateOrigin` 은 겹친 부분만 옮긴다). 컨트롤러는 센서가 지금 보는 것만 안다 | **관찰만.** Nav2 표준도 local 은 센서만 쓴다. 3-C 실행에서 후진·코너에서 낮은 장애물(5~30 cm, LiDAR 평면 0.30 m 아래) 충돌이 보이면 시뮬 전용 옵션으로 넣는다. h0.3 월드 상자(0.30 m)는 LiDAR 평면(0.3015 m) 바로 아래라 LiDAR 에 안 잡힌다 |
| F-9 | **(2026-11-29) 지상/비행 선택이 경로 여유 비용에 좌우된다** | 플래너 단독 실행(prior map, 출발 (2,1) → (2,10), `tools/planner_sensitivity.sh`). 비행 경로 C 는 가중치와 거의 무관(10.03~10.08 — 상자 위라 벽 가까운 구간이 없다), 지상 경로 C 는 가중치에 비례해 오른다.<br>derived 지상 C — narrow1: 9.43 / 10.50 / 11.43 / **13.16** / 16.09, h0.5: 8.55 / 9.45 / 9.85 / **10.22** / 11.06 (가중치 0 / 0.25 / 0.5 / **1.0** / 2.0). 선택이 뒤집히는 가중치는 narrow1 약 0.15, h0.5 약 0.85 — **현재 1.0 에서는 두 맵 모두 비행**. default 는 모든 가중치에서 지상 (비행 대안 C +12~13).<br>**순수 에너지 E 는 모든 경우 지상이 적다** (derived 지상 5.3~6.1 Wh, 비행 6.71 Wh). derived 의 비행 선택은 시간(가중치 0.3)과 경로 여유 비용에서 나온다. RUN.md 의 'h0.5 는 우회가 싸서 비행이 선택되지 않는다' 는 경로 여유 비용(10-02) 이전 기록이었다<br>**시뮬 확인 (2026-11-29, slam:=false)**: narrow1 derived 1.0 → 비행 (C 9.98, 계산 10.05) · h0.5 derived 0.25 → 지상 · h0.5 derived 1.0 → 왕복 모두 비행 — 가는 길 비행 C 10.01 / 지상 대안 10.24 (+2.2 %), 오는 길 9.53 / 9.81 (+2.9 %), **E 는 지상이 0.9 Wh(약 14 %) 적다** (5.78 대 6.69 Wh). 계획이 지상↔비행을 오가지는 않았다 (지상 계획은 착륙 뒤 남은 거리뿐). 플래너 단독 계산과 시뮬 선택이 모두 일치 | 결과를 쓸 때 에너지만의 비교와 경로 여유 포함 비교를 나눠 보이거나 민감도 표를 붙인다. 가중치 근거는 D-10 |
| F-10 | **(2026-11-30) 에너지·시간 가중치만 바꿔도 지상/비행 선택이 뒤집힌다 — `scn_loop` 에서 확인** | 플래너 단독 실행(prior map, `estimated_v1`, 출발 (11,1.5) → (16,1.5), `TRADES` 스윕). 지상 우회 230.7 s · 2.12 Wh, 0.5 m 벽을 넘는 비행 23.2 s · 3.77 Wh. w_switch 0.20 고정, w_energy + w_time = 0.80: w_time 0.00 / 0.20 / 0.31 / 0.33 → 지상, 0.35 / 0.41(세트 값) → 비행 — **경계 w_time 0.33~0.35** (w_time/w_energy 약 0.72). 지상 C 는 가중치와 거의 무관하다(61.7~61.8) — 비용이 지상 주행 기준으로 정규화돼 지상에서는 E 항과 T 항이 같은 크기라서. 비행 C 만 w_time 에 따라 99.6 → 51.8 로 내려간다. 지상 C 의 약 10 %(6.4)는 경로 여유 비용이다 — 가중치 튜닝(오프라인 모델)에는 없는 항이라 비행 쪽으로 기울인다 (F-9, D-10). 경계 바로 옆 0.47:0.33 에서는 비행 대안 C 61.15 < 고른 지상 61.79 — 탐색은 격자 비용, 기록은 스무딩 뒤 비용이라 1 % 안에서는 어긋난다.<br>**시뮬 확인 (slam:=false, launch `w_energy:=` · `w_time:=`)**: ① 0.60 / 0.20 / 0.20 → 계획 95 번 모두 지상, 237 s 에 도착. ② 0.39 / 0.20 / 0.41 → 비행 (지상 대안 C +18.5 %), 47 s 에 도착 — 물리 비행(`gz_multicopter`)으로 벽을 고도 0.85 m 로 1.99 m 넘었다, 착지 오차 0.01 m. 단독 계산과 시뮬 선택이 일치. ① 의 첫 계획에서 기록된 비행 대안이 단독 값(C 76.3, 23 s)과 달리 C 117 · 250 s 였다 — 원인 미확인, ② 에서는 재현 안 됨<br>**맵 · 에너지 추정 스윕 (2026-11-30, 189 회, w_switch 0.20, w_energy = 0.8 − w_time, 0.1 간격)**: `scn_loop` 만 가중치로 선택이 갈린다 — 경계 w_time v0 0.2~0.3 · v1 0.3~0.4 · **v1 에서 비행 전력만 1650 W 로 올리면 0.5~0.6** (0.40:0.40 에서 v1·v0 는 비행, 1650 W 는 지상 — 비행 전력 추정이 60 % 크면 결론이 뒤집힌다). `scn_detour` · `scn_short_detour` · h0.5 · narrow1 · h1 은 세 추정 모두 w_energy 가 0 일 때(0.0:0.8)만 비행 — 우회가 몇 m 라 손익분기(약 52 m)에 한참 못 미친다 (0.40:0.40 에서 비행 대안 C +146~372 %). w_energy 0 의 비행 일부는 경로 여유 비용 때문이다 — `scn_short_detour` 는 비행이 더 느린데도(62.5 대 61.8 s) 비행. `scn_mixed` 는 지상 길이 없어 늘 비행(선택 맵 아님). 결과: `dumps/1130/sweep_weights_energy.tsv` (gitignore). **본실험 맵으로는 가중치에 따른 선택을 보일 데이터가 `scn_loop` 하나뿐** — 우회 길이 사다리 맵으로 실제 플래너의 손익분기를 잰다<br>**우회 사다리 (2026-12-01, `scn_ladder_21~66`, 플래너 단독, main 병합 코드 37a8822)**: 추가 우회 18 · 28 · 38 · 43 · 48 · 53 · 58 · 63 m (지상 시간 × 0.3 m/s − 비행 경로 5 m). 실제 플래너의 손익분기 L* (C 차이 선형 보간) — v0(0.44/0.36) 약 51 m · v1(0.39/0.41) 약 55 m · v1 + 비행 1650 W 재튜닝(0.27/0.53) 약 60 m · v1 + 1650 W 가중치 그대로 약 75 m(사다리 밖, 외삽). 닫힌 식(보고서 2 절 47.4 · 52.5 · 57.6 m)과 순서 · 간격이 같고 실제 플래너가 일관되게 약 3 m 늦게 난다 — 이착륙점 여유(0.45 m)의 지상 구간 · 수직 이동처럼 식에 없는 항으로 보인다. 비행 전력 추정이 60 % 커질 때 가중치를 그대로 두면 L* 가 약 20 m, 다시 튜닝하면 약 5 m 늘어난다 — 에너지 추정을 바꾸면 가중치도 같이 맞춰야 결론이 유지된다. 사다리 간격 5 m 라 ±2.5 m. 결과: `dumps/1130/ladder_breakeven.tsv` (gitignore) | 가중치는 측정값이 아니라 정책이다 — 결과를 쓸 때 '맞는 값' 대신 가중치에 따른 선택 경계를 함께 보인다. 에너지 추정값이 바뀌면 경계도 바뀐다 (보고서 2 절의 추정 세트별 표) |
| F-5 | 높이 누적이 끝없이 쌓인다 | `ElevationCell` 이 float 합·제곱합을 감쇠 없이 누적한다. 카메라 앞 칸은 초당 약 2 천 점(640×480, 15 Hz 기준 추정)이라 몇 분이면 float 정밀도가 무너져 평균·거칠기가 틀어질 수 있다 (추정, 미측정) | 최근 N 프레임 또는 지수 이동 평균 |

### 새로 나온 바로 고칠 수 있는 것

| 항목 | 할 일 |
|---|---|
| P-B9 | `test_maps.py` 의 yaml 키 `elevation_costmap_layer` → `elevation_layer` (지금 실행 불가) |

---

## 6. 참고 — 높이 비용 값

**ElevationLayer 가 내는 값** (`classify()`)

| 값 | 의미 | 언제 |
|---|---|---|
| 0 | free | 높이 ≤ 0.15 m, 경사·거칠기·단차가 한계의 30 % 미만 |
| 100 | rover_traversable | 높이 ≤ 0.15 m, 한계 안이지만 평탄하지 않음 |
| 200 | fly_over | 0.15 m < 높이 ≤ 1.2 m, 또는 낮지만 경사·거칠기·단차 초과 |
| 254 | impassable | 높이 > 1.2 m(천장 제약), 또는 LiDAR 반사가 있는데 카메라 높이 > 0.6 m 이고 그 높이가 화면 위쪽 끝에 걸렸다 (가까운 큰 물체 과소추정 방어. prior map 칸 제외, F-2) |
| 255 | 말하지 않음 | 카메라가 높이를 재지 않은 칸. master 를 건드리지 않는다 |

**master 에 다른 레이어가 쓰는 값**

| 값 | 누가 |
|---|---|
| 254 | obstacle_layer(전역) / voxel_layer(지역) |
| 253 | inflation_layer — 장애물 바로 옆(내접 반경) |
| 1~252 | inflation_layer — 거리에 따라 감소. 그래서 master 에서는 100·200 이 지형인지 inflation 인지 구분할 수 없다 |

**병합 규칙** — ElevationLayer 는 master 비용을 언제든 올릴 수 있다. 내리는 것은 카메라가 높이를 잰
칸에서만, 그리고 200 아래로는 절대 안 된다. 2.5D 의 핵심 기능(넘을 수 있는 장애물을 254 → 200 으로
내려 비행 경로를 여는 것)은 이 경로로 동작한다.

**플래너가 읽는 방식** (`LayerTerrainSource`)

| 무엇 | 어느 격자 | 판정 |
|---|---|---|
| 지형 등급 | ElevationLayer 자체 격자 | ≤ 150 주행 가능 · ≤ 253 비행 필요 · 254 통과 불가 · 255 주행 가능(낙관), 착륙 불가 |
| 충돌 | master | 254, 그리고 253 (출발점 주변은 완화) |

**`/…/costmap` 토픽을 볼 때 주의** — OccupancyGrid 라 0~100 으로 압축된다. 100 → 39, 200 → 77,
253 → 99, 254 → 100. 등급을 보려면 `/…/costmap_raw` 나 `/…/elevation_layer_raw` 를 읽을 것
(`tools/costmap_probe.py`).
