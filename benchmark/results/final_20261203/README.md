# 최종 결과 — 배치 5 개 (`*_20261203`)

이 폴더는 `tools/collect_final_results.py` 가 만든다. 손으로 고치지 말고 다시 만들 것.

| | |
|---|---|
| 코드 | `2062410` (배치를 시작할 때 고친 파일 0 개) |
| 기간 | 2026-12-02T23:39:01 ~ 2026-12-03T23:50:05 |
| 실행 | 748 회, 도착 703 회 |
| 방식 | 제안 (에너지 0.39 · 전환 0.20 · 시간 0.41 가중합) · 로버 only · 드론 only · 최단거리 하이브리드 (같은 플래너, 경로 전체에 같은 벽 여유) |
| 에너지 | 추정 세트 `estimated_v1` (기체 v1, 6.5 kg) 을 실제로 간 궤적에 적용한 **모델 값** — 측정이 아니다. 시뮬 로터 값(`flight_energy_sim_wh`)은 참고로만 |
| 비행 | 물리 비행 (`gz_multicopter`), 한 번에 최대 15 m |
| 지도 | 전역 지도는 사전 높이맵만 (`use_prior_map:=true slam:=false global_sensors:=false`) |
| 바뀐 것 | `RUN.md` 3-J (2026-12-02 밤 재실행 전에 바꾼 것) |

## 배치

| 배치 | 맵 | 방식 | 반복 | launch 인자 |
|---|---|---|---|---|
| `main_20261203` | `scn_open`, `scn_detour`, `scn_blocked`, `scn_mixed_wide`, `scn_loop`, `scn_tall` | 4 | 10 | `use_prior_map:=true slam:=false global_sensors:=false` |
| `mixed_step_20261203` | `scn_mixed_step` | 4 | 10 | `use_prior_map:=true slam:=false global_sensors:=false` |
| `step_ladder_20261203` | `scn_step_2cm`, `scn_step_3cm`, `scn_sill`, `scn_step_5cm`, `scn_step_6cm`, `scn_curb` | 4 | 10 | `use_prior_map:=true slam:=false global_sensors:=false` |
| `public_20261203` | `scn_wc_sc4`, `scn_wc_sc8`, `scn_wc_sc2a`, `scn_wc_sc3`, `scn_wc_maze_perfect`, `scn_wc_maze_braid50`, `scn_wc_sc7a`, `scn_wc_sc7b`, `scn_wc_rp2`, `scn_wc_sc4_blocked`, `scn_wc_sc8_blocked`, `scn_wc_sc2a_blocked`, `scn_wc_sc3_blocked`, `scn_wc_maze_perfect_blocked`, `scn_wc_maze_braid50_blocked`, `scn_wc_rp2_lowered` | 4 | 3 | `use_prior_map:=true slam:=false global_sensors:=false planner_timeout:=12.0 controller_lookahead:=1.2` |
| `public_designed_20261203` | `scn_wc_sc8_x15_low`, `scn_wc_sc8_x15_l2l2`, `scn_wc_sc8_x15_sp2l2` | 4 | 3 | `use_prior_map:=true slam:=false global_sensors:=false planner_timeout:=20.0 controller_lookahead:=1.2` |

## 표 읽는 법

- 값은 도착한 실행의 중앙값 (에너지 · 걸린 시간 · 비행 횟수). 굵은 `0/N` 은 하나도 도착하지 못한 것, 괄호는 일부만 도착한 것.
- 시간은 목표를 보낸 때부터 도착까지 — 첫 계획을 기다리는 시간도 들어간다.
- `tables/savings.csv`: 맵마다 제안 방식이 다른 방식보다 에너지 · 시간을 몇 % 줄였나 (음수면 더 썼다). 둘 다 도착한 실행의 중앙값끼리.
- 제안 방식은 에너지 최소가 아니라 에너지와 시간의 균형이다 — 로버 only 보다 에너지를 더 쓰고 시간을 크게 줄이는 맵이 있다.

## 알려진 한계

- 에너지는 모델 값이다 (위). 실기체 측정(INA226)이 붙으면 다시 매긴다.
- 지도는 주어진다 (사전 높이맵). 탐색 · 지도 작성은 다루지 않는다.
- 시뮬 로봇은 v0 형상(2.7~3.2 kg)이고 에너지 세트는 v1(6.5 kg) 추정이다.

## 표


### 본실험 여섯 맵 — `main_20261203` (조건마다 10 회)

| 맵 | 제안 | 로버 only | 드론 only | 최단거리 |
|---|---|---|---|---|
| `scn_open` | 0.54 Wh · 56 s | 0.54 Wh · 54 s | 12.96 Wh · 61 s · 비행 1 | 0.54 Wh · 53 s |
| `scn_detour` | 0.71 Wh · 68 s | 0.71 Wh · 67 s | 12.95 Wh · 61 s · 비행 1 | 4.27 Wh · 74 s · 비행 1 |
| `scn_blocked` | 4.27 Wh · 74 s · 비행 1 | **0/10** | 12.95 Wh · 61 s · 비행 1 | 4.27 Wh · 73 s · 비행 1 |
| `scn_mixed_wide` | 4.53 Wh · 93 s · 비행 1 | **0/10** | 12.99 Wh · 61 s · 비행 1 | 9.43 Wh · 67 s · 비행 1 |
| `scn_loop` | 3.88 Wh · 39 s · 비행 1 | 2.09 Wh · 185 s | 5.58 Wh · 35 s · 비행 1 | 3.88 Wh · 39 s · 비행 1 |
| `scn_tall` | 0.56 Wh · 54 s | 0.56 Wh · 54 s | 13.63 Wh · 63 s · 비행 1 | 0.56 Wh · 54 s |

도착 220/240

### 턱이 섞인 맵 — `mixed_step_20261203` (조건마다 10 회)

| 맵 | 제안 | 로버 only | 드론 only | 최단거리 |
|---|---|---|---|---|
| `scn_mixed_step` | 4.47 Wh · 89 s · 비행 1 | **0/10** | 12.99 Wh · 61 s · 비행 1 | 7.01 Wh · 73 s · 비행 1 |

도착 30/40

### 턱 높이 사다리 — `step_ladder_20261203` (조건마다 10 회)

| 맵 | 제안 | 로버 only | 드론 only | 최단거리 |
|---|---|---|---|---|
| `scn_step_2cm` | 0.54 Wh · 54 s | 0.54 Wh · 53 s | 13.00 Wh · 61 s · 비행 1 | 0.54 Wh · 55 s |
| `scn_step_3cm` | 0.55 Wh · 56 s | 0.55 Wh · 54 s | 12.97 Wh · 61 s · 비행 1 | 0.55 Wh · 55 s |
| `scn_sill` | 0.55 Wh · 54 s | 0.55 Wh · 55 s | 12.97 Wh · 61 s · 비행 1 | 0.55 Wh · 56 s |
| `scn_step_5cm` | 0.55 Wh · 56 s | 0.55 Wh · 55 s | 12.95 Wh · 61 s · 비행 1 | 0.55 Wh · 55 s |
| `scn_step_6cm` | 0.70 Wh · 67 s | 0.70 Wh · 66 s | 12.97 Wh · 61 s · 비행 1 | 3.88 Wh · 75 s · 비행 1 |
| `scn_curb` | 0.70 Wh · 67 s | 0.70 Wh · 66 s | 12.95 Wh · 61 s · 비행 1 | 3.89 Wh · 76 s · 비행 1 |

도착 240/240

### 공개 맵 (World Collection 원본 아홉 + 변형 일곱) — `public_20261203` (조건마다 3 회)

| 맵 | 제안 | 로버 only | 드론 only | 최단거리 |
|---|---|---|---|---|
| `scn_wc_sc4` | 0.59 Wh · 59 s | 0.59 Wh · 59 s | 13.80 Wh · 64 s · 비행 1 | 0.59 Wh · 58 s |
| `scn_wc_sc8` | 3.90 Wh · 340 s | 3.90 Wh · 337 s | 73.46 Wh · 274 s · 비행 1 | 3.90 Wh · 341 s |
| `scn_wc_sc2a` | 0.86 Wh · 82 s | 0.86 Wh · 80 s | 19.20 Wh · 83 s · 비행 1 | 0.86 Wh · 83 s |
| `scn_wc_sc3` | 0.75 Wh · 73 s | 0.75 Wh · 74 s | 16.75 Wh · 74 s · 비행 1 | 0.75 Wh · 75 s |
| `scn_wc_maze_perfect` | 0.94 Wh · 88 s | 0.94 Wh · 86 s | 19.01 Wh · 81 s · 비행 1 | 0.94 Wh · 88 s |
| `scn_wc_maze_braid50` | 0.90 Wh · 87 s | 0.90 Wh · 85 s | 19.18 Wh · 83 s · 비행 1 | 0.90 Wh · 85 s |
| `scn_wc_sc7a` | 1.04 Wh · 99 s | 1.04 Wh · 96 s | 21.35 Wh · 91 s · 비행 1 | 1.04 Wh · 98 s |
| `scn_wc_sc7b` | 1.03 Wh · 99 s | 1.03 Wh · 96 s | 21.12 Wh · 94 s · 비행 1 | 1.03 Wh · 99 s |
| `scn_wc_rp2` | 1.99 Wh · 181 s | 1.98 Wh · 177 s | 39.01 Wh · 154 s · 비행 1 | 2.00 Wh · 184 s |
| `scn_wc_sc4_blocked` | 3.93 Wh · 79 s · 비행 1 | **0/3** | 13.81 Wh · 64 s · 비행 1 | 3.93 Wh · 79 s · 비행 1 |
| `scn_wc_sc8_blocked` | 7.22 Wh · 357 s · 비행 1 | **0/3** | 73.46 Wh · 274 s · 비행 1 | 7.24 Wh · 360 s · 비행 1 |
| `scn_wc_sc2a_blocked` | 4.20 Wh · 100 s · 비행 1 | **0/3** | 19.20 Wh · 83 s · 비행 1 | 4.20 Wh · 101 s · 비행 1 |
| `scn_wc_sc3_blocked` | 4.08 Wh · 93 s · 비행 1 | **0/3** | 16.75 Wh · 75 s · 비행 1 | 4.08 Wh · 92 s · 비행 1 |
| `scn_wc_maze_perfect_blocked` | 4.28 Wh · 107 s · 비행 1 | **0/3** | 19.00 Wh · 81 s · 비행 1 | 4.27 Wh · 107 s · 비행 1 |
| `scn_wc_maze_braid50_blocked` | 1.08 Wh · 100 s | 1.08 Wh · 99 s | 19.12 Wh · 82 s · 비행 1 | 4.24 Wh · 107 s · 비행 1 |
| `scn_wc_rp2_lowered` | 2.02 Wh · 186 s | 1.99 Wh · 177 s | 36.91 Wh · 151 s · 비행 1 | 2.00 Wh · 186 s |

도착 177/192

### 공개 맵을 바꿔 설계한 맵 — `public_designed_20261203` (조건마다 3 회)

| 맵 | 제안 | 로버 only | 드론 only | 최단거리 |
|---|---|---|---|---|
| `scn_wc_sc8_x15_low` | 8.49 Wh · 197 s · 비행 2 | 5.71 Wh · 492 s | 29.86 Wh · 123 s · 비행 1 | 18.35 Wh · 218 s · 비행 2 |
| `scn_wc_sc8_x15_l2l2` | 8.60 Wh · 207 s · 비행 2 | 5.71 Wh · 492 s | 36.90 Wh · 147 s · 비행 1 | 12.03 Wh · 181 s · 비행 1 |
| `scn_wc_sc8_x15_sp2l2` | 5.25 Wh · 196 s · 비행 1 | 3.72 Wh · 327 s | 36.86 Wh · 147 s · 비행 1 | 5.25 Wh · 195 s · 비행 1 |

도착 36/36

## 전체 기록

실행마다의 JSON · 로그 · 3D 그림과 영상은 커서 저장소에 넣지 않았다: `~/drobot_final_20261203` (만든 컴퓨터에만 있다).
