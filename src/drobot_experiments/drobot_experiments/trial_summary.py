#!/usr/bin/env python3
"""실험 한 번을 한 줄로 요약한다 — trial_summary.csv.

왜 필요한가
    record_run 이 떠오는 JSON 은 궤적 수천 점짜리 원자료다. 그걸 그대로
    비교하려면 매번 파싱해야 한다. 빌드 매니페스트가 experiments 의 완료
    기준으로 "trial_summary 1줄" 을 든 이유다 — 한 실험 = 한 행이면
    표 하나로 전체 비교가 끝난다.

    열 이름과 순서는 config/logging_config.yaml 의 csv_schemas.trial_summary
    를 그대로 따른다. 거기가 진실의 출처다.

왜 ROS 를 import 하지 않나
    여기 들어가는 계산(이동거리, 전환 횟수, 에너지)은 전부 JSON 만
    있으면 된다. 떼어두면 이미 받아둔 기록으로 바로 검증할 수 있고,
    나중에 열을 추가할 때 시뮬을 띄우지 않아도 된다.

에너지 세 칸 (total · ground · flight) — 모델 값이다, 측정이 아니다
    플래너의 에너지 모델을 '실제로 간 궤적' 에 적용한 값이다 (executed_energy.py).
    어느 세트의 계수를 쓸지는 JSON 의 energy_set (record_run --energy) 을 따른다.
    그 칸이 없는 옛 기록은 --energy 로 세트를 주면 계산하고, 안 주면 세 칸을 비운다.
    INA226 실측이 붙으면 이 칸들을 실측으로 바꾼다 (Phase 2).

사용법
    # 기록 하나 요약해서 CSV 에 덧붙이기
    python3 trial_summary.py sim_base_map_h0.5_derived.json

    # 여러 개 한 번에 (이미 쌓인 기록 소급 정리)
    python3 trial_summary.py benchmark/results/sim_*.json --out data/trial_summary.csv

    # 세트 이름이 없는 옛 기록에 세트를 알려 준다
    python3 trial_summary.py benchmark/results/sim_scn_*_estimated_v1.json \\
        --energy estimated_v1 --out /tmp/check.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

# 같은 패키지. 설치 전 python3 로 직접 돌릴 때를 위해 경로를 보탠다.
try:
    from drobot_experiments import executed_energy
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from drobot_experiments import executed_energy

# config/logging_config.yaml 의 csv_schemas.trial_summary 와 같아야 한다.
FIELDS = [
    "trial_id",
    "world",
    "planner",
    "total_energy_wh",
    "total_time_s",
    "total_distance_m",
    "num_switches",
    "success",
    "flight_energy_wh",
    "flight_energy_sim_wh",
    "ground_energy_wh",
    "planner_time_s",
]

# planner 열에 들어갈 수 있는 이름 — 어느 방식으로 돌렸는지 (요약 표의 비교 축).
# record_run --planner, tools/run_batch.py --planners 가 이 목록을 같이 쓴다.
#   proposed            에너지 인식 2.5D 하이브리드 A* (제안)
#   rover_only          지상만
#   drone_only          전 구간 비행
#   shortest_hybrid     최단거리 하이브리드 (거리로 고르고 에너지로 잰다)
#   smac2d              Nav2 SMAC 2D (지상 전용 베이스라인)
# 어느 방식이든 에너지 칸은 그 실행을 띄운 에너지 세트로 매긴다 — 계획하는 법이 달라도
# 같은 기체의 계수로 재야 비교가 된다.
PLANNERS = ["proposed", "rover_only", "drone_only", "shortest_hybrid", "smac2d"]

# 측정값이 없을 때 쓰는 표시.
# 0 을 넣지 않는 이유: "0 Wh 썼다" 와 "안 쟀다" 는 전혀 다른 정보고,
# 0 으로 두면 나중에 평균을 낼 때 조용히 결과를 끌어내린다.
UNKNOWN = ""


def path_length(points) -> float:
    """[[t, x, y, yaw(, z)], ...] 또는 [[x, y, z], ...] 의 누적 이동거리 (수평)."""
    if not points or len(points) < 2:
        return 0.0
    # odom 은 (t, x, y, yaw) 또는 높이를 붙인 (t, x, y, yaw, z), plan 은 (x, y, z) 라 좌표 위치가 다르다.
    # '== 4' 로 가르면 높이가 붙은 기록을 plan 으로 읽어 (t, x) 의 길이를 낸다.
    xy = ([(p[1], p[2]) for p in points] if len(points[0]) >= 4
          else [(p[0], p[1]) for p in points])
    return sum(math.dist(xy[i], xy[i + 1]) for i in range(len(xy) - 1))


def _wh(value) -> float | str:
    return UNKNOWN if value is None else round(float(value), 3)


def summarize(run: dict, planner: str, trial_id: int,
              energy_set: str | None = None) -> dict:
    """record_run 의 JSON 한 건을 한 행으로.

    energy_set 은 JSON 에 energy_set 이 없는 옛 기록에만 쓰인다.
    """
    switches = run.get("mode_switches", [])

    # num_switches 는 '계획' 이 아니라 '실제로 수행한 횟수' 다.
    # 둘이 다를 수 있다 — 계획에 전환점이 있어도 로봇이 거기까지 못 가면
    # 실행은 0 이고, 반대로 실행한 뒤 빈 계획이 와서 덮일 수도 있다.
    # mode_manager 가 내는 /mode_state 전이가 진실이다. 없으면 계획으로 떨어진다.
    timeline = run.get("mode_timeline") or []
    executed = sum(1 for _, m in timeline if m == "TAKING_OFF")
    n_switch = executed if timeline else len(switches)

    # 에너지 세 칸은 실행한 궤적에 플래너의 에너지 모델을 적용한 값이다 (측정 아님).
    # 예전에는 flight 칸을 '마지막으로 받은 전환 계획' 의 예상값으로 채워서, 이륙을 한 번도
    # 안 했는데 2.62 Wh 가 찍혔다 (2026-11-29 trial 27·31). 이제 실행하지 않은 비행은 0 이다.
    # 세트를 모르거나 기록이 모자라면 세 칸 모두 비운다 — 0 과 '모름' 은 다르다 (UNKNOWN).
    energy, _why = executed_energy.energy_for_run(run, fallback_set=energy_set)

    return {
        "trial_id": trial_id,
        "world": run.get("world", ""),
        "planner": planner,
        "total_energy_wh": _wh(energy.total_wh) if energy else UNKNOWN,
        "total_time_s": round(float(run.get("duration_s", 0.0)), 2),
        "total_distance_m": round(path_length(run.get("odom", [])), 3),
        "num_switches": n_switch,
        # 완료 != 성공. record_run 이 GoalStatus 로 판정한 값만 믿는다.
        "success": run.get("result") == "succeeded",
        "flight_energy_wh": _wh(energy.flight_wh) if energy else UNKNOWN,
        # 시뮬 가상 로터로 잰 값 (energy_logger air_source: rotor_sim). 없으면 빈칸.
        # 위 flight_energy_wh 는 에너지 모델을 실행 궤적에 적용한 값이고, 이쪽은 물리 비행
        # (backend:=gz_multicopter)에서 로터 회전 속도로 잰 값이다. 계획값은 JSON 의
        # plan_flight_energy_wh 에 있다.
        "flight_energy_sim_wh": (round(float(run["flight_energy_sim_wh"]), 3)
                                 if run.get("flight_energy_sim_wh") is not None else UNKNOWN),
        "ground_energy_wh": _wh(energy.ground_wh) if energy else UNKNOWN,
        "planner_time_s": (round(float(run["planner_time_s"]), 3)
                           if run.get("planner_time_s") is not None else UNKNOWN),
    }


def next_trial_id(csv_path: Path) -> int:
    """이어붙일 다음 번호. 파일이 없으면 1."""
    if not csv_path.exists():
        return 1
    with open(csv_path, newline="") as f:
        ids = [int(r["trial_id"]) for r in csv.DictReader(f)
               if r.get("trial_id", "").isdigit()]
    return max(ids) + 1 if ids else 1


def append_row(csv_path: Path, row: dict) -> None:
    """헤더가 없으면 먼저 쓰고 한 행 덧붙인다."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    new = not csv_path.exists()
    with open(csv_path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            w.writeheader()
        w.writerow(row)


def record(run: dict, csv_path: Path, planner: str = "proposed",
           energy_set: str | None = None) -> dict:
    """요약 한 행을 만들어 CSV 에 덧붙이고 그 행을 돌려준다."""
    row = summarize(run, planner, next_trial_id(csv_path), energy_set)
    append_row(csv_path, row)
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("json", nargs="+", help="record_run 이 만든 JSON")
    ap.add_argument("--out", default="data/trial_summary.csv")
    ap.add_argument("--planner", default="proposed", choices=PLANNERS)
    ap.add_argument("--energy", default=None, metavar="SET",
                    help="JSON 에 energy_set 이 없는 옛 기록에 쓸 에너지 세트 이름 "
                         "(default | derived | estimated_v0 | estimated_v1). "
                         "안 주면 그런 기록의 에너지 칸은 비운다")
    a = ap.parse_args()

    out = Path(a.out)
    for p in a.json:
        row = record(json.load(open(p)), out, a.planner, a.energy)
        wh = row["total_energy_wh"]
        print(f"  trial {row['trial_id']:>3}  {row['world']:<20} "
              f"{str(row['success']):<5}  "
              f"{row['total_distance_m']:>7.2f} m  "
              f"{row['total_time_s']:>6.1f} s  전환 {row['num_switches']}  "
              f"에너지 {'-' if wh == UNKNOWN else f'{wh:.3f} Wh'}")
    print(f"\n저장 {out}")


if __name__ == "__main__":
    sys.exit(main())
