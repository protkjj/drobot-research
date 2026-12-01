#!/usr/bin/env python3
"""이미 돌린 배치의 에너지 칸을 지금의 에너지 모델로 다시 매긴다 — runs.csv · aggregate.csv 를 고쳐 쓴다.

왜 필요한가
    배치의 에너지는 잰 값이 아니라 '플래너의 에너지 모델을 실제로 간 궤적에 적용한 값' 이다
    (drobot_experiments/executed_energy.py). 모델이 바뀌면 — 2026-12-01 에 낮은 턱을 밟고 올라서는 값
    (step_over)이 들어갔다 — 같은 궤적에서 값이 달라진다. Gazebo 를 다시 돌릴 필요는 없고, 남아 있는
    실행 기록(runs/*.json)에 새 모델을 적용하면 된다.

하는 일
    runs.csv 의 줄마다 그 실행의 JSON 을 읽어 total · ground · flight 에너지 세 칸만 다시 계산한다
    (tools/run_batch.py 가 쓰는 것과 같은 함수 · 같은 반올림). 다른 칸은 건드리지 않는다.
    aggregate.csv 는 고친 runs.csv 에서 다시 만든다. batch.json 의 energy_recomputed 에 언제 · 어느 코드로 ·
    몇 줄이 얼마나 바뀌었는지 덧붙인다. 고치기 전 값은 git 기록에 남아 있다.

    실행 기록(JSON)은 실험 머신에만 있다 (저장소에는 그림에 쓴 몇 개만 올린다). JSON 이 없는 줄이 하나라도
    있으면 아무것도 쓰지 않고 멈춘다 — 일부만 고친 표를 남기지 않는다. 끝내 기동하지 못한 줄(start_failed)은
    기록이 없는 것이 맞으므로 그대로 둔다.

테스트
    python3 -m pytest src/drobot_experiments/test/test_recompute_batch_energy.py -q

사용법 (저장소 루트에서)
    python3 tools/recompute_batch_energy.py benchmark/results/batch/step_20261130           # 고쳐 쓴다
    python3 tools/recompute_batch_energy.py --check benchmark/results/batch/main_20261130   # 바뀔 것만 본다
"""
from __future__ import annotations

import argparse
import csv
import datetime
import json
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
import run_batch  # noqa: E402

ENERGY_FIELDS = ("total_energy_wh", "ground_energy_wh", "flight_energy_wh")


def recompute(batch: Path) -> tuple[list[dict], list[tuple], list[str]]:
    """(고친 줄들, 바뀐 칸들 [(조건, 반복, 칸, 예전 값, 새 값)], JSON 이 없는 줄)."""
    with open(batch / "runs.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    changed, missing = [], []
    for r in rows:
        name = (r.get("json") or "").strip()
        path = batch / "runs" / name
        if not name or not path.is_file():
            if r["result"] != run_batch.START_FAILED:
                missing.append(name or f"{r['world']}·{r['planner']}·r{r['repeat']}")
            continue
        new = run_batch.run_row(r["world"], r["planner"], r["energy"], int(r["repeat"]), int(r["attempts"]),
                                json.loads(path.read_text()), name)
        for k in ENERGY_FIELDS:
            old_v, new_v = str(r[k]), str(new[k])
            if old_v != new_v:
                changed.append((f"{r['world']} · {r['planner']}", int(r["repeat"]), k, old_v, new_v))
                r[k] = new[k]
    return rows, changed, missing


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("batch", type=Path)
    ap.add_argument("--check", action="store_true", help="바뀔 것만 찍고 쓰지 않는다")
    args = ap.parse_args(argv)
    batch = args.batch
    rows, changed, missing = recompute(batch)
    if missing:
        print(f"{batch}: 실행 기록이 없는 줄 {len(missing)} 개 — 쓰지 않는다 (예: {missing[0]})", file=sys.stderr)
        return 2
    conds = sorted({c[0] for c in changed})
    deltas = [abs(float(new_v) - float(old_v)) for _, _, _, old_v, new_v in changed if old_v != "" and new_v != ""]
    print(f"{batch}: {len(rows)} 줄 가운데 에너지 칸 {len(changed)} 개가 바뀐다"
          + (f" (최대 {max(deltas):.4f} Wh) — 조건 {len(conds)} 개: " + ", ".join(conds) if changed else ""))
    if args.check or not changed:
        return 0
    with open(batch / "runs.csv", newline="") as f:
        fields = csv.DictReader(f).fieldnames
    run_batch.write_csv(batch / "runs.csv", fields, rows)
    # aggregate 는 success 를 참 · 거짓 값으로 본다 — csv 에서 읽은 것은 글자라 바꿔서 넘긴다
    typed = [dict(r, success=str(r["success"]) == "True") for r in rows]
    run_batch.write_csv(batch / "aggregate.csv", run_batch.AGG_FIELDS, run_batch.aggregate(typed))
    meta_path = batch / "batch.json"
    meta = json.loads(meta_path.read_text())
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=REPO, capture_output=True, text=True).stdout.strip()
    meta.setdefault("energy_recomputed", []).append({
        "date": datetime.date.today().isoformat(), "git_commit": commit,
        "energy_cells_changed": len(changed), "conditions_changed": conds,
        "max_change_wh": round(max(deltas), 4) if deltas else None})
    meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n")
    print("  runs.csv · aggregate.csv · batch.json 을 고쳐 썼다")
    return 0


if __name__ == "__main__":
    sys.exit(main())
