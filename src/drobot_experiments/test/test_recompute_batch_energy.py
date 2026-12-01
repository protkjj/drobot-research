#!/usr/bin/env python3
"""배치 에너지 재계산(tools/recompute_batch_energy.py) 테스트 — 시뮬 없이 돈다.

턱의 값이 없던 때의 요약(runs.csv)과 실행 기록을 손으로 만들고, 지금의 모델로 다시 매긴 결과를 본다.
저장소의 에너지 세트(estimated_v1)와 높이맵(scn_sill · scn_open)을 그대로 쓴다.

실행
    python3 -m pytest src/drobot_experiments/test -q
"""
from __future__ import annotations

import csv
import importlib.util
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_executed_energy import Track   # noqa: E402

REPO = Path(__file__).resolve().parents[3]
TOOL = REPO / "tools" / "recompute_batch_energy.py"
if not TOOL.is_file():
    pytest.skip("tools/recompute_batch_energy.py 가 없다", allow_module_level=True)

_spec = importlib.util.spec_from_file_location("recompute_batch_energy", TOOL)
rc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(rc)
rb = rc.run_batch

SET = "estimated_v1"
STEP_WH = 0.0035        # estimated_v1 의 4 cm 문턱 한 번


def read_csv(path: Path) -> list[dict]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


@pytest.fixture
def batch(tmp_path) -> Path:
    """문턱 맵 두 번 · 빈 맵 한 번 · 기동 실패 한 번. 문턱 맵의 에너지는 턱의 값이 없던 때(평지와 같은 값)로 적는다."""
    out = tmp_path / "batch"
    (out / "runs").mkdir(parents=True)
    rows = []
    for world, repeat, seconds in (("scn_sill", 1, 55.0), ("scn_sill", 2, 57.0), ("scn_open", 1, 54.0)):
        run = Track(1.0, 2.0).drive_to(19.0, 2.0).run(world=world, energy_set=SET, duration_s=seconds)
        name = f"{world}__proposed__{SET}__r{repeat:02d}_a1.json"
        (out / "runs" / name).write_text(json.dumps(run))
        rows.append(rb.run_row(world, "proposed", SET, repeat, 1, run, name))
    flat = rows[2]["total_energy_wh"]
    assert rows[0]["total_energy_wh"] == pytest.approx(flat + STEP_WH, abs=6e-4)   # 지금의 모델은 문턱을 센다
    for r in rows[:2]:
        r["total_energy_wh"] = r["ground_energy_wh"] = flat
    rows.append(rb.run_row("scn_open", "proposed", SET, 2, 3, None))               # 끝내 기동하지 못했다
    rb.write_csv(out / "runs.csv", rb.RUN_FIELDS, rows)
    rb.write_csv(out / "aggregate.csv", rb.AGG_FIELDS, rb.aggregate(rows))
    (out / "batch.json").write_text(json.dumps({"interrupted": False}, indent=2) + "\n")
    return out


def snapshot(out: Path) -> dict:
    return {f: (out / f).read_text() for f in ("runs.csv", "aggregate.csv", "batch.json")}


def test_check_reports_and_writes_nothing(batch, capsys):
    before = snapshot(batch)
    assert rc.main(["--check", str(batch)]) == 0
    assert snapshot(batch) == before
    said = capsys.readouterr().out
    assert "에너지 칸 4 개" in said and "scn_sill · proposed" in said      # 두 줄 x (합계 · 지상)


def test_recompute_changes_only_the_energy_cells(batch):
    old = read_csv(batch / "runs.csv")
    assert rc.main([str(batch)]) == 0
    new = read_csv(batch / "runs.csv")
    assert len(new) == len(old) == 4
    for o, n in zip(old, new):
        changed = {k for k in o if o[k] != n[k]}
        if o["world"] == "scn_sill":
            assert changed == {"total_energy_wh", "ground_energy_wh"}
            for k in changed:
                assert float(n[k]) - float(o[k]) == pytest.approx(STEP_WH, abs=6e-4)
        else:
            assert changed == set()                                        # 빈 맵 · 기동 실패 줄은 그대로
    # aggregate.csv 는 고친 값에서 다시 만든다 — 횟수 · 시간은 그대로
    agg = {r["world"]: r for r in read_csv(batch / "aggregate.csv")}
    assert float(agg["scn_sill"]["energy_mean_wh"]) == pytest.approx(float(new[0]["total_energy_wh"]), abs=1e-9)
    assert (agg["scn_sill"]["n"], agg["scn_sill"]["succeeded"], agg["scn_sill"]["time_mean_s"]) == ("2", "2", "56.0")
    assert (agg["scn_open"]["n"], agg["scn_open"]["started"], agg["scn_open"]["succeeded"]) == ("2", "1", "1")
    assert agg["scn_open"]["failed_attempts"] == "3"
    # batch.json 에 무엇을 언제 고쳤는지 남는다. 원래 있던 값은 그대로다
    meta = json.loads((batch / "batch.json").read_text())
    assert meta["interrupted"] is False
    (note,) = meta["energy_recomputed"]
    assert note["energy_cells_changed"] == 4 and note["conditions_changed"] == ["scn_sill · proposed"]
    assert note["max_change_wh"] == pytest.approx(STEP_WH, abs=6e-4)

    # 한 번 더 돌리면 바뀔 것이 없고, 아무것도 다시 쓰지 않는다
    after = snapshot(batch)
    assert rc.main([str(batch)]) == 0
    assert snapshot(batch) == after


def test_missing_run_record_stops_before_writing(batch, capsys):
    (batch / "runs" / f"scn_sill__proposed__{SET}__r02_a1.json").unlink()
    before = snapshot(batch)
    assert rc.main([str(batch)]) == 2
    assert snapshot(batch) == before                                       # 일부만 고친 표를 남기지 않는다
    assert "실행 기록이 없는 줄 1 개" in capsys.readouterr().err
