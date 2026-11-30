#!/usr/bin/env python3
"""반복 실행기(tools/run_batch.py) 테스트 — 시뮬 없이 돈다.

./sync.sh 대신 가짜 스크립트를 끼워 넣어 (--sync) 다시 시도·집계·파일 이름을 확인한다.
가짜는 ./sync.sh run 과 같은 약속을 지킨다: 환경변수 DROBOT_RUN_JSON 자리에 결과를 쓰고,
기동에 실패하면 0 이 아닌 값으로 끝난다.

실행
    python3 -m pytest src/drobot_experiments/test -q
"""
from __future__ import annotations

import csv
import importlib.util
import json
import stat
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_executed_energy import Track, plan   # noqa: E402

REPO = Path(__file__).resolve().parents[3]
RUNNER = REPO / "tools" / "run_batch.py"
if not RUNNER.is_file():
    pytest.skip("tools/run_batch.py 가 없다", allow_module_level=True)

_spec = importlib.util.spec_from_file_location("run_batch", RUNNER)
rb = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(rb)

# ./sync.sh 흉내. state 폴더의 plan.json 이 월드마다 호출 순서대로 무슨 일이 날지 정한다.
#   fail     Nav2 가 안 올라왔다 (결과 없이 1 로 끝남)
#   null     목표가 거부됐다 (JSON 은 있지만 result 가 없다)
#   ok       성공한 실행
#   그 밖    그 이름을 result 로 (aborted, timeout)
FAKE_SYNC = r'''#!/usr/bin/env python3
import json, os, sys
from pathlib import Path

state = Path(os.environ["FAKE_STATE"])
with open(state / "calls.log", "a") as f:
    f.write(json.dumps({"argv": sys.argv[1:],
                        "energy": os.environ.get("DROBOT_ENERGY"),
                        "launch": os.environ.get("DROBOT_LAUNCH_ARGS"),
                        "summary": os.environ.get("DROBOT_RUN_SUMMARY", "<unset>"),
                        "flight": os.environ.get("DROBOT_FLIGHT_BACKEND", "<unset>"),
                        "json": os.environ.get("DROBOT_RUN_JSON")}) + "\n")
if sys.argv[1] == "stop":
    sys.exit(0)
world = sys.argv[2]
steps = json.loads((state / "plan.json").read_text()).get(world, ["ok"])
counter = state / f"n_{world}"
n = int(counter.read_text()) if counter.exists() else 0
counter.write_text(str(n + 1))
step = steps[min(n, len(steps) - 1)]
print(f"fake sync: run {world} -> {step}")
if step == "fail":
    print("!! bt_navigator 가 active 가 아니다", file=sys.stderr)
    sys.exit(1)
run = json.loads((state / f"{world}.json").read_text())
run["energy_set"] = os.environ["DROBOT_ENERGY"]
# record_run 은 mode_manager 에 물어 적는다 — 안 줬으면 mode_switch_params.yaml 의 기본값 sim
run["flight_backend"] = os.environ.get("DROBOT_FLIGHT_BACKEND") or "sim"
run["duration_s"] += 2.0 * n            # 실행마다 조금씩 다르게 — 표준편차가 0 이 아니게
if step == "null":
    run["result"] = None
elif step != "ok":
    run["result"] = step
dest = Path(os.environ["DROBOT_RUN_JSON"])
dest.parent.mkdir(parents=True, exist_ok=True)
dest.write_text(json.dumps(run))
'''


@pytest.fixture
def fake(tmp_path):
    """가짜 sync 와 월드별 기록 틀. (스크립트 경로, state 폴더)."""
    state = tmp_path / "state"
    state.mkdir()
    script = tmp_path / "fake_sync.py"
    script.write_text(FAKE_SYNC)
    script.chmod(script.stat().st_mode | stat.S_IXUSR)

    ground = Track(1.0, 3.0).drive_to(19.0, 3.0)                       # 18 m, 비행 없음
    (state / "scn_open.json").write_text(json.dumps(ground.run(world="scn_open",
                                                               duration_s=55.0)))
    hop = Track(1.0, 3.0).drive_to(9.0, 3.0)
    t_up = hop.t + 0.06
    hop.fly_hop(11.0, 3.0).drive_to(19.0, 3.0)                         # 16 m + 2 m 비행
    (state / "scn_blocked.json").write_text(json.dumps(hop.run(
        world="scn_blocked", duration_s=72.0,
        takeoff_plans=[{"t": round(t_up, 6), "switches": plan((9.0, 3.0), (11.0, 3.0))}])))
    return script, state


def calls(state: Path) -> list[dict]:
    return [json.loads(line) for line in (state / "calls.log").read_text().splitlines()]


def run_batch(monkeypatch, fake, out: Path, steps: dict, *extra) -> int:
    script, state = fake
    (state / "plan.json").write_text(json.dumps(steps))
    monkeypatch.setenv("FAKE_STATE", str(state))
    monkeypatch.delenv("DROBOT_LAUNCH_ARGS", raising=False)
    monkeypatch.delenv("DROBOT_RUN_SUMMARY", raising=False)
    if "DROBOT_FLIGHT_BACKEND" not in getattr(monkeypatch, "_keep_env", ()):
        monkeypatch.delenv("DROBOT_FLIGHT_BACKEND", raising=False)
    return rb.main(["--sync", str(script), "--out", str(out), *extra])


def read_csv(path: Path) -> list[dict]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


# ---------------------------------------------------------------------------
# 가짜 sync 로 배치 전체
# ---------------------------------------------------------------------------
def test_batch_retries_start_failures_and_aggregates(monkeypatch, fake, tmp_path):
    out = tmp_path / "out"
    code = run_batch(
        monkeypatch, fake, out,
        {"scn_open": ["fail", "ok", "ok"],                 # 반복 1: 한 번 실패 뒤 성공
         "scn_blocked": ["null", "fail", "ok", "aborted"]},  # 반복 1: 두 번 실패, 반복 2: aborted
        "--worlds", "scn_open", "scn_blocked", "--energy", "estimated_v1", "--repeats", "2")
    assert code == 0

    rows = read_csv(out / "runs.csv")
    assert list(rows[0]) == rb.RUN_FIELDS
    key = [(r["world"], r["repeat"], r["attempts"], r["result"]) for r in rows]
    assert key == [("scn_open", "1", "2", "succeeded"),
                   ("scn_blocked", "1", "3", "succeeded"),
                   ("scn_open", "2", "1", "succeeded"),
                   ("scn_blocked", "2", "1", "aborted")]      # aborted 는 다시 돌리지 않는다

    # 시도마다 다른 이름 — 거부된 시도(result 없음)의 JSON 도 남는다
    names = sorted(p.name for p in (out / "runs").iterdir())
    assert names == ["scn_blocked__proposed__estimated_v1__r01_a1.json",
                     "scn_blocked__proposed__estimated_v1__r01_a3.json",
                     "scn_blocked__proposed__estimated_v1__r02_a1.json",
                     "scn_open__proposed__estimated_v1__r01_a2.json",
                     "scn_open__proposed__estimated_v1__r02_a1.json"]
    assert [r["json"] for r in rows] == ["scn_open__proposed__estimated_v1__r01_a2.json",
                                         "scn_blocked__proposed__estimated_v1__r01_a3.json",
                                         "scn_open__proposed__estimated_v1__r02_a1.json",
                                         "scn_blocked__proposed__estimated_v1__r02_a1.json"]
    assert {r["planner"] for r in rows} == {"proposed"}      # 기본 플래너
    # 실패한 시도의 출력도 남는다
    log = (out / "logs" / "scn_open__proposed__estimated_v1__r01_a1.log").read_text()
    assert "bt_navigator" in log

    # 실행별 값 — Part 1 의 계산과 같다
    open1, blocked1 = rows[0], rows[1]
    assert (open1["takeoffs"], blocked1["takeoffs"]) == ("0", "1")
    assert float(open1["distance_m"]) == pytest.approx(18.0)
    assert float(open1["ground_energy_wh"]) == pytest.approx(0.03056 * 18.0, abs=1e-3)
    assert float(open1["flight_energy_wh"]) == 0.0
    v1_hop = 1.424 + 1.139 + 2 * 0.0354 * 0.8 + 0.5694 * 2.0
    assert float(blocked1["flight_energy_wh"]) == pytest.approx(v1_hop, abs=1e-3)
    assert float(blocked1["total_energy_wh"]) == pytest.approx(0.03056 * 16.0 + v1_hop, abs=2e-3)
    assert open1["planner_time_s"] == "0.5"

    agg = {r["world"]: r for r in read_csv(out / "aggregate.csv")}
    a_open, a_blocked = agg["scn_open"], agg["scn_blocked"]
    assert (a_open["n"], a_open["started"], a_open["succeeded"], a_open["success_rate"],
            a_open["failed_attempts"]) == ("2", "2", "2", "1.0", "1")
    # 가짜는 호출 n 번째에 2n 초를 더한다: 성공한 두 실행은 57, 59 s
    assert float(a_open["time_mean_s"]) == pytest.approx(58.0)
    assert float(a_open["time_std_s"]) == pytest.approx(2 ** 0.5, abs=0.01)
    assert float(a_open["energy_mean_wh"]) == pytest.approx(0.03056 * 18.0, abs=1e-3)
    assert float(a_open["energy_std_wh"]) == 0.0
    assert (a_blocked["n"], a_blocked["started"], a_blocked["succeeded"],
            a_blocked["success_rate"], a_blocked["failed_attempts"]) == ("2", "2", "1", "0.5", "2")
    assert a_blocked["time_std_s"] == "" and a_blocked["energy_std_wh"] == ""   # 성공 1 건뿐

    meta = json.loads((out / "batch.json").read_text())
    assert (meta["failed_attempts"], meta["runs_retried"], meta["runs_not_started"]) == (3, 2, 0)
    assert meta["runs_done"] == meta["runs_planned"] == 4 and meta["interrupted"] is False

    # sync 를 부른 방식: 실패한 시도 뒤마다 stop, 끝에 stop. gui 는 넘기지 않는다
    log = calls(fake[1])
    runs = [c for c in log if c["argv"][0] == "run"]
    assert [c["argv"] for c in runs][:2] == [["run", "scn_open", "proposed"]] * 2
    assert len(runs) == 7 and sum(1 for c in log if c["argv"] == ["stop"]) == 4
    assert log[-1]["argv"] == ["stop"]
    assert {c["energy"] for c in runs} == {"estimated_v1"}
    assert {c["launch"] for c in runs} == {"use_prior_map:=true slam:=false"}
    assert {c["summary"] for c in runs} == {""}            # 팀 기록에 남기지 않는다
    assert len({c["json"] for c in runs}) == 7             # 시도마다 다른 결과 경로


def test_batch_gives_up_after_bounded_retries(monkeypatch, fake, tmp_path):
    out = tmp_path / "out"
    code = run_batch(monkeypatch, fake, out, {"scn_open": ["fail"]},
                     "--worlds", "scn_open", "--repeats", "1", "--retries", "1")
    assert code == 1                                        # 못 돌린 실행이 있다
    (row,) = read_csv(out / "runs.csv")
    assert (row["attempts"], row["result"], row["success"]) == ("2", "start_failed", "False")
    assert row["total_energy_wh"] == "" and row["duration_s"] == "" and row["json"] == ""
    (agg,) = read_csv(out / "aggregate.csv")
    assert (agg["n"], agg["started"], agg["succeeded"], agg["success_rate"],
            agg["failed_attempts"], agg["time_mean_s"]) == ("1", "0", "0", "", "2", "")
    assert len([c for c in calls(fake[1]) if c["argv"][0] == "run"]) == 2


def test_planner_dimension(monkeypatch, fake, tmp_path):
    """플래너(방식)도 한 축이다: sync.sh 의 둘째 인자, CSV 의 열, 집계의 묶음, 파일 이름."""
    out = tmp_path / "out"
    steps = {"scn_blocked": ["ok", "fail", "ok", "ok", "aborted"]}
    code = run_batch(monkeypatch, fake, out, steps,
                     "--worlds", "scn_blocked", "--planners", "proposed", "rover_only",
                     "--energy", "estimated_v1", "estimated_v0", "--repeats", "1")
    assert code == 0
    rows = read_csv(out / "runs.csv")
    # 순서: 월드 → 플래너 → 세트
    assert [(r["planner"], r["energy"], r["attempts"], r["result"]) for r in rows] == [
        ("proposed", "estimated_v1", "1", "succeeded"),
        ("proposed", "estimated_v0", "2", "succeeded"),
        ("rover_only", "estimated_v1", "1", "succeeded"),
        ("rover_only", "estimated_v0", "1", "aborted")]
    assert [r["json"] for r in rows] == [
        "scn_blocked__proposed__estimated_v1__r01_a1.json",
        "scn_blocked__proposed__estimated_v0__r01_a2.json",
        "scn_blocked__rover_only__estimated_v1__r01_a1.json",
        "scn_blocked__rover_only__estimated_v0__r01_a1.json"]
    # 방식이 달라도 에너지는 그 실행을 띄운 세트의 계수로 매긴다 (같은 궤적이면 같은 값)
    by = {(r["planner"], r["energy"]): r for r in rows}
    assert (by["rover_only", "estimated_v1"]["total_energy_wh"]
            == by["proposed", "estimated_v1"]["total_energy_wh"])
    assert (float(by["rover_only", "estimated_v0"]["total_energy_wh"])
            < float(by["rover_only", "estimated_v1"]["total_energy_wh"]))

    agg = read_csv(out / "aggregate.csv")
    assert list(agg[0]) == rb.AGG_FIELDS
    assert [(g["world"], g["planner"], g["energy"], g["n"], g["succeeded"], g["failed_attempts"])
            for g in agg] == [("scn_blocked", "proposed", "estimated_v1", "1", "1", "0"),
                              ("scn_blocked", "proposed", "estimated_v0", "1", "1", "1"),
                              ("scn_blocked", "rover_only", "estimated_v1", "1", "1", "0"),
                              ("scn_blocked", "rover_only", "estimated_v0", "1", "0", "0")]
    runs = [c for c in calls(fake[1]) if c["argv"][0] == "run"]
    assert [c["argv"][2] for c in runs] == ["proposed", "proposed", "proposed",
                                            "rover_only", "rover_only"]
    assert json.loads((out / "batch.json").read_text())["planners"] == ["proposed", "rover_only"]


def test_all_planner_names_are_accepted(monkeypatch, fake, tmp_path):
    names = ["proposed", "rover_only", "drone_only", "shortest_hybrid", "smac2d"]
    assert sorted(rb.trial_summary.PLANNERS) == sorted(names)
    out = tmp_path / "out"
    assert run_batch(monkeypatch, fake, out, {}, "--worlds", "scn_open", "--repeats", "1",
                     "--planners", *names) == 0
    assert [r["planner"] for r in read_csv(out / "runs.csv")] == names
    with pytest.raises(SystemExit):
        rb.parse_args(["--worlds", "scn_open", "--planners", "astar"])


def test_summary_and_launch_args_are_forwarded(monkeypatch, fake, tmp_path):
    run_batch(monkeypatch, fake, tmp_path / "a", {},
              "--worlds", "scn_open", "--repeats", "1", "--summary", "team",
              "--launch-args", "slam:=false", "--planners", "smac2d", "--energy", "derived")
    run_batch(monkeypatch, fake, tmp_path / "b", {},
              "--worlds", "scn_open", "--repeats", "1", "--summary", "dumps/try.csv")
    runs = [c for c in calls(fake[1]) if c["argv"][0] == "run"]
    assert runs[0]["summary"] == "<unset>"                  # sync.sh 기본값 = 팀 기록
    assert (runs[0]["launch"], runs[0]["energy"]) == ("slam:=false", "derived")
    assert runs[0]["argv"] == ["run", "scn_open", "smac2d"]
    assert runs[1]["summary"] == "dumps/try.csv"


def test_flight_backend_is_forwarded_and_recorded(monkeypatch, fake, tmp_path, capsys):
    """비행 백엔드: sync.sh 에는 환경변수로, batch.json 과 runs.csv 에는 무엇으로 돌았는지."""
    # 안 주면 넘기지 않는다 (sync.sh 기본 = 운동학 재생). 셸에 남은 값도 섞이지 않는다
    monkeypatch._keep_env = ("DROBOT_FLIGHT_BACKEND",)
    a = tmp_path / "a"
    assert run_batch(monkeypatch, fake, a, {}, "--worlds", "scn_blocked", "--repeats", "1") == 0
    assert calls(fake[1])[0]["flight"] == "<unset>"
    assert json.loads((a / "batch.json").read_text())["flight_backend"] == "sim"
    (row,) = read_csv(a / "runs.csv")
    assert (row["flight_backend"], row["air_time_s"], row["flight_energy_sim_wh"]) == ("sim", "", "")

    b = tmp_path / "b"
    assert run_batch(monkeypatch, fake, b, {}, "--worlds", "scn_blocked", "--repeats", "1",
                     "--flight-backend", "gz_multicopter") == 0
    run = [c for c in calls(fake[1]) if c["argv"][0] == "run"][-1]
    assert run["flight"] == "gz_multicopter"
    assert json.loads((b / "batch.json").read_text())["flight_backend"] == "gz_multicopter"
    (row,) = read_csv(b / "runs.csv")
    assert row["flight_backend"] == "gz_multicopter"
    assert "기록에 적힌 비행 백엔드" not in capsys.readouterr().out

    # 환경변수가 기본값이 된다 (DROBOT_LAUNCH_ARGS 와 같은 규칙)
    monkeypatch.setenv("DROBOT_FLIGHT_BACKEND", "gz_multicopter")
    assert rb.parse_args(["--worlds", "scn_open"]).flight_backend == "gz_multicopter"
    assert rb.parse_args(["--worlds", "scn_open", "--flight-backend", "sim"]).flight_backend == "sim"
    monkeypatch.delenv("DROBOT_FLIGHT_BACKEND")
    assert rb.parse_args(["--worlds", "scn_open"]).flight_backend is None


def test_recorded_flight_backend_mismatch_is_reported(monkeypatch, fake, tmp_path, capsys):
    """돌리려던 백엔드와 기록에 적힌 것이 다르면 알린다 (mode_manager 가 다른 값으로 떴다)."""
    script, state = fake
    script.write_text(script.read_text().replace(
        'run["flight_backend"] = os.environ.get("DROBOT_FLIGHT_BACKEND") or "sim"',
        'run["flight_backend"] = "sim"'))
    assert run_batch(monkeypatch, fake, tmp_path / "out", {}, "--worlds", "scn_blocked",
                     "--repeats", "1", "--flight-backend", "gz_multicopter") == 0
    assert "기록에 적힌 비행 백엔드가 'sim'" in capsys.readouterr().out


def test_physical_flight_row_has_air_time_and_rotor_energy():
    """물리 비행 기록 한 건 -> runs.csv 의 뜬 시간과 시뮬 로터 에너지."""
    tr = Track(1.0, 3.0, z=0.0).drive_to(9.0, 3.0)
    t_up = tr.t + 0.06
    tr.fly_physical(11.0, 3.0).drive_to(19.0, 3.1)
    run = tr.run(world="scn_blocked", energy_set="estimated_v1", flight_backend="gz_multicopter",
                 flight_energy_sim_wh=2.1234,
                 takeoff_plans=[{"t": round(t_up, 6), "switches": plan((9.0, 3.0), (11.0, 3.0))}])
    row = rb.run_row("scn_blocked", "proposed", "estimated_v1", 1, 1, run, "x.json")
    assert (row["takeoffs"], row["flight_backend"]) == (1, "gz_multicopter")
    assert row["air_time_s"] == pytest.approx(12.93, abs=0.15)   # 이륙 5 + 순항 4 + 정지 1 + 하강 4.6 - 바닥 근처 1.7
    assert row["flight_energy_sim_wh"] == 2.123
    v1_hop = 1.424 + 1.139 + 2 * 0.0354 * 0.8 + 0.5694 * 2.0
    assert row["flight_energy_wh"] == pytest.approx(v1_hop, abs=0.02)


def test_existing_output_folder_is_refused(monkeypatch, fake, tmp_path):
    out = tmp_path / "out"
    assert run_batch(monkeypatch, fake, out, {}, "--worlds", "scn_open", "--repeats", "1") == 0
    assert run_batch(monkeypatch, fake, out, {}, "--worlds", "scn_open", "--repeats", "1") == 2
    assert len(read_csv(out / "runs.csv")) == 1             # 앞의 결과는 그대로다


def test_resume_runs_only_what_is_missing(monkeypatch, fake, tmp_path):
    """끊긴 배치를 이어 돌린다 — 끝난 실행은 다시 돌리지 않고, 집계는 전부를 본다."""
    out = tmp_path / "out"
    script, state = fake
    # 먼저 반복 1 만 (끊긴 배치를 흉내 낸다: 같은 폴더에 2 실행이 끝나 있다)
    assert run_batch(monkeypatch, fake, out, {}, "--worlds", "scn_open", "scn_blocked",
                     "--repeats", "1") == 0
    assert len(read_csv(out / "runs.csv")) == 2
    n_before = sum(1 for c in calls(state) if c["argv"][0] == "run")

    # 같은 폴더에 반복 3 으로 이어 돌린다 — 반복 2·3 의 4 실행만 새로 돈다
    assert run_batch(monkeypatch, fake, out, {}, "--worlds", "scn_open", "scn_blocked",
                     "--repeats", "3", "--resume") == 0
    rows = read_csv(out / "runs.csv")
    assert len(rows) == 6
    assert sorted((r["world"], int(r["repeat"])) for r in rows) == sorted(
        (w, k) for w in ("scn_open", "scn_blocked") for k in (1, 2, 3))
    assert sum(1 for c in calls(state) if c["argv"][0] == "run") - n_before == 4

    agg = {r["world"]: r for r in read_csv(out / "aggregate.csv")}
    assert agg["scn_open"]["n"] == "3" and agg["scn_open"]["succeeded"] == "3"
    assert agg["scn_blocked"]["success_rate"] == "1.0"
    meta = json.loads((out / "batch.json").read_text())
    assert meta["resumed_with_done"] == 2 and meta["runs_planned"] == 6 and meta["runs_done"] == 6


def test_batch_json_records_the_code_version(monkeypatch, fake, tmp_path):
    """어느 코드로 돌렸는지 남는다 — 결과를 나중에 커밋과 맞춰 볼 수 있게."""
    out = tmp_path / "out"
    assert run_batch(monkeypatch, fake, out, {}, "--worlds", "scn_open", "--repeats", "1") == 0
    meta = json.loads((out / "batch.json").read_text())
    assert "git_commit" in meta and "git_modified_tracked_files" in meta
    if meta["git_commit"] is not None:                      # git 저장소 안에서 돌 때
        assert len(meta["git_commit"]) == 40
        assert isinstance(meta["git_modified_tracked_files"], int)
    assert meta["finished"] is not None and meta["interrupted"] is False


@pytest.mark.parametrize("args", [
    ["--worlds", "no_such_world"],
    ["--worlds", "scn_open", "--energy", "no_such_set"],
    ["--worlds", "scn_open", "--repeats", "0"],
    ["--worlds", "scn_open", "--summary", "bad path.csv"],
    ["--worlds", "scn_open", "--planners", "no_such_planner"],
    ["--worlds", "scn_open", "--flight-backend", "px4"],
])
def test_bad_arguments_are_rejected_before_any_run(monkeypatch, fake, tmp_path, args):
    with pytest.raises(SystemExit):
        run_batch(monkeypatch, fake, tmp_path / "out", {}, *args)
    assert not (fake[1] / "calls.log").exists()


# ---------------------------------------------------------------------------
# 조각들
# ---------------------------------------------------------------------------
def test_read_started_run(tmp_path):
    p = tmp_path / "r.json"
    assert rb.read_started_run(1, p)[0] is None             # sync.sh 가 실패로 끝남
    assert rb.read_started_run(0, p)[0] is None             # 결과가 없다
    p.write_text("{not json")
    assert rb.read_started_run(0, p)[0] is None
    p.write_text(json.dumps({"result": None}))
    run, why = rb.read_started_run(0, p)
    assert run is None and "result" in why                  # 목표 거부
    p.write_text(json.dumps({"result": "aborted"}))
    assert rb.read_started_run(0, p)[0] == {"result": "aborted"}   # aborted 는 결과다
    assert rb.read_started_run(0, p, timed_out=True)[0] is None


def test_aggregate_counts_and_statistics():
    def row(world, attempts, result, t="", wh="", planner="proposed"):
        r = dict.fromkeys(rb.RUN_FIELDS, "")
        r.update(world=world, energy="e", planner=planner, attempts=attempts,
                 result=result, success=result == "succeeded", duration_s=t, total_energy_wh=wh)
        return r

    rows = [row("a", 1, "succeeded", 50.0, 4.0), row("a", 2, "succeeded", 54.0, 4.4),
            row("a", 1, "succeeded", 58.0, 4.8), row("a", 1, "timeout", 185.0, 9.9),
            row("a", 3, rb.START_FAILED),
            row("b", 3, rb.START_FAILED),
            row("a", 1, "succeeded", 30.0, 1.0, planner="rover_only")]
    a, b, a_rover = rb.aggregate(rows)
    # 같은 월드라도 플래너가 다르면 따로 모은다
    assert (a_rover["planner"], a_rover["n"], a_rover["time_mean_s"]) == ("rover_only", 1, 30.0)
    assert (a["n"], a["started"], a["succeeded"]) == (5, 4, 3)
    assert a["success_rate"] == 0.75
    assert a["failed_attempts"] == 1 + 3                    # 다시 시도 1 + 끝내 실패 3
    assert (a["time_mean_s"], a["time_std_s"]) == (54.0, 4.0)      # timeout 은 평균에 안 든다
    assert (a["energy_mean_wh"], a["energy_std_wh"]) == (4.4, 0.4)
    assert (b["n"], b["started"], b["success_rate"], b["failed_attempts"]) == (1, 0, "", 3)
    assert b["time_mean_s"] == "" and b["energy_mean_wh"] == ""
