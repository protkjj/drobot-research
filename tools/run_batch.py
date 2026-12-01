#!/usr/bin/env python3
"""같은 실험을 여러 번 돌리고 모은다 — 월드 x 플래너(방식) x 에너지 세트 x 반복.

왜 필요한가
    ./sync.sh run 은 한 번 돌리고 benchmark/results/sim_<월드>_<세트>.json 을 덮어쓴다.
    그래서 Gazebo 확인이 맵·세트마다 1 회뿐이었고 평균도 편차도 없었다. 그리고 launch
    아홉 번에 한 번쯤은 Nav2 가 올라오지 않는다 (bt_navigator 가 inactive, RUN.md 2 절).
    손으로 다시 돌리면 몇 번 실패했는지가 어디에도 남지 않는다.

하는 일
    조합마다 ./sync.sh run 을 차례로 부른다 (시뮬은 한 번에 하나, 항상 headless).
    - 기동에 실패하면 정해진 횟수만큼 다시 시도하고, 실패한 시도를 세어 보고한다
    - 시도마다 JSON 을 다른 이름으로 남긴다 (benchmark/results/sim_*.json 은 건드리지 않는다)
    - 실행별 CSV 와 월드 x 플래너 x 세트 집계표를 만든다
    - 따로 말하지 않으면 팀의 실험 기록(data/trial_summary.csv)에 아무것도 덧붙이지 않는다
    순서는 반복 1 의 모든 조합 → 반복 2 의 모든 조합 … 이다. 중간에 끊어도 조합마다 고르게 남는다.

'기동 실패' 로 보는 것 — 다시 시도한다
    ./sync.sh run 이 0 이 아닌 값으로 끝났다   Nav2 가 안 올라옴, 결과 JSON 이 없음
    결과 JSON 의 result 가 비어 있다           목표가 거부됐다 (주행을 시작하지 못했다)
    한 번의 시도가 --attempt-timeout 을 넘겼다
  aborted · timeout · canceled 는 기동 실패가 아니라 실험 결과다. 다시 돌리지 않고 그대로 센다.

사용법 (저장소 루트에서. 빌드는 미리 해 둘 것 — ./sync.sh build)
    tools/run_batch.py --worlds scn_short_detour scn_blocked --energy estimated_v1 --repeats 5
    tools/run_batch.py --worlds scn_mixed --energy estimated_v1 estimated_v0 --repeats 3 \\
        --out benchmark/results/batch/mixed_v1_v0
    tools/run_batch.py --worlds scn_mixed --planners proposed rover_only shortest_hybrid \\
        --repeats 3

    --worlds W [W ...]        월드 이름들
    --planners P [P ...]      플래너(방식)들 — ./sync.sh run <world> <planner> 의 둘째 인자 (기본 proposed).
                              proposed · rover_only · drone_only · shortest_hybrid · smac2d
                              (RUN 3-F). 어느 방식이든 에너지 칸은 그 실행을
                              띄운 에너지 세트로 매긴다 (계획하는 법만 다르고 기체는 같다)
    --energy S [S ...]        에너지 세트들 (기본 estimated_v1)
    --repeats N               조합마다 반복 횟수 (기본 3)
    --retries K               기동 실패 때 더 시도할 횟수 (기본 2 — 한 실행에 많아야 3 번)
    --launch-args "..."       launch 에 넘길 인자 = DROBOT_LAUNCH_ARGS. 기본은
                              "use_prior_map:=true slam:=false" (비행이 들어가는 맵, RUN.md 3-D).
                              환경변수 DROBOT_LAUNCH_ARGS 가 있으면 그것이 기본이 된다
    --flight-backend B        비행 구간을 어떻게 수행하나 = DROBOT_FLIGHT_BACKEND (RUN.md 3-G)
                                sim             운동학 재생 — 로봇을 착륙점에 옮겨 놓는다 (기본)
                                gz_multicopter  물리 비행 — 가상 로터로 실제로 난다. 로터 전력도 기록한다
                              환경변수 DROBOT_FLIGHT_BACKEND 가 있으면 그것이 기본이 된다
    --run-timeout SEC         record_run 의 기록 시간 = DROBOT_RUN_TIMEOUT (안 주면 180)
    --summary none|team|경로  요약 한 줄(trial_summary)을 어디에 남길지 (기본 none)
                                none  남기지 않는다 — 시험 삼아 돌릴 때
                                team  data/trial_summary.csv (팀의 실험 기록). 기동에 실패한
                                      시도도 record_run 까지 갔으면 한 줄씩 남는다
                                경로  저장소 기준 상대 경로의 다른 CSV (있는 폴더여야 한다)
    --out DIR                 출력 폴더 (기본 benchmark/results/batch/<시작 시각>)
    --render3d 방식 ...       배치가 끝나면 3D 재생 그림을 <출력>/render3d/ 에 만든다 (benchmark/four_planner_lab/render_batch_3d.py).
                              조건마다 정지 그림, 여기 적은 방식은 영상도 (기본 proposed · 'all' · 'none' 은 영상 없이 · 'off' 는 아예 안 한다).
                              그리는 환경(~/.venvs/drobot-viz, 환경변수 DROBOT_VIZ_PYTHON 으로 바꿀 수 있다)이 없으면 건너뛴다.
                              시뮬을 다 끈 뒤에 그리고, 그리기가 끝나야 돌아온다 — 이어서 도는 다음 배치와 겹치지 않는다
    --attempt-timeout SEC     시도 하나의 벽시계 상한 (기본 기록 시간 + 420)
    --verbose                 ./sync.sh 의 출력을 그대로 보여준다

출력 (--out 아래)
    runs/<월드>__<플래너>__<세트>__r<반복>_a<시도>.json   시도마다의 기록 (record_run 의 JSON)
    logs/<같은 이름>.log                          그 시도의 ./sync.sh 출력
    logs/<같은 이름>.sim.log · .mode_manager.log  그 시도의 시뮬 로그 (시뮬을 돌린 머신에서 부를 때만)
    runs.csv                                       실행별 한 줄 — 끝날 때마다 덧붙인다
    render3d/                                      3D 재생 그림 · 영상과 index.html (--render3d) — git 이 무시한다
    aggregate.csv                                  월드 x 플래너 x 세트 집계
    batch.json                                     어떻게 돌렸는지 (인자, 시각, 코드의 커밋, 실패한 시도 수).
                                                   시작할 때 쓰고 끝에 채운다 — 중간에 죽어도 남는다

runs.csv 의 열
    world · planner · energy · repeat
    attempts          시도 횟수 (1 이면 한 번에 됐다)
    result            succeeded · aborted · timeout · canceled · start_failed (끝내 기동 못 함)
    success           result 가 succeeded 인가
    duration_s        기록 시간 (record_run 시작 ~ 끝, 토픽 대기 5 s 포함)
    distance_m        odom 누적 길이 (비행으로 건너뛴 거리 포함)
    takeoffs          실제로 수행한 비행 횟수 (계획이 아니라 실행)
    total_energy_wh · ground_energy_wh · flight_energy_wh
                      모델 값이다, 측정이 아니다 — 플래너의 에너지 모델을 실제로 간 궤적에
                      적용했다 (src/drobot_experiments/drobot_experiments/executed_energy.py)
    planner_time_s    목표를 보낸 뒤 첫 계획까지
    flight_backend    그 실행의 mode_manager 가 쓴 비행 백엔드 (기록에 적힌 값)
    air_time_s        떠 있던 시간의 합 — 물리 비행에서만 (odom 의 높이로 잰다)
    flight_energy_sim_wh
                      시뮬 가상 로터의 회전 속도로 잰 비행 에너지 — 물리 비행에서만. 시뮬 기체
                      (2.7 kg, x500 급 모터 상수)의 값이라 위 모델 값(v1 추정)과 기준이 다르다.
                      둘을 더하거나 바꿔 쓰지 않는다
    json              runs/ 안의 파일 이름

aggregate.csv 의 열 (world · planner · energy 마다 한 줄)
    n                 돌리려던 실행 수
    started           주행을 시작한 실행 수 (n - 끝내 기동 못 한 것)
    succeeded · success_rate (= succeeded / started)
    failed_attempts   기동에 실패한 시도 수 (다시 시도해서 된 것도 센다)
    time_mean_s · time_std_s · energy_mean_wh · energy_std_wh
                      성공한 실행만으로 낸다. 표준편차는 n-1 로 나눈 값이고 2 건 미만이면 비운다

끝나면 (Ctrl+C 로 끊어도) ./sync.sh stop 을 부른다.
끝 상태: 끝내 기동하지 못한 실행이 있거나 중간에 끊겼으면 1, 아니면 0.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import re
import shutil
import signal
import statistics
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src" / "drobot_experiments"))

from drobot_experiments import executed_energy, trial_summary  # noqa: E402

DEFAULT_LAUNCH_ARGS = "use_prior_map:=true slam:=false"
START_FAILED = "start_failed"
RECORD_TIMEOUT_DEFAULT = 180.0      # record_run --timeout 의 기본값
# 시도 하나에 기록 시간 말고 드는 것: launch, Nav2 대기(최대 120 s), 액션 서버·목표 대기(45 s), 종료
ATTEMPT_OVERHEAD_S = 420.0

RUN_FIELDS = ["world", "planner", "energy", "repeat", "attempts", "result", "success",
              "duration_s", "distance_m", "takeoffs",
              "total_energy_wh", "ground_energy_wh", "flight_energy_wh",
              "planner_time_s", "flight_backend", "air_time_s", "flight_energy_sim_wh", "json"]
FLIGHT_BACKENDS = ["sim", "gz_multicopter"]
AGG_FIELDS = ["world", "planner", "energy", "n", "started", "succeeded", "success_rate",
              "failed_attempts", "time_mean_s", "time_std_s",
              "energy_mean_wh", "energy_std_wh"]


# ---------------------------------------------------------------------------
# 결과 읽기 · 집계 — 시뮬 없이 검증된다 (src/drobot_experiments/test/test_run_batch.py)
# ---------------------------------------------------------------------------
def read_started_run(returncode, json_path: Path, timed_out: bool = False):
    """시도 하나가 주행을 시작했나. 시작했으면 (기록, ""), 아니면 (None, 이유)."""
    if timed_out:
        return None, "시도 시간 초과"
    if returncode != 0:
        return None, f"./sync.sh run 이 {returncode} 로 끝났다 (Nav2 기동 실패이거나 결과가 없다)"
    if not json_path.is_file():
        return None, "결과 JSON 이 없다"
    try:
        run = json.loads(json_path.read_text())
    except (OSError, ValueError) as e:
        return None, f"결과 JSON 을 읽지 못했다 ({e})"
    if not isinstance(run, dict) or run.get("result") is None:
        return None, "목표가 받아들여지지 않았다 (result 가 비어 있다)"
    return run, ""


def run_row(world: str, planner: str, energy: str, repeat: int, attempts: int,
            run: dict | None, json_name: str = "") -> dict:
    """실행 하나를 runs.csv 한 줄로. run 이 None 이면 끝내 기동하지 못한 것이다."""
    row = dict.fromkeys(RUN_FIELDS, "")
    row.update(world=world, planner=planner, energy=energy, repeat=repeat, attempts=attempts,
               result=START_FAILED, success=False, json=json_name)
    if run is None:
        return row
    # 요약(trial_summary)과 같은 계산·반올림을 쓴다. 세트는 기록에 적힌 것(energy_set)이
    # 먼저고, 없으면 이 배치가 돌린 세트다. 플래너가 무엇이든 에너지는 그 세트로 매긴다.
    s = trial_summary.summarize(run, planner, 0, energy_set=energy)
    air_time = ""
    try:
        hops = executed_energy.executed(run).hops
        takeoffs = len(hops)
        timed = [h.air_time_s for h in hops if h.air_time_s is not None]
        if timed:
            air_time = round(sum(timed), 2)
    except (executed_energy.EnergyUnavailable, IndexError, KeyError, TypeError, ValueError):
        takeoffs = ""
    row.update(result=run["result"], success=s["success"],
               duration_s=s["total_time_s"], distance_m=s["total_distance_m"],
               takeoffs=takeoffs,
               total_energy_wh=s["total_energy_wh"],
               ground_energy_wh=s["ground_energy_wh"],
               flight_energy_wh=s["flight_energy_wh"],
               planner_time_s=s["planner_time_s"],
               flight_backend=run.get("flight_backend") or "",
               air_time_s=air_time,
               flight_energy_sim_wh=s["flight_energy_sim_wh"])
    return row


def _stats(values: list[float], digits: int) -> tuple[float | str, float | str]:
    """(평균, 표준편차). 값이 없으면 빈칸, 표준편차는 2 건부터."""
    if not values:
        return "", ""
    mean = round(statistics.fmean(values), digits)
    std = round(statistics.stdev(values), digits) if len(values) >= 2 else ""
    return mean, std


def aggregate(rows: list[dict]) -> list[dict]:
    """runs.csv 의 줄들을 월드 x 플래너 x 세트로 모은다."""
    groups: dict[tuple, list[dict]] = {}
    for r in rows:
        groups.setdefault((r["world"], r["planner"], r["energy"]), []).append(r)

    out = []
    for (world, planner, energy), rs in groups.items():
        started = [r for r in rs if r["result"] != START_FAILED]
        ok = [r for r in started if r["success"] is True]
        # 끝내 못 돌린 실행은 시도가 전부 실패, 돌린 실행은 마지막 시도만 성공이다
        failed = sum(int(r["attempts"]) - (0 if r["result"] == START_FAILED else 1) for r in rs)
        t_mean, t_std = _stats([float(r["duration_s"]) for r in ok if r["duration_s"] != ""], 2)
        e_mean, e_std = _stats(
            [float(r["total_energy_wh"]) for r in ok if r["total_energy_wh"] != ""], 3)
        out.append({
            "world": world, "planner": planner, "energy": energy,
            "n": len(rs), "started": len(started), "succeeded": len(ok),
            "success_rate": round(len(ok) / len(started), 3) if started else "",
            "failed_attempts": failed,
            "time_mean_s": t_mean, "time_std_s": t_std,
            "energy_mean_wh": e_mean, "energy_std_wh": e_std,
        })
    return out


def write_csv(path: Path, fields: list[str], rows: list[dict]) -> None:
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def append_csv(path: Path, fields: list[str], row: dict) -> None:
    new = not path.exists()
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        if new:
            w.writeheader()
        w.writerow(row)


def table(fields: list[str], rows: list[dict]) -> str:
    """고정폭 표 (열 이름이 전부 영문이라 폭이 맞는다)."""
    cells = [[str(r.get(f, "")) for f in fields] for r in rows]
    width = [max(len(f), *(len(c[i]) for c in cells)) if cells else len(f)
             for i, f in enumerate(fields)]
    lines = ["  ".join(f.ljust(w) for f, w in zip(fields, width)),
             "  ".join("-" * w for w in width)]
    lines += ["  ".join(c.ljust(w) for c, w in zip(row, width)) for row in cells]
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# ./sync.sh 부르기
# ---------------------------------------------------------------------------
def _kill_group(proc: subprocess.Popen) -> None:
    """sync.sh 와 그 자식(ssh, rsync)을 함께 끝낸다."""
    for sig in (signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(proc.pid, sig)
        except (ProcessLookupError, PermissionError):
            return
        try:
            proc.wait(timeout=5)
            return
        except subprocess.TimeoutExpired:
            continue


def run_attempt(sync: Path, world: str, planner: str, env: dict, timeout: float,
                echo: bool) -> tuple[int | None, str, bool]:
    """./sync.sh run 한 번. (끝 상태, 출력 전체, 시간 초과였나).

    출력은 메모리에 받아 두었다가 끝난 뒤 파일로 쓴다. sync.sh 는 시작할 때 저장소를
    원격으로 rsync 하는데, 시뮬 머신에서 직접 부르면 원격이 곧 이 폴더라 쓰는 중인
    파일이 자기 자신으로 교체될 수 있다.
    """
    proc = subprocess.Popen(
        [str(sync), "run", world, planner], cwd=REPO, env=env,
        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, errors="replace", start_new_session=True)
    lines: list[str] = []

    def pump():
        for line in proc.stdout:
            lines.append(line)
            if echo:
                sys.stdout.write("      | " + line)
                sys.stdout.flush()

    reader = threading.Thread(target=pump, daemon=True)
    reader.start()
    timed_out = False
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        timed_out = True
        _kill_group(proc)
    except BaseException:        # Ctrl+C — 자식을 남기지 않는다
        _kill_group(proc)
        raise
    reader.join(timeout=5)
    return proc.returncode, "".join(lines), timed_out


def stop_sim(sync: Path) -> bool:
    """./sync.sh stop. 실패해도 예외를 내지 않는다 (마무리에서 부른다)."""
    try:
        r = subprocess.run([str(sync), "stop"], cwd=REPO, stdin=subprocess.DEVNULL,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           text=True, errors="replace", timeout=120)
        return r.returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def keep_sim_logs(logs: Path, stem: str, since: float) -> None:
    """이 시도의 sim.log · mode_manager.log 를 옆에 남긴다.

    둘은 시뮬을 돌린 머신의 저장소 루트에 생기고 다음 시도가 덮어쓴다. 기동 실패의 원인은
    sim.log 에 있으므로 다시 시도하기 전에 챙겨야 한다. 다른 머신(맥북)에서 부르면 여기에는
    그 파일이 없거나 옛것이라 건너뛴다 — 이 시도 중에 바뀐 것만 가져온다.
    """
    for name in ("sim.log", "mode_manager.log"):
        src = REPO / name
        try:
            if src.is_file() and src.stat().st_mtime >= since:
                shutil.copyfile(src, logs / f"{stem}.{name}")
        except OSError:
            pass


# ---------------------------------------------------------------------------
# 배치
# ---------------------------------------------------------------------------
def world_exists(world: str) -> bool:
    wd = REPO / "src" / "drobot_description" / "worlds"
    return (wd / f"{world}.sdf").is_file() or any(wd.glob(f"*/{world}.sdf"))


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="월드 x 플래너 x 에너지 세트 x 반복을 ./sync.sh run 으로 돌리고 모은다. "
                    "자세한 설명은 이 파일 머리말.")
    ap.add_argument("--worlds", nargs="+", required=True, metavar="W")
    ap.add_argument("--planners", nargs="+", default=["proposed"], metavar="P",
                    choices=trial_summary.PLANNERS,
                    help="플래너(방식)들 — ./sync.sh run 의 둘째 인자 (기본 proposed). "
                         + " | ".join(trial_summary.PLANNERS))
    ap.add_argument("--energy", nargs="+", default=["estimated_v1"], metavar="S")
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--retries", type=int, default=2,
                    help="기동 실패 때 더 시도할 횟수 (기본 2)")
    ap.add_argument("--launch-args",
                    default=os.environ.get("DROBOT_LAUNCH_ARGS", DEFAULT_LAUNCH_ARGS),
                    help=f'DROBOT_LAUNCH_ARGS (기본 "{DEFAULT_LAUNCH_ARGS}")')
    ap.add_argument("--flight-backend", choices=FLIGHT_BACKENDS,
                    default=os.environ.get("DROBOT_FLIGHT_BACKEND") or None,
                    help="비행 구간 수행 방식 = DROBOT_FLIGHT_BACKEND. sim (운동학 재생, 기본) | "
                         "gz_multicopter (물리 비행 — 가상 로터로 실제로 난다)")
    ap.add_argument("--run-timeout", type=float, default=None, metavar="SEC",
                    help="record_run 기록 시간 = DROBOT_RUN_TIMEOUT")
    ap.add_argument("--summary", default="none", metavar="none|team|PATH",
                    help="요약 한 줄을 남길 곳 (기본 none — 팀 기록에 섞지 않는다)")
    ap.add_argument("--out", default=None, metavar="DIR")
    ap.add_argument("--resume", action="store_true",
                    help="--out 에 이미 있는 runs.csv 를 이어서 돌린다 — 끝난 (반복, 월드, 플래너, 세트)는 "
                         "건너뛴다. 몇 시간짜리 배치가 중간에 끊겼을 때 쓴다")
    ap.add_argument("--attempt-timeout", type=float, default=None, metavar="SEC")
    ap.add_argument("--render3d", nargs="+", default=["proposed"], metavar="방식",
                    help="배치가 끝나면 3D 재생 그림을 만든다 — 여기 적은 방식은 영상도 (기본 proposed). "
                         "'all' | 'none' (영상 없이) | 'off' (안 한다)")
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--sync", default=str(REPO / "sync.sh"),
                    help="sync.sh 경로 (시험용)")
    a = ap.parse_args(argv)

    if a.repeats < 1 or a.retries < 0:
        ap.error("--repeats 는 1 이상, --retries 는 0 이상이어야 한다")
    if not Path(a.sync).is_file():
        ap.error(f"{a.sync} 가 없다")
    missing = [w for w in a.worlds if not world_exists(w)]
    if missing:
        ap.error(f"월드 파일이 없다: {', '.join(missing)} "
                 "(src/drobot_description/worlds/<이름>.sdf)")
    known = executed_energy.known_sets()
    unknown = [s for s in a.energy if s not in known]
    if unknown:
        ap.error(f"없는 에너지 세트: {', '.join(unknown)} (있는 것: {', '.join(known)})")
    # sync.sh 가 같은 규칙으로 거른다. 거기서 걸리면 실행마다 기동 실패로 세어지므로 먼저 본다.
    if a.summary not in ("none", "team") and not re.fullmatch(r"[A-Za-z0-9._/-]+", a.summary):
        ap.error("--summary 는 none, team, 또는 영숫자와 . _ - / 로 된 경로여야 한다")
    if a.attempt_timeout is None:
        a.attempt_timeout = (a.run_timeout or RECORD_TIMEOUT_DEFAULT) + ATTEMPT_OVERHEAD_S
    return a


def attempt_env(a: argparse.Namespace, energy: str, json_path: Path) -> dict:
    """./sync.sh run 에 넘길 환경."""
    env = dict(os.environ)
    env["DROBOT_ENERGY"] = energy
    env["DROBOT_LAUNCH_ARGS"] = a.launch_args
    env["DROBOT_RUN_JSON"] = str(json_path)
    if a.summary == "none":
        env["DROBOT_RUN_SUMMARY"] = ""               # 빈 값 = 남기지 않는다
    elif a.summary == "team":
        env.pop("DROBOT_RUN_SUMMARY", None)          # record_run 기본값 data/trial_summary.csv
    else:
        env["DROBOT_RUN_SUMMARY"] = a.summary
    if a.run_timeout is not None:
        env["DROBOT_RUN_TIMEOUT"] = f"{a.run_timeout:g}"
    # 비행 백엔드는 이 배치가 정한다 — 셸에 남아 있던 값이 섞이지 않게 안 줬으면 지운다.
    if a.flight_backend:
        env["DROBOT_FLIGHT_BACKEND"] = a.flight_backend
    else:
        env.pop("DROBOT_FLIGHT_BACKEND", None)
    return env


def run_one(a: argparse.Namespace, out: Path, world: str, planner: str, energy: str,
            repeat: int) -> dict:
    """실행 하나 — 기동에 실패하면 a.retries 번까지 다시 시도한다."""
    sync = Path(a.sync)
    run, json_name, attempt = None, "", 0
    for attempt in range(1, a.retries + 2):
        stem = f"{world}__{planner}__{energy}__r{repeat:02d}_a{attempt}"
        json_path = out / "runs" / f"{stem}.json"
        t0 = time.time()
        rc, text, timed_out = run_attempt(
            sync, world, planner, attempt_env(a, energy, json_path),
            a.attempt_timeout, a.verbose)
        wall = time.time() - t0
        (out / "logs" / f"{stem}.log").write_text(text)
        keep_sim_logs(out / "logs", stem, t0)
        if json_path.is_file():
            json_name = json_path.name
        run, why = read_started_run(rc, json_path, timed_out)
        if run is not None:
            break
        print(f"      시도 {attempt} 기동 실패 ({wall:.0f} s) — {why}  [logs/{stem}.log]",
              flush=True)
        # 반쯤 뜬 시뮬이 남지 않게 한다 (sync.sh 가 중간에 죽으면 끄지 않고 끝난다)
        stop_sim(sync)

    row = run_row(world, planner, energy, repeat, attempt, run, json_name)
    if run is None:
        print(f"      → 시도 {attempt} 번 모두 기동 실패. 이 실행은 건너뛴다", flush=True)
        return row
    recorded = run.get("energy_set")
    if recorded != energy:
        print(f"      ! 기록에 적힌 세트가 '{recorded}' 다 (돌린 세트 '{energy}') — "
              "원격의 sync.sh · record_run 이 옛것인지 확인할 것", flush=True)
    wanted = a.flight_backend or "sim"
    if row["flight_backend"] != wanted:
        print(f"      ! 기록에 적힌 비행 백엔드가 '{row['flight_backend'] or '없음'}' 다 (돌리려던 것 "
              f"'{wanted}') — mode_manager 가 떴는지, DROBOT_MM_ARGS 가 덮어썼는지 확인할 것", flush=True)
    wh = row["total_energy_wh"]
    print(f"      → {row['result']} · {row['duration_s']} s · {row['distance_m']} m · "
          f"이륙 {row['takeoffs']} · {'에너지 모름' if wh == '' else f'{wh} Wh'}"
          f"  (시도 {attempt} 번, 벽시계 {wall:.0f} s)", flush=True)
    return row


def git_state() -> dict:
    """어느 코드로 돌렸나 — 커밋과, 커밋 안 된 수정이 있는 추적 파일 수.

    결과를 낸 코드를 나중에 되짚을 수 있게 batch.json 에 남긴다. git 을 못 쓰면 None 으로 둔다.
    """
    def git(*args):
        try:
            r = subprocess.run(["git", "-C", str(REPO), *args], capture_output=True, text=True,
                               timeout=20)
        except (OSError, subprocess.SubprocessError):
            return None
        return r.stdout.strip() if r.returncode == 0 else None

    commit = git("rev-parse", "HEAD")
    dirty = git("status", "--porcelain", "--untracked-files=no", "--ignore-submodules")
    return {"git_commit": commit,
            "git_modified_tracked_files": None if dirty is None else len(dirty.splitlines())}


def read_runs_csv(path: Path) -> list[dict]:
    """이어 돌릴 때 — 이미 끝난 실행들. success 는 집계가 bool 로 읽으므로 되돌린다."""
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["success"] = {"True": True, "False": False}.get(r["success"], r["success"])
    return rows


def _terminate(signum, frame):
    """kill(SIGTERM)도 Ctrl+C 처럼 — 여기까지 집계하고 시뮬을 끈 뒤 끝낸다."""
    raise KeyboardInterrupt


VIZ_PYTHON = Path(os.environ.get("DROBOT_VIZ_PYTHON", str(Path.home() / ".venvs/drobot-viz/bin/python")))


def render_3d(out: Path, videos: list[str]) -> None:
    """배치의 실행들을 3D 로 그린다 (render_batch_3d.py). 환경이 없거나 실패해도 배치의 결과는 그대로다."""
    if "off" in videos:
        return
    if not VIZ_PYTHON.is_file():
        print(f"3D 그림은 건너뛴다 — 그리는 환경이 없다 ({VIZ_PYTHON}). 만드는 법: benchmark/four_planner_lab/render_run_3d.py 머리말")
        return
    print(f"\n3D 재생 그림을 만든다 -> {out / 'render3d'}", flush=True)
    try:
        done = subprocess.run([str(VIZ_PYTHON), str(REPO / "benchmark/four_planner_lab/render_batch_3d.py"), str(out),
                               "--videos", *videos], cwd=REPO, timeout=3 * 3600)
        if done.returncode != 0:
            print(f"! 3D 그림 일부를 만들지 못했다 (exit {done.returncode}) — 배치의 결과와는 무관하다", file=sys.stderr)
    except (OSError, subprocess.TimeoutExpired) as e:
        print(f"! 3D 그림을 만들지 못했다: {e}", file=sys.stderr)


def main(argv=None) -> int:
    a = parse_args(argv)
    started_at = datetime.now()
    out = (Path(a.out) if a.out
           else REPO / "benchmark" / "results" / "batch" / started_at.strftime("%Y%m%d_%H%M%S"))
    out = out.resolve()
    rows: list[dict] = []
    if (out / "runs.csv").exists():
        if not a.resume:
            print(f"오류: {out} 에 이미 runs.csv 가 있다 — 다른 폴더를 주거나 --resume 으로 이어 돌릴 것",
                  file=sys.stderr)
            return 2
        rows = read_runs_csv(out / "runs.csv")
    (out / "runs").mkdir(parents=True, exist_ok=True)
    (out / "logs").mkdir(exist_ok=True)

    todo = [(r, w, p, e) for r in range(1, a.repeats + 1)
            for w in a.worlds for p in a.planners for e in a.energy]
    done = {(int(r["repeat"]), r["world"], r["planner"], r["energy"]) for r in rows}
    n_all = len(todo)
    todo = [t for t in todo if t not in done]
    plan = {
        "started": started_at.isoformat(timespec="seconds"), "finished": None,
        "worlds": a.worlds, "planners": a.planners, "energy": a.energy,
        "repeats": a.repeats, "retries": a.retries,
        "launch_args": a.launch_args, "flight_backend": a.flight_backend or "sim",
        "summary": a.summary,
        "run_timeout_s": a.run_timeout, "attempt_timeout_s": a.attempt_timeout,
        "runs_planned": n_all, "resumed_with_done": len(rows), **git_state(),
    }
    # 시작할 때 한 번 써 둔다 — 중간에 죽어도 runs.csv 가 어떤 배치의 것인지 남는다.
    (out / "batch.json").write_text(json.dumps(plan, ensure_ascii=False, indent=2) + "\n")
    print(f"배치: 월드 {len(a.worlds)} x 플래너 {len(a.planners)} x 세트 {len(a.energy)} x "
          f"반복 {a.repeats} = {n_all} 실행 · 다시 시도 {a.retries} 번까지"
          + (f" · 이어 돌리기: {len(rows)} 실행은 이미 끝남, {len(todo)} 실행 남음" if rows else ""))
    commit = plan["git_commit"]
    print(f"  코드: {commit[:7] if commit else '알 수 없음'}"
          + (f" + 커밋 안 된 수정 {plan['git_modified_tracked_files']} 파일"
             if plan["git_modified_tracked_files"] else ""))
    where = {"none": "남기지 않는다", "team": "data/trial_summary.csv (팀 기록)"}
    print(f"  launch 인자: {a.launch_args or '(없음)'}")
    print(f"  비행 백엔드: {a.flight_backend or 'sim'}"
          + (" (물리 비행 — 가상 로터)" if a.flight_backend == "gz_multicopter" else " (운동학 재생)"))
    print(f"  요약 한 줄: {where.get(a.summary, a.summary)}")
    print(f"  출력: {out}", flush=True)

    interrupted = False
    old_term = signal.signal(signal.SIGTERM, _terminate)
    try:
        for i, (repeat, world, planner, energy) in enumerate(todo, 1):
            print(f"[{i}/{len(todo)}] {world} · {planner} · {energy} · 반복 {repeat}", flush=True)
            row = run_one(a, out, world, planner, energy, repeat)
            rows.append(row)
            append_csv(out / "runs.csv", RUN_FIELDS, row)
    except KeyboardInterrupt:
        interrupted = True
        print("\n중단됨 — 여기까지의 결과로 집계한다", flush=True)
    finally:
        signal.signal(signal.SIGTERM, old_term)
        stopped = stop_sim(Path(a.sync))

    agg = aggregate(rows)
    write_csv(out / "aggregate.csv", AGG_FIELDS, agg)
    failed_attempts = sum(g["failed_attempts"] for g in agg)
    retried = sum(1 for r in rows if int(r["attempts"]) > 1)
    not_started = sum(1 for r in rows if r["result"] == START_FAILED)
    (out / "batch.json").write_text(json.dumps({
        **plan,
        "finished": datetime.now().isoformat(timespec="seconds"),
        "runs_done": len(rows),
        "failed_attempts": failed_attempts, "runs_retried": retried,
        "runs_not_started": not_started, "interrupted": interrupted,
    }, ensure_ascii=False, indent=2) + "\n")

    shown = [f for f in RUN_FIELDS if f != "json"]
    print("\n실행별 (runs.csv) — 에너지는 모델 값, 측정 아님")
    print(table(shown, rows))
    print("\n집계 (aggregate.csv) — 시간·에너지는 성공한 실행만")
    print(table(AGG_FIELDS, agg))
    print(f"\n기동 실패한 시도 {failed_attempts} 회 · 다시 시도한 실행 {retried} 건 · "
          f"끝내 못 돌린 실행 {not_started} 건 (전체 {len(rows)}/{n_all} 실행)")
    if not stopped:
        print("! ./sync.sh stop 이 실패했다 — 시뮬이 남아 있는지 확인할 것", file=sys.stderr)
    print(f"출력: {out}")
    if interrupted:
        print("이어 돌리려면 같은 인자에 --resume 을 붙인다")
    elif stopped:                                    # 시뮬이 꺼진 것을 확인한 뒤에만 그린다 (GPU 를 같이 쓰지 않게)
        render_3d(out, a.render3d)
    return 1 if (not_started or interrupted) else 0


if __name__ == "__main__":
    sys.exit(main())
