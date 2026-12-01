#!/usr/bin/env python3
"""본실험(반복 실행) 집계 — 배치 폴더를 읽어 결과 보고서(documents/reports/본실험 결과.md)의 표를 찍는다.

    python3 benchmark/four_planner_lab/main_experiment_tables.py [배치 폴더]
    (기본 benchmark/results/batch/main_20261130 — tools/run_batch.py 의 출력)

찍는 것
    1  조건별 성공 수 · 기록 시간 · 에너지 · 거리 · 비행 횟수            runs.csv
    2  제안 방식 대 나머지 — 에너지 절감률과 시간 차                      runs.csv
    3  계획 시간과 실행 시간, 비행 한 번에 걸린 시간, 목표 앞에서 기어간 시간  logs/*.sim.log, runs/*.json
    4  어긋난 실행 — 다시 시도, 계획 종류가 바뀐 실행, 경로를 못 찾은 실행,
       컨트롤러가 궤적을 못 찾은 실행                                      logs/*.sim.log
    5  같은 궤적을 다른 전력 추정값으로 다시 매긴 에너지                  runs/*.json
    6  물리 비행(backend gz_multicopter)으로 돈 배치만 — 비행마다의 계획 시간과 실제 비행 시간,
       착지 오차, 경로에서 벗어난 양, 시뮬 로터로 잰 에너지,
       넘을 수 없는 장애물까지의 거리와 순항 중 요가 돌아간 양 (접촉 확인)   logs/*.mode_manager.log, runs/*.json
    7  같은 배치만 — 전력 x 실제로 쓴 시간으로 매긴 에너지 (거리로 매긴 값과 나란히)

에너지는 측정이 아니라 모델 값이다 (src/drobot_experiments/drobot_experiments/executed_energy.py).
6 의 '시뮬 로터 에너지' 는 시뮬 기체(2.7 kg, x500 급 모터 상수)의 가상 로터 회전 속도로 잰 값이라 v1 추정값과
기준이 다르다. 비행 에너지가 시간에 비례하는지 보는 데만 쓰고 모델 값과 더하거나 바꿔 쓰지 않는다.
7 은 v1 의 전력 추정값(주행 33 W · 서 있을 때 전자장비 25 W · 비행 1025 W)에 실행에서 잰 시간을 곱한 것이다.
플래너가 쓰는 계수는 같은 전력에 정해 둔 속도·시간(0.3 m/s · 0.5 m/s · 이륙 5 s · 착륙 4 s)을 곱한 것이라,
실행이 그 시간과 다르게 걸린 만큼 두 값이 갈린다.
기록 시간에는 목표를 보내기 전 대기 5 s 가 들어 있다 (record_run).
5 는 실행한 궤적을 그대로 두고 계수만 바꾼다. 다시 계획한 것이 아니다 — 가중치는 v1 추정값에 맞춘 것이라
다른 추정값에서는 플래너가 다른 경로를 고를 수 있다.
"""
from __future__ import annotations

import collections
import csv
import json
import math
import re
import statistics as st
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'src/drobot_experiments/drobot_experiments'))
import executed_energy as ee  # noqa: E402

from scenario_defs import SCENARIOS, wall_boxes  # noqa: E402

MAIN_BATCH = REPO / 'benchmark/results/batch/main_20261130'
PLAN = re.compile(
    r'\[(\d+\.\d+)\] \[planner_server\]: 경로 생성: C=([\d.]+) \(E=([\d.]+)Wh T=([\d.]+)s 전환=(\d+)')
FAIL = re.compile(r'\[planner_server\]: .*경로를 찾지 못했다 \(([^,)]*)')
CTRL = re.compile(r'\[controller_server\]: Could not find a legal trajectory')
# 물리 비행 — mode_manager 가 비행마다 찍는 두 줄 (backends.py GzMulticopterBackend)
FLY_START = re.compile(r'\[gz_multicopter\] \(([-\d.]+), ([-\d.]+)\) -> \(([-\d.]+), ([-\d.]+)\) · 고도 ([\d.]+) m '
                       r'.*경유점 (\d+) · 계획 ([\d.]+) s')
FLY_LAND = re.compile(r'\[gz_multicopter\] 착지 \(([-\d.]+), ([-\d.]+)\) · 착륙점과 ([\d.]+) m · 순항 최대 오차 ([\d.]+) m '
                      r'\(옆 ([\d.]+) m @ t=([\d.]+) s, 뒤처짐 ([-\d.]+) m\) · ([\d.]+) s')
FLY_ABORT = re.compile(r'\[gz_multicopter\] (중단하고 그 자리에 내렸다|.*제자리 하강)|비행 실패|비행 중 예외')
ROTOR_ON_W = 20.0            # 시뮬 로터 전력이 이보다 크면 로터가 도는 중으로 본다 (호버 약 480 W)
# 접촉 확인 — 순항 중(수평으로 이 속도보다 빠를 때) 요는 이륙 방향 그대로여야 한다. 벽에 닿으면 몸체가 돈다
# (2026-11-30 scn_tall · drone_only: 172°). 착륙점 위에서 착륙 방향으로 돌리는 동안은 거의 서 있어 빠진다.
CRUISE_SPEED, YAW_CONTACT_DEG = 0.2, 10.0
BODY_RADIUS_M = 0.30         # 몸체 외접 반경 — 중심이 넘을 수 없는 장애물에 이보다 가까우면 닿는다
GOAL_WAIT_S = 5.0            # record_run 이 목표를 보내기 전에 기다리는 시간 — 기록 시간에 들어 있다
# v1 추정 전력 (energy_params_estimated_v1.yaml 머리말): 주행 전체 · 전자장비만 · 비행 전체
P_DRIVE_W, P_IDLE_W, P_FLY_W = 33.0, 25.0, 1025.0
# 목표 앞에서 '기어간다' 고 보는 기준: 목표에서 이 거리 안, 이 속도 아래 (0.5 s 창의 평균)
CREEP_RANGE_M, CREEP_SPEED = 1.2, 0.10
# (이름, 주행 W, 비행 W) — 첫 줄이 v1. 나머지는 튜닝 결과 보고서 2 절의 민감도 표와 같은 조합이다.
POWER_SETS = (('33/1025 (v1)', 33.0, 1025.0), ('28/805', 28.0, 805.0), ('45/1025', 45.0, 1025.0),
              ('28/1025', 28.0, 1025.0), ('33/1650', 33.0, 1650.0))


def coefficients(name: str, p_ground: float, p_air: float) -> ee.Coefficients:
    """energy_params_estimated_v1.yaml 과 같은 식으로 전력에서 계수를 만든다.

    지상 0.3 m/s · 비행 0.5 m/s · 이륙 5 s · 착륙 4 s. 고도 항 0.0354 Wh/m 는 기체 무게에서 나와 전력과 무관하다.
    낮은 턱의 값(step_over)은 v1 세트의 표에서 '주행 전력 x 추가 시간' 몫만 이 주행 전력으로 바꾼다.
    """
    step = ee.load_coefficients('estimated_v1').step_over
    return ee.Coefficients(set_name=re.sub(r'\W+', '_', name), ground_wh_per_m=p_ground / 0.3 / 3600.0,
                           air_wh_per_m=p_air / 0.5 / 3600.0, takeoff_wh=p_air * 5.0 / 3600.0,
                           landing_wh=p_air * 4.0 / 3600.0, wh_per_altitude_m=0.0354,
                           step_over=None if step is None else step.with_drive_power(P_DRIVE_W, p_ground))


def creep_time(odom, goal) -> float:
    """목표 CREEP_RANGE_M 안에 들어온 뒤 CREEP_SPEED 아래로 움직인 시간 (s)."""
    pts = [(t, x, y) for t, x, y, *_ in odom]
    k0 = next((k for k, (_, x, y) in enumerate(pts)
               if ((x - goal[0]) ** 2 + (y - goal[1]) ** 2) ** 0.5 < CREEP_RANGE_M), None)
    if k0 is None:
        return 0.0
    pts, slow, a = pts[k0:], 0.0, 0
    for b in range(1, len(pts)):
        dt = pts[b][0] - pts[a][0]
        if dt >= 0.5:
            dist = ((pts[b][1] - pts[a][1]) ** 2 + (pts[b][2] - pts[a][2]) ** 2) ** 0.5
            if dist / dt < CREEP_SPEED:
                slow += dt
            a = b
    return slow


def flight_contact(run: dict) -> tuple[float | None, float | None]:
    """물리 비행 기록에서 (넘을 수 없는 장애물까지의 최소 수평 거리 m, 순항 중 요가 돌아간 최댓값 °).

    넘을 수 없는 장애물 = 맵 정의(scenario_defs)의 벽·상자 가운데 가장 높이 뜬 높이 - 0.2 m 보다 높은 것.
    높이 기록이 없거나 뜬 적이 없으면 (None, None).
    """
    od = run.get('odom') or []
    if not od or len(od[0]) < 5 or run.get('world') not in SCENARIOS:
        return None, None
    air = [k for k, o in enumerate(od) if o[4] > ee.AIRBORNE_Z_M]
    if not air:
        return None, None
    s = SCENARIOS[run['world']]
    top = max(od[k][4] for k in air)
    tall = [b for b in wall_boxes(s['size']) + list(s['boxes']) if b[4] > top - 0.2]
    dmin = min((math.hypot(max(b[0] - od[k][1], 0.0, od[k][1] - b[1]), max(b[2] - od[k][2], 0.0, od[k][2] - b[3]))
                for k in air for b in tall), default=None)
    yaw_dev, yaw0, k_prev = 0.0, None, None
    for k in air:
        if k_prev is None or k != k_prev + 1:                 # 새 비행의 첫 표본 — 그 비행의 이륙 방향
            yaw0 = od[k][3]
        k_prev = k
        j = min(k + 10, len(od) - 1)
        dt = od[j][0] - od[k][0]
        if dt <= 0 or od[j][4] <= ee.AIRBORNE_Z_M:
            continue
        if math.dist(od[k][1:3], od[j][1:3]) / dt > CRUISE_SPEED:
            d = abs(math.atan2(math.sin(od[k][3] - yaw0), math.cos(od[k][3] - yaw0)))
            yaw_dev = max(yaw_dev, math.degrees(d))
    return dmin, yaw_dev


def load(batch: Path) -> tuple[list[dict], list[str], list[str]]:
    """실행마다 한 줄 — runs.csv 에 로그와 JSON 에서 읽은 것을 붙인다."""
    meta = json.loads((batch / 'batch.json').read_text())
    runs = []
    for r in csv.DictReader(open(batch / 'runs.csv', newline='')):
        w, m, rep, att = r['world'], r['planner'], int(r['repeat']), int(r['attempts'])
        x = dict(world=w, planner=m, rep=rep, attempts=att, result=r['result'], ok=r['result'] == 'succeeded',
                 dur=float(r['duration_s'] or 0), e=float(r['total_energy_wh'] or 0),
                 dist=float(r['distance_m'] or 0), takeoffs=int(r['takeoffs'] or 0),
                 plans=[], fails=collections.Counter(), hops=[], first_move=None, cmd_v=None, reprice={},
                 ctrl_fails=0, creep=None,
                 backend=r.get('flight_backend') or '',
                 air=float(r['air_time_s']) if r.get('air_time_s') else None,
                 sim_wh=float(r['flight_energy_sim_wh']) if r.get('flight_energy_sim_wh') else None,
                 flights=[], fly_aborts=0, rotor_s=None, e_time=None, e_model_flight=float(r['flight_energy_wh'] or 0),
                 wall_min=None, yaw_dev=None)
        mlog = batch / 'logs' / f"{w}__{m}__{r['energy']}__r{rep:02d}_a{att}.mode_manager.log"
        if mlog.exists():
            cur = None
            for ln in open(mlog, errors='replace'):
                g = FLY_START.search(ln)
                if g:
                    cur = dict(alt=float(g.group(5)), plan_t=float(g.group(7)))
                    continue
                g = FLY_LAND.search(ln)
                if g and cur is not None:
                    cur.update(land_err=float(g.group(3)), cross=float(g.group(5)), along=float(g.group(7)),
                               t=float(g.group(8)))
                    x['flights'].append(cur)
                    cur = None
                elif FLY_ABORT.search(ln):
                    x['fly_aborts'] += 1
        log = batch / 'logs' / f"{w}__{m}__{r['energy']}__r{rep:02d}_a{att}.sim.log"
        if log.exists():
            for ln in open(log, errors='replace'):
                mm = PLAN.search(ln)
                if mm:
                    x['plans'].append(tuple(float(v) for v in mm.groups()))   # 시각, C, E, T, 전환 수
                    continue
                mf = FAIL.search(ln)
                if mf:
                    x['fails'][mf.group(1).strip()] += 1
                elif CTRL.search(ln):
                    x['ctrl_fails'] += 1
        js = batch / 'runs' / r['json'].strip()
        if x['ok'] and js.exists():
            d = json.loads(js.read_text())
            t_stop = None
            for t, state in d.get('mode_timeline') or []:
                if state in ('STOPPING', 'TAKING_OFF') and t_stop is None:
                    t_stop = t                                                 # 이미 서 있으면 STOPPING 이 없다
                elif state == 'GROUND' and t_stop is not None:
                    x['hops'].append(t - t_stop)                               # 정지 ~ 착지 (변신 포함)
                    t_stop = None
            if t_stop is not None:                                             # 착지와 함께 기록이 끝났다 (드론 only)
                x['hops'].append(x['dur'] - t_stop)
            cv = d.get('cmd_vel') or []
            x['first_move'] = next((c[0] for c in cv if abs(c[1]) > 1e-3 or abs(c[2]) > 1e-3), None)
            fwd = [c[1] for c in cv if c[1] > 0.05]
            x['cmd_v'] = st.mean(fwd) if fwd else None
            if d.get('odom') and d.get('goal'):
                x['creep'] = creep_time(d['odom'], d['goal'])
            hm = ee.load_heightmap(d.get('world'))                           # 턱 에너지를 매길 높이맵 (없으면 세지 않는다)
            for name, pg, pa in POWER_SETS:
                x['reprice'][name] = ee.energy(d, coefficients(name, pg, pa), hm).total_wh
            x['wall_min'], x['yaw_dev'] = flight_contact(d)
            ap = d.get('air_power') or []
            if ap:
                # 로터가 돈 시간 — 전력 시계열에서. 그 밖의 비행 구간(변신)은 서 있는 시간으로 친다.
                x['rotor_s'] = sum(b[0] - a[0] for a, b in zip(ap, ap[1:])
                                   if a[1] > ROTOR_ON_W and b[1] > ROTOR_ON_W)
                window = sum(x['hops'])
                ground = max(0.0, x['dur'] - GOAL_WAIT_S - window)
                x['e_time'] = (P_DRIVE_W * ground + P_IDLE_W * max(0.0, window - x['rotor_s'])
                               + P_FLY_W * x['rotor_s']) / 3600.0
        runs.append(x)
    return runs, meta['worlds'], meta['planners']


def ms(v, nd=1) -> str:
    if not v:
        return '-'
    return f'{st.mean(v):.{nd}f} ± {st.stdev(v) if len(v) > 1 else 0.0:.{nd}f}'


def main() -> None:
    batch = Path(sys.argv[1]) if len(sys.argv) > 1 else MAIN_BATCH
    runs, worlds, planners = load(batch)
    meta = json.loads((batch / 'batch.json').read_text())
    cell = collections.defaultdict(list)
    for x in runs:
        cell[(x['world'], x['planner'])].append(x)
    oks = {k: [x for x in v if x['ok']] for k, v in cell.items()}

    print(f"{batch}")
    print(f"  {meta.get('started')} ~ {meta.get('finished')} · 코드 {str(meta.get('git_commit'))[:7]}"
          f" (고친 파일 {meta.get('git_modified_tracked_files')}) · launch 인자 {meta.get('launch_args')}")
    print(f"  실행 {len(runs)} · 결과 {dict(collections.Counter(x['result'] for x in runs))}"
          f" · 다시 시도한 실행 {sum(1 for x in runs if x['attempts'] > 1)}")

    print('\n[1] 조건별 — 성공 / 기록 시간 s / 에너지 Wh / 거리 m / 비행 횟수 분포')
    for w in worlds:
        for m in planners:
            a, o = cell[(w, m)], oks[(w, m)]
            tk = dict(sorted(collections.Counter(x['takeoffs'] for x in o).items()))
            print(f"  {w:15s} {m:16s} {len(o):2d}/{len(a):<2d}  {ms([x['dur'] for x in o]):>13s}  "
                  f"{ms([x['e'] for x in o], 3):>15s}  {ms([x['dist'] for x in o], 2):>13s}  {tk if o else ''}")
        print()

    if 'proposed' in planners:
        print('[2] 제안 방식 대 나머지 — 에너지 절감률 % (1 - 제안/상대) · 시간 차 s (제안 - 상대), 성공 실행 평균')
        for w in worlds:
            p = oks[(w, 'proposed')]
            if not p:
                continue
            parts = []
            for m in planners:
                if m == 'proposed':
                    continue
                o = oks[(w, m)]
                if not o:
                    parts.append(f"{m}: 상대 성공 0/{len(cell[(w, m)])}")
                    continue
                sav = (1 - st.mean(x['e'] for x in p) / st.mean(x['e'] for x in o)) * 100
                dt = st.mean(x['dur'] for x in p) - st.mean(x['dur'] for x in o)
                parts.append(f'{m}: {sav:+.1f} % {dt:+.1f} s')
            print(f"  {w:15s} " + ' | '.join(parts))
        print()

    print('[3] 계획과 실행 — 첫 계획의 T · 실행한 계획의 T (비행했으면 비행이 든 첫 계획) · 기록 시간 · '
          '비행 한 번 (정지~착지) · 첫 움직임 · 전진 명령 평균 · '
          f'목표 앞 {CREEP_RANGE_M:g} m 에서 {CREEP_SPEED:g} m/s 아래로 기어간 시간 (평균, 최대)')
    for w in worlds:
        for m in planners:
            o = [x for x in oks[(w, m)] if x['plans']]
            if not o:
                continue
            used = []
            for x in o:
                fly = [p for p in x['plans'] if p[4] > 0]
                used.append(fly[0] if x['takeoffs'] and fly else x['plans'][0])
            hops = [h for x in o for h in x['hops']]
            fm = [x['first_move'] for x in o if x['first_move'] is not None]
            cv = [x['cmd_v'] for x in o if x['cmd_v'] is not None]
            cr = [x['creep'] for x in o if x['creep'] is not None and not m.startswith('drone')]
            print(f"  {w:15s} {m:16s} 첫 계획 {st.mean(x['plans'][0][3] for x in o):6.1f} s  "
                  f"실행한 계획 {st.mean(p[3] for p in used):6.1f} s  기록 {st.mean(x['dur'] for x in o):6.1f} s  "
                  f"비행 {(f'{st.mean(hops):.1f} s x {len(hops) / len(o):.1f}' if hops else '-'):>13s}  "
                  f"첫 움직임 {(f'{st.mean(fm):.1f} s' if fm else '-'):>6s}  "
                  f"전진 {(f'{st.mean(cv):.2f} m/s' if cv else '-'):>8s}  "
                  f"기어감 {(f'{st.mean(cr):.1f} s (최대 {max(cr):.1f})' if cr else '-')}")
        print()

    print('[4] 어긋난 실행')
    for x in runs:
        if x['attempts'] > 1:
            print(f"  다시 시도   {x['world']} {x['planner']} r{x['rep']:02d} — {x['attempts']} 번째에 {x['result']}")
    for w in worlds:
        for m in planners:
            a = [x for x in cell[(w, m)] if x['plans']]
            if not a:
                continue
            mode = collections.Counter(x['takeoffs'] for x in oks[(w, m)]).most_common(1)
            for x in a:
                if x['ok'] and mode and x['takeoffs'] != mode[0][0]:
                    print(f"  비행 횟수   {w} {m} r{x['rep']:02d} — 이륙 {x['takeoffs']} 회 (같은 조건의 다른 실행은 "
                          f"{mode[0][0]} 회), {x['dur']:.1f} s, {x['e']:.3f} Wh")
            g = [x for x in a if x['takeoffs'] == 0 and any(p[4] > 0 for p in x['plans'])]
            if g:
                print(f"  가짜 비행   {w} {m} — 지상으로만 간 실행 {len([x for x in a if x['takeoffs'] == 0])} 개 중 "
                      f"{len(g)} 개에 비행 계획이 잠깐 끼었다 ["
                      + ', '.join(f"r{x['rep']:02d}:{sum(1 for p in x['plans'] if p[4] > 0)}/{len(x['plans'])}"
                                  for x in g) + ']')
            f = [x for x in a if x['takeoffs'] >= 1 and x['plans'][0][4] == 0]
            if f:
                late = [next(p[0] for p in x['plans'] if p[4] > 0) - x['plans'][0][0] for x in f]
                print(f"  늦은 비행   {w} {m} — 비행한 실행 {len([x for x in a if x['takeoffs'] >= 1])} 개 중 {len(f)} 개의 "
                      f"첫 계획이 지상 계획이었다 (비행 계획은 평균 {st.mean(late):.1f} s 뒤)")
            cf = [x for x in a if x['ctrl_fails']]
            if cf:
                print(f"  궤적 없음   {w} {m} — {len(cf)}/{len(a)} 실행에서 컨트롤러가 유효한 궤적을 찾지 못했다 ["
                      + ', '.join(f"r{x['rep']:02d}:{x['ctrl_fails']}" for x in cf) + ']')
            nf = [x for x in a if x['fails']]
            if nf:
                tot = collections.Counter()
                for x in nf:
                    tot.update(x['fails'])
                print(f"  경로 없음   {w} {m} — {len(nf)}/{len(a)} 실행, {dict(tot)} ["
                      + ', '.join(f"r{x['rep']:02d}:{sum(x['fails'].values())}{'' if x['ok'] else '→' + x['result']}"
                                  for x in nf) + ']')
    print()

    print('[5] 같은 궤적을 다른 전력 추정값으로 — 평균 에너지 Wh (주행 W / 비행 W)')
    names = [n for n, _, _ in POWER_SETS]
    diff = [abs(x['reprice'][names[0]] - x['e']) for x in runs if x['reprice']]
    if diff:
        print(f"  확인: {names[0]} 로 다시 매긴 값과 runs.csv 의 차이 최대 {max(diff):.4f} Wh ({len(diff)} 실행)")
    print(f"  {'':32s}" + ''.join(f'{n:>14s}' for n in names))
    mean_e = {}
    for w in worlds:
        for m in planners:
            o = [x for x in oks[(w, m)] if x['reprice']]
            if not o:
                print(f"  {w:15s} {m:16s}" + ''.join(f"{'-':>14s}" for _ in names))
                continue
            mean_e[(w, m)] = {n: st.mean(x['reprice'][n] for x in o) for n in names}
            print(f"  {w:15s} {m:16s}" + ''.join(f'{mean_e[(w, m)][n]:14.3f}' for n in names))
    if 'proposed' in planners:
        for other in planners:
            if other == 'proposed':
                continue
            print(f'  제안 방식의 절감률 % — 대 {other}')
            for w in worlds:
                if (w, 'proposed') in mean_e and (w, other) in mean_e:
                    print(f"  {w:15s} {'':16s}" + ''.join(
                        f"{(1 - mean_e[(w, 'proposed')][n] / mean_e[(w, other)][n]) * 100:+14.1f}" for n in names))

    physical(runs, worlds, planners, cell, oks)


def physical(runs, worlds, planners, cell, oks) -> None:
    """물리 비행으로 돈 배치의 표 (6 · 7). 운동학 재생 배치에서는 아무것도 찍지 않는다."""
    if not any(x['backend'] == 'gz_multicopter' for x in runs):
        return
    print()
    print('[6] 물리 비행 — 비행마다: 계획 시간 → 실제 비행 시간 (모터 켜기~착지 확인) · 착지 오차 · 경로 옆으로 벗어난 양 · '
          '뒤처진 양 / 실행마다: 뜬 시간 · 시뮬 로터 에너지 · 로터 평균 전력')
    allf = []
    for w in worlds:
        for m in planners:
            a = cell[(w, m)]
            fl = [f for x in a for f in x['flights']]
            if not fl and not any(x['fly_aborts'] for x in a):
                continue
            allf += fl
            o = [x for x in oks[(w, m)] if x['sim_wh'] is not None]
            pw = [x['sim_wh'] * 3600.0 / x['rotor_s'] for x in o if x['rotor_s']]
            ab = sum(x['fly_aborts'] for x in a)
            print(f"  {w:15s} {m:16s} 비행 {len(fl):3d} 회  계획 {st.mean(f['plan_t'] for f in fl):5.1f} → "
                  f"{st.mean(f['t'] for f in fl):5.1f} s  착지 오차 {st.mean(f['land_err'] for f in fl):.3f} "
                  f"(최대 {max(f['land_err'] for f in fl):.2f}) m  옆 최대 {max(f['cross'] for f in fl):.2f} m  "
                  f"뒤 최대 {max(f['along'] for f in fl):.2f} m | 뜬 시간 {ms([x['air'] for x in o if x['air']])} s  "
                  f"로터 {ms([x['sim_wh'] for x in o], 3)} Wh  {ms(pw, 0)} W"
                  + (f"  ! 중단·실패 줄 {ab}" if ab else ''))
    print(f'  접촉 확인 — 넘을 수 없는 장애물(벽 포함)까지 몸체 중심의 최소 수평 거리 · 순항 중 요가 돌아간 최댓값. '
          f'{BODY_RADIUS_M:g} m 보다 가깝거나 {YAW_CONTACT_DEG:g}° 넘게 돌면 닿은 것으로 본다')
    for w in worlds:
        for m in planners:
            o = [x for x in oks[(w, m)] if x['wall_min'] is not None]
            if not o:
                continue
            hit = [x for x in o if x['wall_min'] < BODY_RADIUS_M or x['yaw_dev'] > YAW_CONTACT_DEG]
            print(f"  {w:15s} {m:16s} 최소 거리 {min(x['wall_min'] for x in o):.2f} m (평균 {st.mean(x['wall_min'] for x in o):.2f})  "
                  f"요 최대 {max(x['yaw_dev'] for x in o):5.1f}°  닿은 실행 {len(hit)}/{len(o)}"
                  + (' [' + ', '.join(f"r{x['rep']:02d}" for x in hit) + ']' if hit else ''))
    if allf:
        extra = [f['t'] - f['plan_t'] for f in allf]
        print(f"  전체 비행 {len(allf)} 회 — 착지 오차 평균 {st.mean(f['land_err'] for f in allf):.3f} m, 최대 "
              f"{max(f['land_err'] for f in allf):.2f} m · 옆 최대 {max(f['cross'] for f in allf):.2f} m · "
              f"계획보다 {st.mean(extra):.1f} s 더 (최소 {min(extra):.1f}, 최대 {max(extra):.1f})")

    print()
    print(f'[7] 전력 x 실제 시간으로 매긴 에너지 Wh — 주행 {P_DRIVE_W:g} W · 서 있을 때 {P_IDLE_W:g} W · 비행(로터가 돈 시간) '
          f'{P_FLY_W:g} W. 거리로 매긴 값(표 1)과 나란히')
    mean_t = {}
    for w in worlds:
        for m in planners:
            o = [x for x in oks[(w, m)] if x['e_time'] is not None]
            if not o:
                continue
            mean_t[(w, m)] = st.mean(x['e_time'] for x in o)
            print(f"  {w:15s} {m:16s} 거리 기준 {ms([x['e'] for x in o], 3):>15s}   "
                  f"시간 기준 {ms([x['e_time'] for x in o], 3):>15s}   "
                  f"로터가 돈 시간 {ms([x['rotor_s'] for x in o]):>11s} s")
        print()
    if 'proposed' in planners:
        print('  제안 방식의 절감률 % (시간 기준) — 대 나머지')
        for w in worlds:
            if (w, 'proposed') not in mean_t:
                continue
            parts = [f"{m}: {(1 - mean_t[(w, 'proposed')] / mean_t[(w, m)]) * 100:+.1f} %"
                     for m in planners if m != 'proposed' and (w, m) in mean_t]
            print(f"  {w:15s} " + ' | '.join(parts))


if __name__ == '__main__':
    main()
