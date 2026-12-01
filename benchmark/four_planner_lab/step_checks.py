#!/usr/bin/env python3
"""턱 맵 배치의 확인 — 실행마다 턱 구간을 지난 시간, 멈춘 구간, 기울기 차단 로그, 복구 동작, 턱까지의 거리.

    python3 benchmark/four_planner_lab/step_checks.py <턱 배치 폴더> [--flat <평지 배치 폴더>] [--csv <파일>]

    # 턱 높이 사다리 (평지 기준은 본실험의 scn_open)
    python3 benchmark/four_planner_lab/step_checks.py benchmark/results/batch/step_ladder_20261201 \
        --flat benchmark/results/batch/main_20261130 --csv benchmark/results/batch/step_ladder_20261201/passage.csv

읽는 것: 배치의 runs.csv, runs/*.json (odom · cmd_vel), logs/*.sim.log. 실행 기록과 로그는 실험 머신에만 있다.
--csv 는 실행마다 한 줄(구간 시간 · 최고 높이 · 멈춘 시간 · 기울기 차단)을 적는다 — 그 파일은 저장소에 올려 표 · 그림의 근거로 쓴다.

대상 맵: scn_sill · scn_curb · scn_step_* (턱이 x 9.9~10.1 m 에 있는 방, scenario_defs 의 첫 상자).
턱을 낀 구간은 x 9.0 → 11.5 m 다. --flat 을 주면 그 배치의 scn_open (같은 직선, 장애물 없음)에서 같은 구간을 잰 값과 견준다.
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
import math
import re
import statistics as st
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scenario_defs import SCENARIOS  # noqa: E402

SEG = (9.0, 11.5)                 # 턱(x 9.9~10.1)을 낀 구간
TILT_ON = re.compile(r"\[(\d+\.\d+)\] \[local_costmap\.local_costmap\]: ElevationLayer 'elevation_layer': 몸체가 기울었다 \(([\d.]+)도\)")
TILT_OFF = re.compile(r"\[(\d+\.\d+)\] \[local_costmap\.local_costmap\]: ElevationLayer 'elevation_layer': 몸체 수평")
TILT_WARN = re.compile(r"째 기울어 있다")
PROGRESS = re.compile(r'Failed to make progress')
RECOVERY = re.compile(r'\[behavior_server\]: Running (\w+)')
CLEAR = re.compile(r'Received request to clear entirely the local_costmap')
CSV_FIELDS = ['world', 'step_cm', 'planner', 'repeat', 'result', 'takeoffs', 'distance_m', 'crossed',
              'seg_time_s', 'body_max_cm', 'stopped_s', 'stops', 'tilt_gates', 'tilt_gate_s', 'progress_failures',
              'recoveries', 'costmap_clears']


def step_box(world: str):
    """그 맵의 턱 (x0, x1, y0, y1, 높이). 턱 맵이 아니면 None."""
    boxes = SCENARIOS.get(world, {}).get('boxes') or []
    if len(boxes) == 1 and abs(boxes[0][0] - 9.9) < 1e-9 and abs(boxes[0][1] - 10.1) < 1e-9:
        return boxes[0]
    return None


def seg_time(od, x0, x1):
    t0 = next((o[0] for o in od if o[1] >= x0), None)
    t1 = next((o[0] for o in od if o[1] >= x1), None)
    return None if t0 is None or t1 is None else t1 - t0


def stops(od, t_first, vmin=0.02, tmin=1.0):
    """첫 움직임 뒤, 속도가 거의 0 인 구간 [(시각, 길이, x, y)] — 목표 앞(18.4 m 너머)과 비행 중은 뺀다."""
    out, start = [], None
    for a, b in zip(od, od[1:]):
        dt = b[0] - a[0]
        v = math.hypot(b[1] - a[1], b[2] - a[2]) / dt if dt > 0 else 0.0
        air = len(a) >= 5 and a[4] > 0.05
        if v < vmin and a[0] > t_first + 1.0 and not air:
            start = start or a
        else:
            if start is not None and a[0] - start[0] >= tmin and start[1] < 18.4:
                out.append((round(start[0], 1), round(a[0] - start[0], 1), round(start[1], 2), round(start[2], 2)))
            start = None
    return out


def dist_to_box(x, y, box):
    x0, x1, y0, y1 = box[:4]
    return math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1))


def load(batch: Path) -> list[dict]:
    with open(batch / 'runs.csv', newline='') as f:
        rows = list(csv.DictReader(f))
    out = []
    for r in rows:
        js = batch / 'runs' / (r['json'] or '').strip()
        if not r['json'] or not js.exists():
            continue
        d = json.loads(js.read_text())
        od = d['odom']
        box = step_box(r['world'])
        t_first = next((c[0] for c in d.get('cmd_vel', []) if abs(c[1]) > 1e-3 or abs(c[2]) > 1e-3), 0.0)
        took_off = int(r['takeoffs'] or 0)
        dist = float(r['distance_m'] or 0)
        # 턱을 밟고 지나간 실행: 날지 않았고, 턱이 놓인 x 범위를 턱의 y 범위 안에서 지났다
        crossed = bool(box) and took_off == 0 and any(
            box[0] <= o[1] <= box[1] and box[2] <= o[2] <= box[3] for o in od)
        x = dict(world=r['world'], planner=r['planner'], rep=int(r['repeat']), att=int(r['attempts']), result=r['result'],
                 ok=r['success'] == 'True', dur=float(r['duration_s'] or 0), dist=dist, takeoffs=took_off,
                 e=float(r['total_energy_wh'] or 0), step_cm=round(box[4] * 100, 1) if box else None, crossed=crossed,
                 seg=seg_time(od, *SEG) if (crossed or (not box and took_off == 0)) else None,
                 stops=stops(od, t_first), t_first=t_first,
                 zmax_sill=max((o[4] for o in od if len(o) >= 5 and SEG[0] <= o[1] <= SEG[1]), default=0.0),
                 dmin=min(dist_to_box(o[1], o[2], box) for o in od) if box else None,
                 tilt=[], tilt_open=0, tilt_warn=0, progress=0, recov=collections.Counter(), clears=0)
        log = batch / 'logs' / f"{r['world']}__{r['planner']}__{r['energy']}__r{int(r['repeat']):02d}_a{int(r['attempts'])}.sim.log"
        if log.exists():
            on = None
            for ln in open(log, errors='replace'):
                m = TILT_ON.search(ln)
                if m:
                    on = (float(m.group(1)), float(m.group(2)))
                    continue
                m = TILT_OFF.search(ln)
                if m and on is not None:
                    x['tilt'].append(float(m.group(1)) - on[0])
                    on = None
                    continue
                if TILT_WARN.search(ln):
                    x['tilt_warn'] += 1
                elif PROGRESS.search(ln):
                    x['progress'] += 1
                elif CLEAR.search(ln):
                    x['clears'] += 1
                else:
                    m = RECOVERY.search(ln)
                    if m:
                        x['recov'][m.group(1)] += 1
            x['tilt_open'] = 1 if on is not None else 0
        out.append(x)
    return out


def ms(v, nd=2):
    v = [a for a in v if a is not None]
    if not v:
        return '-'
    return f'{st.mean(v):.{nd}f} ± {st.stdev(v) if len(v) > 1 else 0.0:.{nd}f} ({min(v):.{nd}f}~{max(v):.{nd}f})'


def write_csv(path: Path, runs: list[dict]) -> None:
    with open(path, 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=CSV_FIELDS, lineterminator='\n')
        wr.writeheader()
        for x in runs:
            wr.writerow(dict(
                world=x['world'], step_cm='' if x['step_cm'] is None else x['step_cm'], planner=x['planner'], repeat=x['rep'],
                result=x['result'], takeoffs=x['takeoffs'], distance_m=round(x['dist'], 3), crossed=int(x['crossed']),
                seg_time_s='' if x['seg'] is None else round(x['seg'], 3), body_max_cm=round(x['zmax_sill'] * 100, 2),
                stopped_s=round(sum(s[1] for s in x['stops']), 1), stops=len(x['stops']),
                tilt_gates=len(x['tilt']) + x['tilt_open'], tilt_gate_s=round(sum(x['tilt']), 2),
                progress_failures=x['progress'], recoveries=sum(x['recov'].values()), costmap_clears=x['clears']))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('batch', type=Path)
    ap.add_argument('--flat', type=Path, default=None, help='평지 기준으로 쓸 배치 (scn_open 이 든 것)')
    ap.add_argument('--csv', type=Path, default=None, help='실행마다 한 줄을 적을 파일')
    args = ap.parse_args()
    runs = load(args.batch)
    cell = collections.defaultdict(list)
    for x in runs:
        cell[(x['world'], x['planner'])].append(x)
    print(f'{args.batch}: 실행 {len(runs)} · 결과 {dict(collections.Counter(x["result"] for x in runs))} · 다시 시도 {sum(1 for x in runs if x["att"] > 1)}')
    print('\n[A] 조건별 — 성공 / 시간 / 에너지 / 거리 / 비행')
    for (w, m), xs in cell.items():
        ok = [x for x in xs if x['ok']]
        print(f"  {w:13s} {m:16s} {len(ok)}/{len(xs)}  시간 {ms([x['dur'] for x in ok], 1)}  에너지 {ms([x['e'] for x in ok], 3)}  "
              f"거리 {ms([x['dist'] for x in ok], 2)}  비행 {dict(collections.Counter(x['takeoffs'] for x in ok))}")
    print(f'\n[B] 턱을 낀 구간 x {SEG[0]:g} → {SEG[1]:g} m 를 지난 시간 (턱을 밟고 지나간 실행만) · 그 구간의 몸체 최고 높이')
    for (w, m), xs in cell.items():
        g = [x for x in xs if x['ok'] and x['seg'] is not None]
        if g:
            print(f"  {w:13s} {m:16s} n={len(g):2d}  {ms([x['seg'] for x in g])} s  최고 높이 {ms([x['zmax_sill'] * 100 for x in g], 1)} cm")
    print('\n[C] 멈춘 구간 (첫 움직임 뒤 1 s 이상, 목표 앞 제외) · 진전 실패 · 복구 동작 · 지역 지도 지움')
    for (w, m), xs in cell.items():
        st_runs = [x for x in xs if x['stops']]
        tot = [sum(s[1] for s in x['stops']) for x in xs]
        print(f"  {w:13s} {m:16s} 멈춘 실행 {len(st_runs)}/{len(xs)} (실행당 멈춘 시간 최대 {max(tot):.1f} s)  "
              f"진전 실패 {sum(x['progress'] for x in xs)}  복구 {dict(sum((x['recov'] for x in xs), collections.Counter()))}  지움 {sum(x['clears'] for x in xs)}")
        for x in st_runs[:4]:
            print(f"      r{x['rep']:02d}: {x['stops']}")
    print('\n[D] 기울기 차단 (지역 지도의 높이 레이어 로그) — 실행당 횟수 · 한 번의 길이 s · 5 s 넘은 경고')
    for (w, m), xs in cell.items():
        n = [len(x['tilt']) + x['tilt_open'] for x in xs]
        d = [t for x in xs for t in x['tilt']]
        print(f"  {w:13s} {m:16s} 실행당 {dict(collections.Counter(n))}  길이 {ms(d)}  끝나지 않은 차단 {sum(x['tilt_open'] for x in xs)}  경고 {sum(x['tilt_warn'] for x in xs)}")
    print('\n[E] 턱(상자)까지 몸체 중심의 최소 거리 m — 돌아간 실행 (지상, 거리 > 20 m)')
    for (w, m), xs in cell.items():
        g = [x for x in xs if x['ok'] and x['takeoffs'] == 0 and x['dist'] > 20.0 and x['dmin'] is not None]
        if g:
            print(f"  {w:13s} {m:16s} n={len(g):2d}  {ms([x['dmin'] for x in g])}")

    flat_seg = None
    if args.flat:
        ref = [x for x in load(args.flat) if x['world'] == 'scn_open' and x['ok'] and x['takeoffs'] == 0 and x['seg'] is not None]
        if ref:
            flat_seg = st.mean(x['seg'] for x in ref)
            print(f"\n[F] 평지 기준 — {args.flat} 의 scn_open, 같은 구간: {ms([x['seg'] for x in ref])} s (n={len(ref)})")
    by_h = collections.defaultdict(list)
    for x in runs:
        if x['step_cm'] is not None:
            by_h[x['step_cm']].append(x)
    if by_h:
        print('\n[G] 높이별 — 턱을 밟고 지나간 실행 (방식을 합쳐서)')
        print('    높이 cm   넘은 실행 / 지상 실행   구간 시간 s                 평지보다 s   몸체 최고 cm   멈춘 실행   기울기 차단 s')
        for h in sorted(by_h):
            xs = [x for x in by_h[h] if x['planner'] != 'drone_only']
            g = [x for x in xs if x['ok'] and x['crossed'] and x['seg'] is not None]
            extra = f"{st.mean(x['seg'] for x in g) - flat_seg:+.2f}" if g and flat_seg is not None else '-'
            print(f"    {h:5.1f}     {len(g):2d} / {len(xs):2d}              {ms([x['seg'] for x in g]):27s} {extra:>8s}     "
                  f"{ms([x['zmax_sill'] * 100 for x in g], 1) if g else '-':14s} {sum(1 for x in g if x['stops']):2d}          "
                  f"{ms([t for x in g for t in x['tilt']])}")
    if args.csv:
        write_csv(args.csv, runs)
        print(f'\n실행마다 한 줄: {args.csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
