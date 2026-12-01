#!/usr/bin/env python3
"""상황별 맵(scenario_defs.py)에서 네 방식 비교 — 세트별.

사용법: scenarios.py <out.json> <set> [set ...]     set = default | derived | <json 경로>
"""
from __future__ import annotations

import dataclasses
import json
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import map_lab as L  # noqa: E402

from scenario_defs import (LADDER_SET, MIXED_STEP_SET, PUBLIC_DESIGNED_SET, PUBLIC_SET, PUBLIC_VARIANT_SET,  # noqa: E402
                           SCENARIOS, STEP_HEIGHT_SET, STEP_SET, WALL_T)


def scenario(name: str):
    """(HeightMap, 설명) — scenario_defs.py 의 정의 그대로 (Gazebo 월드와 같은 형상)."""
    s = SCENARIOS[name]
    w, h = s['size']
    return L.make_map(w, h, s['boxes'], s['start'], s['goal'], name=name, wall=WALL_T), s['desc']


# 턱 맵은 뺀다 — 이 모델에는 단차 규칙이 없다 (scenario_defs.STEP_SET · MIXED_STEP_SET · STEP_HEIGHT_SET 주석).
# 우회 사다리(scn_ladder_*)도 뺀다 — 손익분기 측정용이다 (scenario_defs.LADDER_SET).
# 공개 맵(PUBLIC_SET · PUBLIC_VARIANT_SET · PUBLIC_DESIGNED_SET)도 뺀다 — 둘레 벽이 이 모델의 것(두께 0.1 m 의 직사각형)과 다르다.
NAMES = [n for n in SCENARIOS
         if n not in STEP_SET + MIXED_STEP_SET + STEP_HEIGHT_SET + LADDER_SET + PUBLIC_SET + PUBLIC_VARIANT_SET + PUBLIC_DESIGNED_SET]


def model_for(setname: str):
    if setname in ('default', 'derived', 'estimated_v0', 'estimated_v1'):
        return L.load_model(setname)
    over = json.load(open(setname))
    return dataclasses.replace(L.load_model(over.get('base', 'default')), **over['fields'])


def job(args):
    setname, name = args
    hm, desc = scenario(name)
    res = L.evaluate_all(hm, model_for(setname))
    row = {'set': Path(setname).stem, 'map': name, 'desc': desc}
    for p, r in res.items():
        row[p] = {k: v for k, v in r.items() if k != 'path'}
    return row


if __name__ == '__main__':
    out, sets = sys.argv[1], sys.argv[2:]
    with Pool(10) as pool:
        rows = pool.map(job, [(s, n) for s in sets for n in NAMES])
    json.dump(rows, open(out, 'w'), ensure_ascii=False)
    for s in [Path(x).stem for x in sets]:
        print('=' * 112)
        print(f'에너지 세트 {s}')
        print(f"  {'맵':<17} | {'로버 E':>8}{'드론 E':>8}{'최단 E':>8}{'제안 E':>8} {'제안':>8} |"
              f" {'로버 T':>7}{'드론 T':>7}{'최단 T':>7}{'제안 T':>7} | 제안의 E 절감: 로버 / 드론 / 최단")
        for r in rows:
            if r['set'] != s:
                continue

            def g(p, k, w=8, f='.2f'):
                x = r[p]
                return f"{x[k]:>{w}{f}}" if x.get('found') else f"{'없음':>{w - 2}}"

            def sv(base):
                b, p = r[base], r['proposed']
                if not (b.get('found') and p.get('found')):
                    return '   실패→성공' if p.get('found') else '      -'
                return f"{100 * (b['E'] - p['E']) / b['E']:>+7.1f}%"
            p = r['proposed']
            choice = '없음' if not p.get('found') else (f"비행{p['n_flights']}회" if p['n_flights'] else '지상')
            print(f"  {r['map']:<17} | {g('rover_only', 'E')}{g('drone_only', 'E')}{g('shortest_hybrid', 'E')}{g('proposed', 'E')} {choice:>7} |"
                  f" {g('rover_only', 'T', 7, '.0f')}{g('drone_only', 'T', 7, '.0f')}{g('shortest_hybrid', 'T', 7, '.0f')}{g('proposed', 'T', 7, '.0f')} |"
                  f" {sv('rover_only')} {sv('drone_only')} {sv('shortest_hybrid')}")
