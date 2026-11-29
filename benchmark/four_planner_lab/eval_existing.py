#!/usr/bin/env python3
"""저장소에 이미 있는 맵(벤치마크 6 + base_map 계열)에서 네 방식을 비교한다."""
from __future__ import annotations

import json
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import map_lab as L  # noqa: E402
from envs.heightmap import build_all, build_base_maps  # noqa: E402

SETS = ['default', 'derived']


def model_for(setname):
    import dataclasses
    if setname in ('default', 'derived', 'estimated_v0', 'estimated_v1'):
        return L.load_model(setname)
    over = json.load(open(setname))
    return dataclasses.replace(L.load_model(over.get('base', 'default')), **over['fields'])


def job(args):
    setname, name = args
    maps = {**build_all(res=0.1), **build_base_maps()}
    hm = maps[name]
    res = L.evaluate_all(hm, model_for(setname))
    row = {'set': Path(setname).stem, 'map': name, 'straight': ((hm.goal[0] - hm.start[0]) ** 2 + (hm.goal[1] - hm.start[1]) ** 2) ** 0.5}
    for p, r in res.items():
        row[p] = {k: v for k, v in r.items() if k != 'path'}
    return row


if __name__ == '__main__':
    if len(sys.argv) > 2:
        SETS = sys.argv[2:]
    names = list({**build_all(res=0.1), **build_base_maps()}.keys())
    with Pool(10) as pool:
        rows = pool.map(job, [(s, n) for s in SETS for n in names])
    json.dump(rows, open(sys.argv[1], 'w'), ensure_ascii=False)
    for s in [Path(x).stem for x in SETS]:
        print('=' * 118)
        print(f'에너지 세트 {s}')
        print(f"  {'맵':<18}{'직선':>6} | {'로버 E':>8}{'드론 E':>8}{'최단 E':>8}{'제안 E':>8}  {'제안':>10} |"
              f" {'로버 T':>7}{'드론 T':>7}{'최단 T':>7}{'제안 T':>7} | {'로버 C':>7}{'드론 C':>7}{'최단 C':>7}{'제안 C':>7}")
        for r in rows:
            if r['set'] != s:
                continue

            def g(p, k, w=8, f='.2f'):
                x = r[p]
                return f"{x[k]:>{w}{f}}" if x.get('found') else f"{'없음':>{w - 2}}"
            p = r['proposed']
            choice = '없음' if not p.get('found') else (f"비행{p['n_flights']}회" if p['n_flights'] else '지상')
            print(f"  {r['map']:<18}{r['straight']:>6.1f} | {g('rover_only', 'E')}{g('drone_only', 'E')}{g('shortest_hybrid', 'E')}{g('proposed', 'E')}  {choice:>8} |"
                  f" {g('rover_only', 'T', 7, '.0f')}{g('drone_only', 'T', 7, '.0f')}{g('shortest_hybrid', 'T', 7, '.0f')}{g('proposed', 'T', 7, '.0f')} |"
                  f" {g('rover_only', 'C', 7, '.1f')}{g('drone_only', 'C', 7, '.1f')}{g('shortest_hybrid', 'C', 7, '.1f')}{g('proposed', 'C', 7, '.1f')}")
