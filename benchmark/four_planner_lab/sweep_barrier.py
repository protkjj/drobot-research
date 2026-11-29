#!/usr/bin/env python3
"""장애물 하나짜리 맵에서 우회 길이·깊이·높이를 바꿔 가며 네 방식을 비교한다.

출력: <out>.json (경로 제외 전체 결과). 요약은 summarize_barrier.py 로 본다.
사용법: sweep_barrier.py <out.json> [set ...]      set = default | derived | 사용자 정의 json 경로
"""
from __future__ import annotations

import dataclasses
import itertools
import json
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import map_lab as L  # noqa: E402

import os
WIDTHS = [float(w) for w in os.environ.get('WIDTHS', '6,7,8,10,12,14,18,24,30').split(',')]   # 방 폭 (m) — 클수록 통로가 멀다
DEPTHS = [float(d) for d in os.environ.get('DEPTHS', '0.5,1.0,2.0,4.0').split(',')]   # 장애물 깊이 = 날아 넘는 거리 (m)
HEIGHTS = [float(h) for h in os.environ.get('HEIGHTS', '0.3,0.5,1.0').split(',')]   # 장애물 높이 (m)
GAPS = [1.0, 0.0]                               # 통로 폭 (0 = 막힘)


def model_for(setname: str):
    if setname in ('default', 'derived', 'estimated_v0', 'estimated_v1'):
        return L.load_model(setname)
    over = json.load(open(setname))             # {"base": "default", "fields": {...}}
    return dataclasses.replace(L.load_model(over.get('base', 'default')), **over['fields'])


def job(args):
    setname, width, depth, h, gap = args
    if gap == 0.0 and width != WIDTHS[0]:
        return None                              # 막힌 경우는 폭과 무관 — 한 번만
    hm = L.barrier_map(width, depth, h, gap=gap)
    res = L.evaluate_all(hm, model_for(setname))
    row = {'set': Path(setname).stem, 'width': width, 'depth': depth, 'h': h, 'gap': gap}
    for p, r in res.items():
        row[p] = {k: v for k, v in r.items() if k != 'path'}
    return row


if __name__ == '__main__':
    out = sys.argv[1]
    sets = sys.argv[2:] or ['default', 'derived']
    jobs = list(itertools.product(sets, WIDTHS, DEPTHS, HEIGHTS, GAPS))
    with Pool(10) as pool:
        rows = [r for r in pool.imap_unordered(job, jobs, chunksize=2) if r]
    json.dump(rows, open(out, 'w'), ensure_ascii=False)
    print(f'{len(rows)} rows -> {out}')
