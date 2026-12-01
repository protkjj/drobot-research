#!/usr/bin/env python3
"""World Collection 의 월드 열세 개에서 플래너만 돌려 네 방식을 견준다.

컨테이너 안, 저장소 루트에서. 시뮬이 꺼져 있을 때 (tools/planner_methods.sh 를 부른다).

    python3 benchmark/world_collection/run_planner_only.py ceiling25     # 지금 설정 (천장 2.5 m)
    python3 benchmark/world_collection/run_planner_only.py ceiling35     # 천장을 3.5 m 로 가정 (2 m 벽을 넘을 수 있다)
    python3 benchmark/world_collection/run_planner_only.py ceiling25 --worlds wc_sc4 --jobs 1

먼저 benchmark/world_collection/fetch.sh 로 높이맵을 만든다 (dumps/world_collection/maps).

고르는 규칙
    월드    원본 저장소의 'Single-challenge worlds (SC)' 열 개 전부 — 규칙으로 고른 것.
            그 밖의 셋(F1 미로 s08 의 perfect · braid50, RP2 창고)은 처음에 시험 삼아 돌려 본 것으로, 규칙 없이 골랐다
    경로    원본이 월드마다 준 시작 자세 셋(S1 · S2 · S3)의 모든 쌍: S1→S2, S1→S3, S2→S3.
            미로는 원본의 시작 자세가 하나뿐이라 모서리 칸에서 맞은편 모서리 칸으로 가는 경로 하나를 우리가 정했다 (EXTRA_ROUTES)
    방식    제안 · 로버 only · 드론 only · 최단거리 하이브리드 (planner_variants.yaml)
    세트    estimated_v1

원본과 다르게 둔 것
    전역 지도 크기   월드 크기 + 4 m (원점 (-2, -2) 는 그대로). 실험의 30 x 20 m 에 들어가는 것은 SC4 뿐이다
    계획 제한 시간   10 s (실험은 2 s). 큰 월드는 2 s 를 넘는다 — 결과의 '계획_s' 열

결과: benchmark/world_collection/results/<이름>.tsv — planner_methods.sh 의 열 앞에 '쌍' 을 붙였다.
같이 돌리는 개수(--jobs)만큼 ROS 도메인을 따로 쓴다 (90 부터). 같이 돌리면 '계획_s' 는 흔들린다.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import csv
import itertools
import json
import math
import os
import queue
import re
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
MAPS = REPO / 'dumps' / 'world_collection' / 'maps'
WORLDS = ('wc_sc1', 'wc_sc2a', 'wc_sc2b', 'wc_sc3', 'wc_sc4', 'wc_sc5', 'wc_sc6', 'wc_sc7a', 'wc_sc7b', 'wc_sc8',
          'wc_maze_perfect', 'wc_maze_braid50', 'wc_rp2')
# 원본의 시작 자세가 둘이 안 되는 월드의 경로 — 미로(칸 2.5 m)의 왼쪽 아래 모서리 칸 가운데에서 오른쪽 위 모서리 칸 가운데로
EXTRA_ROUTES = {'wc_maze_perfect': [('C1-C2', (1.35, 1.35), (18.85, 18.85))],
                'wc_maze_braid50': [('C1-C2', (1.35, 1.35), (18.85, 18.85))]}
# 이름 -> (GridBased 에 덮어쓸 값, global_costmap 에 덮어쓸 값). 천장 3.5 m: 최고 비행 고도 2.75 m, 넘을 수 있는 높이 2.55 m
SETTINGS = {
    'ceiling25': ('', ''),
    'ceiling35': ('ceiling_height=3.5', 'fly_over_max=2.55 ceiling_height=3.5'),
}
TIMEOUT_S = 10
FIRST_DOMAIN = 90


def jobs_for(worlds):
    """[(월드, 쌍, 출발, 목표, 전역 지도 크기)] — 시작 자세의 모든 쌍."""
    out = []
    for w in worlds:
        meta = json.loads((MAPS / f'{w}.json').read_text())
        sx, sy = meta['size_m']
        gsize = f'{math.ceil(sx + 4.0)} {math.ceil(sy + 4.0)}'
        routes = [(f'{a}-{b}', meta['spawns'][a], meta['spawns'][b])
                  for a, b in itertools.combinations(sorted(meta['spawns']), 2)] or EXTRA_ROUTES.get(w, [])
        assert routes, f'{w}: 경로를 정할 수 없다 (시작 자세 {len(meta["spawns"])} 개)'
        for pair, (ax, ay), (bx, by) in routes:
            out.append((w, pair, f'{ax} {ay}', f'{bx} {by}', gsize))
    return out


def run_one(job, setting, domains):
    world, pair, start, goal, gsize = job
    params, glob = SETTINGS[setting]
    domain = domains.get()
    try:
        env = dict(os.environ, MAPS_DIR=str(MAPS), WORLDS=world, START=start, GOAL=goal, GLOBAL_SIZE=gsize,
                   TIMEOUT=str(TIMEOUT_S), SET_PARAMS=params, SET_GLOBAL=glob, DOMAIN=str(domain),
                   TAG=f'wc{domain}_{world}_{pair}')
        done = subprocess.run([str(REPO / 'tools' / 'planner_methods.sh')], env=env, cwd=REPO,
                              capture_output=True, text=True)
    finally:
        domains.put(domain)
    found = re.findall(r'(\S*dumps/methods_\S+?\.tsv)', done.stdout)
    if done.returncode != 0 or not found:
        return job, None, (done.stderr or done.stdout)[-400:]
    with open(found[-1], newline='') as f:
        return job, list(csv.DictReader(f, delimiter='\t')), ''


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('setting', choices=sorted(SETTINGS))
    ap.add_argument('--worlds', nargs='+', default=list(WORLDS), metavar='W')
    ap.add_argument('--jobs', type=int, default=4, help='같이 돌릴 개수 (기본 4)')
    ap.add_argument('--out', type=Path, default=None, help='결과 tsv (기본 results/<이름>.tsv)')
    args = ap.parse_args()
    missing = [w for w in args.worlds if not (MAPS / f'{w}.heightmap').is_file() or not (MAPS / f'{w}.json').is_file()]
    if missing:
        print(f'높이맵이 없다: {", ".join(missing)} — benchmark/world_collection/fetch.sh 를 먼저 돌릴 것', file=sys.stderr)
        return 1
    jobs = jobs_for(args.worlds)
    domains: queue.Queue = queue.Queue()
    for k in range(args.jobs):
        domains.put(FIRST_DOMAIN + k)
    results, failed = {}, []
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for job, rows, why in pool.map(lambda j: run_one(j, args.setting, domains), jobs):
            if rows is None:
                failed.append((job, why))
                print(f'  실패  {job[0]} {job[1]}: {why.strip().splitlines()[-1] if why.strip() else "?"}', file=sys.stderr)
                continue
            results[job[:2]] = rows
            print(f'  {job[0]:8s} {job[1]}  ' + '  '.join(
                f"{r['방식']}: {r['결과']} {r['E비교_Wh'] or '-'} Wh" for r in rows))
    out = args.out or HERE / 'results' / f'{args.setting}.tsv'
    out.parent.mkdir(parents=True, exist_ok=True)
    fields = None
    with open(out, 'w', newline='') as f:
        wr = None
        for job in jobs:
            for r in results.get(job[:2], []):
                if wr is None:
                    fields = ['쌍'] + list(r.keys())
                    wr = csv.DictWriter(f, fieldnames=fields, delimiter='\t', lineterminator='\n')
                    wr.writeheader()
                wr.writerow(dict(r, 쌍=job[1]))
    n = sum(len(v) for v in results.values())
    print(f'모음: {out.relative_to(REPO) if out.is_relative_to(REPO) else out} ({n} 행, 경로 {len(results)} 개'
          + (f', 실패 {len(failed)} 개' if failed else '') + ')')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
