#!/usr/bin/env python3
"""run_planner_only.py 의 결과(results/<이름>.tsv)를 표로 찍는다 — README 의 표와 요약 문장이 여기서 나온다.

    python3 benchmark/world_collection/summarize.py                 # ceiling25 · ceiling35 둘 다 — 월드마다 한 줄
    python3 benchmark/world_collection/summarize.py ceiling25
    python3 benchmark/world_collection/summarize.py --routes ceiling25   # 경로마다 한 줄

에너지는 'E비교_Wh' (모든 방식에 같은 식으로 매긴 값), 시간은 계획의 T_s, 비행 횟수는 전환 / 2 다.
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
METHODS = ('proposed', 'rover_only', 'shortest_hybrid', 'drone_only')
LABEL = {'proposed': '제안', 'rover_only': '로버 only', 'shortest_hybrid': '최단거리', 'drone_only': '드론 only'}
TIME_LIMIT_S = 2.0          # 실험에서 쓰는 계획 제한 시간


def load(name: str) -> dict:
    """{(월드, 쌍): {방식: 행}}"""
    out: dict = {}
    with open(HERE / 'results' / f'{name}.tsv', newline='') as f:
        for r in csv.DictReader(f, delimiter='\t'):
            out.setdefault((r['월드'], r['쌍']), {})[r['방식']] = r
    return out


def num(r, key):
    return float(r[key]) if r and r.get(key) not in ('', None) else None


def cell(r) -> str:
    if r is None:
        return '—'
    if r['결과'] != '성공':
        return r['결과']
    hops = int(float(r['전환']) / 2)
    return f"{float(r['E비교_Wh']):.2f} Wh · {float(r['T_s']):.0f} s" + (f" · 비행 {hops} 회" if hops else '')


def per_world(data: dict) -> None:
    """월드마다 한 줄 — 경로들의 범위."""
    worlds = list(dict.fromkeys(w for w, _ in data))
    print('| 월드 | 경로 | 제안의 지상 경로 m | 제안 Wh | 제안 = 로버 only | 제안이 난 경로 | 최단거리가 난 경로 | 최단거리 Wh | 드론 only Wh |')
    print('|---|---|---|---|---|---|---|---|---|')

    def span(vals, fmt):
        vals = [v for v in vals if v is not None]
        if not vals:
            return '—'
        return fmt.format(min(vals)) if max(vals) - min(vals) < 1e-9 else f'{fmt.format(min(vals))}~{fmt.format(max(vals))}'

    for w in worlds:
        ds = [d for (ww, _), d in data.items() if ww == w]
        ok = [d for d in ds if all(d.get(m) and d[m]['결과'] == '성공' for m in METHODS)]
        same = sum(1 for d in ok if float(d['proposed']['전환']) == 0 and float(d['rover_only']['전환']) == 0
                   and abs(num(d['proposed'], 'E비교_Wh') - num(d['rover_only'], 'E비교_Wh')) < 5e-4)
        fly = {m: sum(1 for d in ds if d.get(m) and d[m]['결과'] == '성공' and float(d[m]['전환']) > 0) for m in METHODS}
        print(f"| `{w}` | {len(ds)} | {span([num(d['proposed'], '지상_m') for d in ok], '{:.1f}')} | "
              f"{span([num(d['proposed'], 'E비교_Wh') for d in ok], '{:.2f}')} | {same} / {len(ok)} | {fly['proposed']} | "
              f"{fly['shortest_hybrid']} | {span([num(d['shortest_hybrid'], 'E비교_Wh') for d in ok], '{:.2f}')} | "
              f"{span([num(d['drone_only'], 'E비교_Wh') for d in ok], '{:.1f}')} |")


def table(name: str, routes: bool = False) -> None:
    data = load(name)
    print(f'\n### {name} — 경로 {len(data)} 개\n')
    if not routes:
        per_world(data)
        summary(data)
        return
    print('| 월드 | 경로 | 제안 (지상 m) | ' + ' | '.join(LABEL[m] for m in METHODS) + ' | 계획 s (제안) |')
    print('|---|---|---|' + '---|' * len(METHODS) + '---|')
    for (world, pair), d in data.items():
        p = d.get('proposed')
        ground = f"{float(p['지상_m']):.1f}" if p and p['결과'] == '성공' else '—'
        plan_s = f"{float(p['계획_s']):.2f}" if p and p.get('계획_s') else '—'
        print(f'| `{world}` | {pair} | {ground} | ' + ' | '.join(cell(d.get(m)) for m in METHODS) + f' | {plan_s} |')
    summary(data)


def summary(data: dict) -> None:
    ok = {k: d for k, d in data.items() if all(d.get(m) and d[m]['결과'] == '성공' for m in METHODS)}
    same_as_rover = [k for k, d in ok.items()
                     if float(d['proposed']['전환']) == 0 and float(d['rover_only']['전환']) == 0
                     and abs(num(d['proposed'], 'E비교_Wh') - num(d['rover_only'], 'E비교_Wh')) < 5e-4]
    flies = {m: [k for k, d in data.items() if d.get(m) and d[m]['결과'] == '성공' and float(d[m]['전환']) > 0]
             for m in METHODS}
    fails = {m: [k for k, d in data.items() if not d.get(m) or d[m]['결과'] != '성공'] for m in METHODS}
    print()
    print(f'- 네 방식이 모두 길을 낸 경로: {len(ok)} / {len(data)}')
    for m in METHODS:
        if fails[m]:
            print(f"- {LABEL[m]}: 길을 못 낸 경로 {len(fails[m])} 개 — " + ', '.join(f'{w} {p}' for w, p in fails[m]))
    print(f'- 제안 방식이 로버 only 와 같은 경로 (비행 0 회 · 에너지 같음): {len(same_as_rover)} / {len(ok)}')
    for m, who in (('proposed', '제안 방식이'), ('shortest_hybrid', '최단거리가')):
        print(f"- {who} 난 경로: {len(flies[m])} 개" + (' — ' + ', '.join(f'{w} {p}' for w, p in flies[m]) if flies[m] else ''))
    if ok:
        over_s = [num(d['proposed'], 'E비교_Wh') / num(d['shortest_hybrid'], 'E비교_Wh') - 1.0 for d in ok.values()]
        over_d = [num(d['drone_only'], 'E비교_Wh') / num(d['proposed'], 'E비교_Wh') for d in ok.values()]
        print(f'- 제안 / 최단거리 에너지: {min(over_s) * 100:+.1f} ~ {max(over_s) * 100:+.1f} %')
        print(f'- 드론 only / 제안 에너지: {min(over_d):.1f} ~ {max(over_d):.1f} 배')
    slow = sorted(((num(d[m], '계획_s'), w, p, m) for (w, p), d in data.items() for m in METHODS
                   if d.get(m) and num(d[m], '계획_s') is not None and num(d[m], '계획_s') > TIME_LIMIT_S), reverse=True)
    print(f'- 계획이 {TIME_LIMIT_S:.0f} s 를 넘은 것: {len(slow)} / {sum(len(d) for d in data.values())} 건'
          + (f' (가장 긴 것 {slow[0][0]:.1f} s — {slow[0][1]} {slow[0][2]} {LABEL[slow[0][3]]})' if slow else ''))


def main() -> int:
    routes = '--routes' in sys.argv
    names = [a for a in sys.argv[1:] if not a.startswith('--')] or ['ceiling25', 'ceiling35']
    for n in names:
        if not (HERE / 'results' / f'{n}.tsv').is_file():
            print(f'결과가 없다: results/{n}.tsv', file=sys.stderr)
            return 1
        table(n, routes)
    return 0


if __name__ == '__main__':
    sys.exit(main())
