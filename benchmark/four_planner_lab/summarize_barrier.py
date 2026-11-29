#!/usr/bin/env python3
"""sweep_barrier.json 요약 — 어디서부터 제안 방식이 비행을 고르고, 각 베이스라인 대비 얼마나 차이 나나."""
from __future__ import annotations

import json
import sys
from collections import defaultdict

rows = json.load(open(sys.argv[1]))
STRAIGHT = 9.0
by = defaultdict(list)
for r in rows:
    by[(r['set'], r['gap'], r['h'], r['depth'])].append(r)

sets = sorted({r['set'] for r in rows})
hs = sorted({r['h'] for r in rows})
ds = sorted({r['depth'] for r in rows})


def pct(a, b):
    return 100.0 * (b - a) / b if b else float('nan')


for s in sets:
    print('=' * 100)
    print(f'에너지 세트: {s}')
    print('=' * 100)
    # 1) 통로가 있는 경우: 우회 길이에 따른 제안 방식의 선택
    for h in hs:
        print(f'\n[장애물 높이 {h} m] 제안 방식의 선택 (G=지상 우회, F=비행) · 괄호는 지상 우회의 추가 거리(m)')
        widths = sorted({r['width'] for r in rows})
        head = '  깊이\\폭   ' + ''.join(f'{w:>10}' for w in widths)
        print(head)
        for d in ds:
            cells = []
            for w in widths:
                rr = [r for r in by[(s, 1.0, h, d)] if r['width'] == w]
                if not rr:
                    cells.append(f"{'-':>10}")
                    continue
                r = rr[0]
                p, ro = r['proposed'], r['rover_only']
                extra = ro['dist'] - STRAIGHT if ro.get('found') else float('nan')
                mark = 'F' if p.get('n_flights', 0) else 'G'
                cells.append(f"{mark + '(' + format(extra, '.1f') + ')':>10}")
            print(f'  {d:>6.1f}   ' + ''.join(cells))

    # 2) 대표 깊이 1.0 m, 높이 0.5 m 에서 숫자 전체
    for (h, d) in [(0.5, 1.0), (0.5, 4.0), (1.0, 1.0)]:
        print(f'\n[높이 {h} m · 깊이 {d} m] 에너지 E (Wh) / 비용 C — 폭별')
        print(f"  {'폭':>4} {'추가우회':>8} | {'로버 E':>7} {'드론 E':>7} {'최단 E':>7} {'제안 E':>7} {'제안':>4} |"
              f" {'로버 C':>7} {'드론 C':>7} {'최단 C':>7} {'제안 C':>7} | 제안의 E 절감률: 로버/드론/최단 대비")
        for r in sorted(by[(s, 1.0, h, d)], key=lambda x: x['width']):
            ro, dr, sh, p = r['rover_only'], r['drone_only'], r['shortest_hybrid'], r['proposed']
            extra = ro['dist'] - STRAIGHT
            print(f"  {r['width']:>4} {extra:>8.1f} | {ro['E']:>7.2f} {dr['E']:>7.2f} {sh['E']:>7.2f} {p['E']:>7.2f} "
                  f"{'비행' if p['n_flights'] else '지상':>4} | {ro['C']:>7.2f} {dr['C']:>7.2f} {sh['C']:>7.2f} {p['C']:>7.2f} | "
                  f"{pct(p['E'], ro['E']):>+6.1f}% {pct(p['E'], dr['E']):>+6.1f}% {pct(p['E'], sh['E']):>+6.1f}%")

    # 3) 막힌 경우
    print('\n[통로 없음 — 지상으로는 못 간다]')
    print(f"  {'높이':>4} {'깊이':>4} | 로버        | {'드론 E':>7} {'최단 E':>7} {'제안 E':>7} | {'드론 C':>7} {'최단 C':>7} {'제안 C':>7} | 제안 최장 비행")
    for h in hs:
        for d in ds:
            for r in by[(s, 0.0, h, d)]:
                ro, dr, sh, p = r['rover_only'], r['drone_only'], r['shortest_hybrid'], r['proposed']
                rtxt = '경로 없음' if not ro.get('found') else f"E {ro['E']:.2f}"
                if not p.get('found'):
                    print(f"  {h:>4} {d:>4} | {rtxt:<10} | 제안도 경로 없음")
                    continue
                print(f"  {h:>4} {d:>4} | {rtxt:<10} | {dr['E']:>7.2f} {sh['E']:>7.2f} {p['E']:>7.2f} | "
                      f"{dr['C']:>7.2f} {sh['C']:>7.2f} {p['C']:>7.2f} | {p['max_flight_seg']:.1f} m")
