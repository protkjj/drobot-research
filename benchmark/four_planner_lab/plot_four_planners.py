#!/usr/bin/env python3
"""그림 3 — 네 방식 비교. 상황별 맵 여섯 개에서 rover_only / drone_only / shortest_hybrid / proposed 의
에너지와 이동 시간 (estimated_v1 세트, 오프라인 계산).

    python3 benchmark/four_planner_lab/plot_four_planners.py
    -> documents/reports/figures/fig_four_planners.{png,pdf}

값은 results/scenarios_final.json 에서 set == 'estimated_v1' 인 줄만 읽는다 (그 파일에는 세트가 넷 들어 있다).
경로를 못 찾은 칸(found == false)은 0 으로 그리지 않고 '경로 없음' 표시를 한다.
가로축은 0 에서 시작하는 선형 축이다. 0.5 Wh 대의 짧은 막대는 끝에 적은 숫자로 읽는다.
"""
from __future__ import annotations

import json
import math

import fig_common as fc
from fig_common import C_AIR, C_FAIL, C_GROUND, C_PROP, C_SHORT, INK, INK2, plt

from matplotlib.ticker import MultipleLocator  # noqa: E402
from matplotlib.transforms import offset_copy  # noqa: E402

from map_lab import PLANNERS  # noqa: E402  ('rover_only', 'drone_only', 'shortest_hybrid', 'proposed')
from scenario_defs import FIRST_SET, SCENARIOS  # noqa: E402

SET = 'estimated_v1'
LABEL = {'rover_only': 'rover only', 'drone_only': 'drone only', 'shortest_hybrid': 'shortest hybrid',
         'proposed': 'proposed'}
COLOR = {'rover_only': C_GROUND, 'drone_only': C_AIR, 'shortest_hybrid': C_SHORT, 'proposed': C_PROP}
NOTE = {'scn_open': 'open floor', 'scn_short_detour': 'low box, side passage',
        'scn_blocked': 'low barricade, no passage', 'scn_mixed': 'hurdle + barricade + box',
        'scn_loop': 'blocked corridor loop', 'scn_tall': 'tall wall, side passage'}
GAP = 1.1                                                   # 맵 묶음 사이 간격 (막대 한 줄 = 1)
BAR = 0.62                                                  # 막대 두께 (줄 간격 = 1)
# (값 키, 축 이름, 숫자 형식, 눈금 간격)
MEASURES = (('E', 'Energy (Wh)', '{:.2f}', 4), ('T', 'Travel time (s)', '{:.0f}', 50))


def load() -> dict:
    """맵 이름 -> scenarios_final.json 의 그 줄 (estimated_v1 세트만)."""
    rows = [r for r in json.loads((fc.RESULTS / 'scenarios_final.json').read_text()) if r['set'] == SET]
    by_map = {r['map']: r for r in rows}
    # scenarios_final.json 은 처음 여섯 맵(FIRST_SET)의 오프라인 계산이다. 본실험 맵은 MAIN_SET.
    assert len(by_map) == len(rows) and set(by_map) == set(FIRST_SET), sorted(by_map)
    assert set(FIRST_SET) <= set(SCENARIOS)
    return by_map


def row_y(g: int, i: int) -> float:
    return g * (len(PLANNERS) + GAP) + i


def report(by_map: dict) -> None:
    """그린 값을 글로 찍는다 (그림의 표 판)."""
    print(f'세트 {SET} — 에너지 Wh / 시간 s (results/scenarios_final.json)')
    print(f"  {'맵':<18}" + ''.join(f'{LABEL[p]:>22}' for p in PLANNERS))
    for name in FIRST_SET:
        cells = []
        for p in PLANNERS:
            r = by_map[name][p]
            cells.append(f"{r['E']:.4f} / {r['T']:.2f}" if r.get('found') else '경로 없음')
        print(f'  {name:<18}' + ''.join(f'{c:>22}' for c in cells))


def draw(by_map: dict):
    names = list(FIRST_SET)
    n_rows = row_y(len(names) - 1, len(PLANNERS) - 1) + 1
    pitch = 8.5 / 72.0                                       # 막대 한 줄의 높이 (인치)
    W = fc.COL2
    left, right, gap, top, bottom = 2.30, 0.20, 0.30, 0.40, 0.44
    pw = (W - left - right - gap) / 2
    ph = (n_rows + 0.6) * pitch
    H = top + ph + bottom
    fig = plt.figure(figsize=(W, H))

    for col, (key, axis_name, fmt, step) in enumerate(MEASURES):
        ax = fc.axes_in(fig, left + col * (pw + gap), bottom, pw, ph)
        vmax = max(by_map[n][p][key] for n in names for p in PLANNERS if by_map[n][p].get('found'))
        ax.set_xlim(0, step * math.ceil(1.12 * vmax / step))  # 가장 긴 막대 끝에 숫자가 들어갈 자리
        ax.set_ylim(n_rows - 0.2, -0.8)                      # 첫 맵이 맨 위
        ax.xaxis.set_major_locator(MultipleLocator(step))    # 막대마다 값을 적었으므로 눈금선은 긋지 않는다
        ax.set_yticks([])
        ax.set_xlabel(axis_name)
        mark = offset_copy(ax.transData, fig=fig, x=6.0, y=0.0, units='points')
        for g, name in enumerate(names):
            for i, p in enumerate(PLANNERS):
                r, y = by_map[name][p], row_y(g, i)
                strong = p == 'proposed'
                if r.get('found'):
                    fc.hbar(ax, y, r[key], BAR, COLOR[p], zorder=3)
                    ax.annotate(fmt.format(r[key]), (r[key], y), xytext=(3, 0), textcoords='offset points',
                                ha='left', va='center', fontsize=6.5, color=INK if strong else INK2,
                                fontweight='bold' if strong else 'normal')
                else:                                        # 실패는 실패로 그린다 — 막대 없음, 표시와 글자
                    ax.plot([0], [y], marker='x', ms=4.2, mew=1.3, color=C_FAIL, transform=mark, clip_on=False,
                            zorder=4)
                    ax.annotate('no path', (0, y), xytext=(11.5, 0), textcoords='offset points', ha='left',
                                va='center', fontsize=6.5, color=INK, fontstyle='italic')
                if col == 0:                                 # 줄 이름: 방식
                    ax.annotate(LABEL[p], (0, y), xycoords=('axes fraction', 'data'), xytext=(-5, 0),
                                textcoords='offset points', ha='right', va='center', fontsize=6.8,
                                color=INK if strong else INK2, fontweight='bold' if strong else 'normal')
            if col == 0:                                     # 묶음 이름: 맵
                mid = (row_y(g, 0) + row_y(g, len(PLANNERS) - 1)) / 2
                dx = -(left - 0.10) * 72.0
                ax.annotate(name, (0, mid - 0.55), xycoords=('axes fraction', 'data'), xytext=(dx, 0),
                            textcoords='offset points', ha='left', va='center', fontsize=7.4, fontweight='bold')
                ax.annotate(NOTE[name], (0, mid + 0.55), xycoords=('axes fraction', 'data'), xytext=(dx, 0),
                            textcoords='offset points', ha='left', va='center', fontsize=6.5, color=INK2)
        fig.text((left + col * (pw + gap)) / W, (bottom + ph + 0.09) / H, f"({'ab'[col]}) {axis_name}",
                 fontsize=7.8, fontweight='bold', va='bottom')
    fig.text(0.10 / W, (bottom + ph + 0.09) / H, 'Scenario map', fontsize=6.8, color=INK2, va='bottom')
    fig.text((left - 0.07) / W, (bottom + ph + 0.09) / H, 'Planner', fontsize=6.8, color=INK2, va='bottom',
             ha='right')
    return fig


def main() -> None:
    by_map = load()
    report(by_map)
    fc.save(draw(by_map), 'fig_four_planners')


if __name__ == '__main__':
    main()
