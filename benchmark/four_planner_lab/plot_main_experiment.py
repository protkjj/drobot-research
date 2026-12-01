#!/usr/bin/env python3
"""그림 — 본실험 네 방식 비교 (Gazebo 반복 실행). 맵 여섯 개에서 rover_only / drone_only /
shortest_hybrid / proposed 의 에너지와 이동 시간.

    python3 benchmark/four_planner_lab/plot_main_experiment.py [배치 폴더] [그림 이름]
    -> documents/reports/figures/<그림 이름>.{png,pdf}        (기본 fig_main_experiment)
    python3 benchmark/four_planner_lab/plot_main_experiment.py step [턱 배치 폴더]
    -> documents/reports/figures/fig_step_experiment.{png,pdf}
       같은 방에서 장애물 높이만 다른 세 맵 — scn_sill (4 cm) · scn_curb (10 cm) 은 턱 배치(STEP_BATCH)에서,
       scn_detour (0.5 m) 는 본실험 배치(MAIN_BATCH)에서 읽는다.
    python3 benchmark/four_planner_lab/plot_main_experiment.py mixed [섞은 맵 배치 폴더]
    -> documents/reports/figures/fig_mixed_experiment.{png,pdf}
       장애물이 섞여 네 방식이 모두 갈리는 두 맵 — scn_mixed_wide 는 본실험 배치(MAIN_BATCH)에서,
       scn_mixed_step 은 섞은 맵 배치(MIXED_BATCH)에서 읽는다.
    python3 benchmark/four_planner_lab/plot_main_experiment.py ladder [사다리 배치 폴더]
    -> documents/reports/figures/fig_ladder_experiment.{png,pdf}
       같은 자리에서 턱 높이만 다른 여섯 맵 (2 · 3 · 4 · 5 · 6 · 10 cm) — scn_sill · scn_curb 는 턱 배치(STEP_BATCH)에서,
       나머지 넷은 사다리 배치(LADDER_BATCH)에서 읽는다.
    python3 benchmark/four_planner_lab/plot_main_experiment.py public [공개 맵 배치 폴더]
    -> documents/reports/figures/fig_public_experiment.{png,pdf}
       공개 맵(World Collection) — 그 배치에 있는 맵만: 원본 그대로인 아홉 맵과, SC4 에 문턱 · 바리케이드를 더한 변형.
    python3 benchmark/four_planner_lab/plot_main_experiment.py all
    -> documents/reports/figures/fig_all_experiment.{png,pdf}
       실험 맵 아홉 개를 한 장에 — 본실험 여섯 맵(MAIN_BATCH) · 턱 두 맵(STEP_BATCH) · 턱이 섞인 맵(MIXED_BATCH).
       세 배치는 돌린 코드가 다르다 (본실험 결과.md 14 · 15 절).

값은 배치 폴더의 runs.csv (tools/run_batch.py 가 남긴다) 에서 읽는다. 기본 폴더는 MAIN_BATCH.
    막대   성공한 실행의 평균
    점     실행 하나하나 (성공한 것만) — 퍼짐과 따로 떨어진 실행이 보인다
    숫자   평균. 성공이 전부가 아니면 뒤에 (성공/전체) 를 붙인다
    no path  한 번도 성공하지 못한 칸 (0 으로 그리지 않는다)
에너지는 측정이 아니라 모델 값이다 — 플래너의 에너지 모델을 실제로 간 궤적에 적용했다
(src/drobot_experiments/drobot_experiments/executed_energy.py).
가로축은 0 에서 시작하는 선형 축이다. 0.5 Wh 대의 짧은 막대는 끝에 적은 숫자로 읽는다.
"""
from __future__ import annotations

import csv
import math
import statistics
import sys
from pathlib import Path

import fig_common as fc
from fig_common import C_AIR, C_FAIL, C_GROUND, C_PROP, C_SHORT, INK, INK2, plt

from matplotlib.ticker import MultipleLocator  # noqa: E402
from matplotlib.transforms import offset_copy  # noqa: E402

from map_lab import PLANNERS  # noqa: E402  ('rover_only', 'drone_only', 'shortest_hybrid', 'proposed')
from scenario_defs import MAIN_SET, MIXED_STEP_SET, PUBLIC_SET, PUBLIC_VARIANT_SET, STEP_LADDER, STEP_SET  # noqa: E402

MAIN_BATCH = fc.SIM_RESULTS / 'batch' / 'main_20261130'
STEP_BATCH = fc.SIM_RESULTS / 'batch' / 'step_20261130'
# 턱 그림에 놓는 맵 — 같은 방 · 같은 출발과 목표 · 같은 통로, 장애물 높이만 다르다 (낮은 것부터)
STEP_FAMILY = STEP_SET + ('scn_detour',)
MIXED_BATCH = fc.SIM_RESULTS / 'batch' / 'mixed_step_20261201'
# 섞은 맵 그림에 놓는 맵 — 장애물마다 맞는 방법이 달라 네 방식의 결과가 모두 갈린다
MIXED_FAMILY = ('scn_mixed_wide',) + MIXED_STEP_SET
LABEL = {'rover_only': 'rover only', 'drone_only': 'drone only', 'shortest_hybrid': 'shortest hybrid',
         'proposed': 'proposed'}
COLOR = {'rover_only': C_GROUND, 'drone_only': C_AIR, 'shortest_hybrid': C_SHORT, 'proposed': C_PROP}
NOTE = {'scn_open': 'open floor', 'scn_detour': 'low box, far side passage',
        'scn_blocked': 'low barricade, no passage', 'scn_mixed_wide': 'hurdle + barricade + box',
        'scn_loop': 'blocked corridor loop', 'scn_tall': 'tall wall, side passage'}
NOTE_STEP = {'scn_sill': '4 cm sill, far side passage', 'scn_curb': '10 cm curb, far side passage',
             'scn_detour': '0.5 m box, far side passage'}
NOTE_MIXED = {'scn_mixed_wide': NOTE['scn_mixed_wide'], 'scn_mixed_step': 'curb + sill + barricade'}
# 턱 높이 사다리 — 같은 자리 · 같은 깊이(0.2 m)에서 높이만 다르다. 단차 한계는 5 cm
LADDER_BATCH = fc.SIM_RESULTS / 'batch' / 'step_ladder_20261201'
NOTE_LADDER = {'scn_step_2cm': '2 cm sill', 'scn_step_3cm': '3 cm sill', 'scn_sill': '4 cm sill',
               'scn_step_5cm': '5 cm sill (the step limit)', 'scn_step_6cm': '6 cm curb (above the limit)',
               'scn_curb': '10 cm curb'}
# 공개 맵 — World Collection SC4 의 원본과 변형
PUBLIC_BATCH = fc.SIM_RESULTS / 'batch' / 'public_20261201'
PUBLIC_ALL = PUBLIC_SET + PUBLIC_VARIANT_SET              # 아홉 맵(원본 그대로) + SC4 의 변형
NOTE_PUBLIC = {'scn_wc_sc4': 'SC4 office strip', 'scn_wc_sc8': 'SC8 zigzag', 'scn_wc_sc2a': 'SC2a narrow passage',
               'scn_wc_sc3': 'SC3 dead-end comb', 'scn_wc_maze_perfect': 'F1 maze (perfect)',
               'scn_wc_maze_braid50': 'F1 maze (braid 50 %)', 'scn_wc_sc7a': 'SC7a clutter field (45 blocks)',
               'scn_wc_sc7b': 'SC7b clutter field (90 blocks)', 'scn_wc_rp2': 'RP2 industrial warehouse',
               'scn_wc_sc4_blocked': 'SC4 + door sills + barricade'}
# 아홉 맵을 한 장에 놓을 때의 순서 — 본실험 여섯, 턱 둘, 턱이 섞인 하나
ALL_MAPS = MAIN_SET + STEP_SET + MIXED_STEP_SET
NOTE_ALL = {**NOTE, **NOTE_STEP, **NOTE_MIXED}
GAP = 1.1                                                   # 맵 묶음 사이 간격 (막대 한 줄 = 1)
BAR = 0.62                                                  # 막대 두께 (줄 간격 = 1)
# (runs.csv 열, 축 이름, 숫자 형식, 눈금 간격)
MEASURES = (('total_energy_wh', 'Energy (Wh)', '{:.2f}', 4), ('duration_s', 'Travel time (s)', '{:.0f}', 50))


def load(batches, names=MAIN_SET) -> dict:
    """(맵, 방식) -> {'n': 실행 수, 'ok': 성공 수, 열 이름: [성공한 실행의 값들]}.

    batches 는 배치 폴더 하나 또는 여럿 — 맵마다 그 맵이 처음 나오는 배치에서 읽는다.
    """
    batches = [batches] if isinstance(batches, Path) else list(batches)
    tables = [list(csv.DictReader(open(b / 'runs.csv', newline=''))) for b in batches]
    cells = {}
    for name in names:
        rows = next((t for t in tables if any(r['world'] == name for r in t)), None)
        assert rows is not None, f'{[str(b) for b in batches]} 어디에도 {name} 실행이 없다'
        for p in PLANNERS:
            rs = [r for r in rows if r['world'] == name and r['planner'] == p]
            assert rs, f'{name} · {p} 실행이 없다'
            ok = [r for r in rs if r['result'] == 'succeeded']
            cell = {'n': len(rs), 'ok': len(ok)}
            for key, *_ in MEASURES:
                cell[key] = [float(r[key]) for r in ok]
            cells[(name, p)] = cell
    return cells


def row_y(g: int, i: int) -> float:
    return g * (len(PLANNERS) + GAP) + i


def report(cells: dict, batch, names=MAIN_SET) -> None:
    """그린 값을 글로 찍는다 (그림의 표 판)."""
    print(f'{batch} — 에너지 Wh / 시간 s, 성공한 실행의 평균 ± 표준편차 (성공/전체)')
    for name in names:
        for p in PLANNERS:
            c = cells[(name, p)]
            if not c['ok']:
                print(f"  {name:<15} {LABEL[p]:<16} 경로 없음 (0/{c['n']})")
                continue
            parts = []
            for key, _, fmt, _ in MEASURES:
                v = c[key]
                sd = statistics.stdev(v) if len(v) > 1 else 0.0
                parts.append(f'{statistics.mean(v):8.3f} ± {sd:6.3f}')
            print(f"  {name:<15} {LABEL[p]:<16} {' / '.join(parts)}  ({c['ok']}/{c['n']})")


def draw(cells: dict, names=MAIN_SET, note=NOTE):
    names = list(names)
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
        vmax = max(max(c[key]) for c in cells.values() if c['ok'])
        ax.set_xlim(0, step * math.ceil(1.12 * vmax / step))  # 가장 긴 막대 끝에 숫자가 들어갈 자리
        ax.set_ylim(n_rows - 0.2, -0.8)                      # 첫 맵이 맨 위
        ax.xaxis.set_major_locator(MultipleLocator(step))    # 막대마다 값을 적었으므로 눈금선은 긋지 않는다
        ax.set_yticks([])
        ax.set_xlabel(axis_name)
        px, _ = fc.data_per_point(ax)                        # 화면 1 pt 의 가로 데이터 길이
        mark = offset_copy(ax.transData, fig=fig, x=6.0, y=0.0, units='points')
        for g, name in enumerate(names):
            for i, p in enumerate(PLANNERS):
                c, y = cells[(name, p)], row_y(g, i)
                strong = p == 'proposed'
                if c['ok']:
                    vals = c[key]
                    mean = statistics.mean(vals)
                    fc.hbar(ax, y, mean, BAR, COLOR[p], zorder=3)
                    # 실행 하나하나 — 줄 가운데에 한 줄로. 겹친 점은 진해지고 따로 떨어진 실행은 혼자 보인다
                    ax.plot(vals, [y] * len(vals), ls='none', marker='o', ms=2.0, mfc=INK, mew=0, alpha=0.6,
                            zorder=5, clip_on=False)
                    # 숫자는 막대 끝 옆에. 점이 막대 끝을 조금 넘으면 그만큼 비켜 준다 (멀리 떨어진 점은 제외)
                    over = max(0.0, max(v for v in vals if (v - mean) / px <= 8.0) - mean) / px
                    text = fmt.format(mean) + (f" ({c['ok']}/{c['n']})" if c['ok'] < c['n'] else '')
                    ax.annotate(text, (mean, y), xytext=(3.5 + over, 0), textcoords='offset points',
                                ha='left', va='center', fontsize=6.5, color=INK if strong else INK2,
                                fontweight='bold' if strong else 'normal')
                else:                                        # 실패는 실패로 그린다 — 막대 없음, 표시와 글자
                    ax.plot([0], [y], marker='x', ms=4.2, mew=1.3, color=C_FAIL, transform=mark, clip_on=False,
                            zorder=4)
                    ax.annotate(f"no path (0/{c['n']})", (0, y), xytext=(11.5, 0), textcoords='offset points',
                                ha='left', va='center', fontsize=6.5, color=INK, fontstyle='italic')
                if col == 0:                                 # 줄 이름: 방식
                    ax.annotate(LABEL[p], (0, y), xycoords=('axes fraction', 'data'), xytext=(-5, 0),
                                textcoords='offset points', ha='right', va='center', fontsize=6.8,
                                color=INK if strong else INK2, fontweight='bold' if strong else 'normal')
            if col == 0:                                     # 묶음 이름: 맵
                mid = (row_y(g, 0) + row_y(g, len(PLANNERS) - 1)) / 2
                dx = -(left - 0.10) * 72.0
                ax.annotate(name, (0, mid - 0.55), xycoords=('axes fraction', 'data'), xytext=(dx, 0),
                            textcoords='offset points', ha='left', va='center', fontsize=7.4, fontweight='bold')
                ax.annotate(note[name], (0, mid + 0.55), xycoords=('axes fraction', 'data'), xytext=(dx, 0),
                            textcoords='offset points', ha='left', va='center', fontsize=6.5, color=INK2)
        fig.text((left + col * (pw + gap)) / W, (bottom + ph + 0.09) / H, f"({'ab'[col]}) {axis_name}",
                 fontsize=7.8, fontweight='bold', va='bottom')
    fig.text(0.10 / W, (bottom + ph + 0.09) / H, 'Scenario map', fontsize=6.8, color=INK2, va='bottom')
    fig.text((left - 0.07) / W, (bottom + ph + 0.09) / H, 'Planner', fontsize=6.8, color=INK2, va='bottom',
             ha='right')
    return fig


def main() -> None:
    if len(sys.argv) > 1 and sys.argv[1] == 'step':          # 장애물 높이만 다른 세 맵
        batches = [Path(sys.argv[2]) if len(sys.argv) > 2 else STEP_BATCH, MAIN_BATCH]
        cells = load(batches, STEP_FAMILY)
        report(cells, ' + '.join(b.name for b in batches), STEP_FAMILY)
        fc.save(draw(cells, STEP_FAMILY, NOTE_STEP), 'fig_step_experiment')
        return
    if len(sys.argv) > 1 and sys.argv[1] == 'ladder':        # 턱 높이만 다른 여섯 맵
        batches = [Path(sys.argv[2]) if len(sys.argv) > 2 else LADDER_BATCH, STEP_BATCH]
        cells = load(batches, STEP_LADDER)
        report(cells, ' + '.join(b.name for b in batches), STEP_LADDER)
        fc.save(draw(cells, STEP_LADDER, NOTE_LADDER), 'fig_ladder_experiment')
        return
    if len(sys.argv) > 1 and sys.argv[1] == 'public':        # 공개 맵의 원본과 변형
        batch = Path(sys.argv[2]) if len(sys.argv) > 2 else PUBLIC_BATCH
        with open(batch / 'runs.csv', newline='') as f:
            have = {r['world'] for r in csv.DictReader(f)}
        names = [n for n in PUBLIC_ALL if n in have]
        cells = load(batch, names)
        report(cells, batch.name, names)
        fc.save(draw(cells, names, NOTE_PUBLIC), 'fig_public_experiment')
        return
    if len(sys.argv) > 1 and sys.argv[1] == 'all':           # 실험 맵 아홉 개
        batches = [MAIN_BATCH, STEP_BATCH, MIXED_BATCH]
        cells = load(batches, ALL_MAPS)
        report(cells, ' + '.join(b.name for b in batches), ALL_MAPS)
        fc.save(draw(cells, ALL_MAPS, NOTE_ALL), 'fig_all_experiment')
        return
    if len(sys.argv) > 1 and sys.argv[1] == 'mixed':         # 장애물이 섞인 두 맵
        batches = [Path(sys.argv[2]) if len(sys.argv) > 2 else MIXED_BATCH, MAIN_BATCH]
        cells = load(batches, MIXED_FAMILY)
        report(cells, ' + '.join(b.name for b in batches), MIXED_FAMILY)
        fc.save(draw(cells, MIXED_FAMILY, NOTE_MIXED), 'fig_mixed_experiment')
        return
    batch = Path(sys.argv[1]) if len(sys.argv) > 1 else MAIN_BATCH
    stem = sys.argv[2] if len(sys.argv) > 2 else 'fig_main_experiment'
    cells = load(batch)
    report(cells, batch)
    fc.save(draw(cells), stem)


if __name__ == '__main__':
    main()
