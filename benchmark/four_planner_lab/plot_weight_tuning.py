#!/usr/bin/env python3
"""그림 2 — 가중치 튜닝. (a) 우회 길이 사다리 20개 맵의 에너지–시간 절충 곡선과 무릎점 (v1),
(b) 시간/에너지 가중치 비 wT/wE 에 따라 손익분기 우회 길이 L* 가 움직이는 모습.

    python3 benchmark/four_planner_lab/plot_weight_tuning.py
    -> documents/reports/figures/fig_weight_tuning.{png,pdf}

값은 전부 tune_weights.py 가 계산한 것이다. results/tune_v1.json (v1) · tune_main.json (v0) 에 적힌
인자로 그 스크립트를 그대로 다시 돌려 front · knee · rhos · lstar() 를 꺼내 쓰고,
다시 돌린 front · knee · ideal 이 저장된 JSON 과 같은지 실행할 때마다 확인한다.
"""
from __future__ import annotations

import json
import math

import numpy as np

import fig_common as fc
from fig_common import AXIS, C_AIR, C_GROUND, INK, INK2, plt

from matplotlib.ticker import FixedLocator, FuncFormatter, MultipleLocator, NullFormatter  # noqa: E402

V0_GRAY = '#8a8a8a'


def tune_case(tune_file: str):
    """tune_weights.py 를 저장된 실행과 같은 인자로 다시 돌린 모듈 (저장된 값과 같은지 확인한 것)."""
    saved = json.loads((fc.RESULTS / tune_file).read_text())
    m = fc.load_tune_weights(saved['P_G'], saved['P_A'], saved['knee']['wS'])
    assert len(m.front) == len(saved['front']), tune_file
    for a, b in zip(m.front, saved['front']):
        assert all(math.isclose(x, y, rel_tol=1e-9) for x, y in zip(a, b)), (tune_file, a, b)
    for tag in ('knee', 'ideal'):
        for k, v in saved[tag].items():
            assert math.isclose(m.out[tag][k], v, rel_tol=1e-9), (tune_file, tag, k)
    return m


def report(v1, v0) -> None:
    """그린 값을 글로 찍는다 (그림의 표 판)."""
    for name, m in (('v1', v1), ('v0', v0)):
        k = m.out['knee']
        print(f"[{name}] 지상 {m.P_G:g} W · 비행 {m.P_A:g} W · wS {m.W_S:g} · 곡선의 점 {len(m.front)}개 · "
              f"무릎점 = 비행 {m.front[m.knee][0]}개 맵, wT/wE {k['rho_lo']:.3f}~{k['rho_hi']:.3f} "
              f"(기하 중앙 {k['rho']:.4f}) -> L* {k['lstar']:.2f} m"
              + ('' if m.ideal == m.knee else f" · 이상점 최근접은 비행 {m.front[m.ideal][0]}개 맵"))
    print('  v1 곡선 (비행 맵 수, 총 에너지 Wh, 총 시간 s, wT/wE 구간):')
    for h, E, T, lo, hi in v1.front:
        print(f'    {h:>3} {E:8.3f} {T:8.1f}   {lo:.3f} ~ {hi:.3f}' + ('   <- 무릎점' if h == v1.front[v1.knee][0] else ''))
    print(f'  L*(wT/wE) v1: {v1.rhos[0]:g} -> {v1.lstar(v1.rhos[0]):.2f} m, {v1.rhos[-1]:.2f} -> '
          f'{v1.lstar(v1.rhos[-1]):.2f} m')


def draw(v1, v0):
    W, H = fc.COL2, 3.50
    side = 2.42                                              # (a) 는 정사각형 — 정규화한 좌표의 모양을 그대로 보이려고
    bottom = 0.44
    fig = plt.figure(figsize=(W, H))
    ax = fc.axes_in(fig, 0.62, bottom, side, side)
    bx_left = 0.62 + side + 0.80
    bx = fc.axes_in(fig, bx_left, bottom, W - bx_left - 0.16, side)
    n_maps = len(v1.LADDER)

    # ---------------- (a) 에너지–시간 절충 곡선 ----------------
    hops = [f[0] for f in v1.front]
    E = np.array([f[1] for f in v1.front])
    T = np.array([f[2] for f in v1.front])
    k = v1.knee
    pad = 0.08                                               # 정규화 좌표로 같은 여백 -> 축 상자가 정규화 평면과 닮은꼴
    ax.set_xlim(E.min() - pad * np.ptp(E), E.max() + pad * np.ptp(E))
    ax.set_ylim(T.min() - pad * np.ptp(T), T.max() + pad * np.ptp(T))
    ax.grid(True)
    ax.plot(E[[0, -1]], T[[0, -1]], color=AXIS, lw=0.9, zorder=1)                     # 양 끝을 이은 직선
    ax.plot(E, T, color=INK2, lw=1.0, zorder=2)
    ax.plot(E, T, 'o', ms=3.6, mfc=INK2, mec='white', mew=0.7, zorder=3)
    ax.plot(E[k], T[k], 'o', ms=10.5, mfc='none', mec=INK, mew=0.9, zorder=4)
    ax.plot(E[k], T[k], 'o', ms=6.0, mfc=INK, mec='white', mew=0.9, zorder=5)
    for i, h in enumerate(hops):                             # 비행한 맵 수: 5 단위와 양 끝만
        if i == k or not (h % 5 == 0 or i in (0, len(hops) - 1)):
            continue
        if i < k:
            ax.annotate(f'{h}', (E[i], T[i]), xytext=(-5, 0), textcoords='offset points', ha='right', va='center',
                        fontsize=6.8)
        else:
            ax.annotate(f'{h}', (E[i], T[i]), xytext=(0, -5), textcoords='offset points', ha='center', va='top',
                        fontsize=6.8)
    kn = v1.out['knee']
    last_driven = v1.LADDER[n_maps - hops[k] - 1]            # 지상으로 도는 가장 긴 우회
    # 두 기준(직선에서 가장 먼 점, 이상점에 가장 가까운 점)이 같은 점을 고르면 그것도 적는다
    also = ',\nalso nearest to the ideal corner' if v1.ideal == k else ''
    ax.annotate(f"knee: farthest from the chord{also}\n"
                f"$w_T/w_E$ = {kn['rho_lo']:.2f}–{kn['rho_hi']:.2f}\n"
                f"flies on {hops[k]} of {n_maps} maps\n(detours longer than {last_driven} m)",
                (E[k], T[k]), xytext=(0.985, 0.90), textcoords='axes fraction', ha='right', va='top',
                fontsize=6.8, linespacing=1.35,
                arrowprops=dict(arrowstyle='-', lw=0.6, color=INK2, shrinkA=2, shrinkB=6.5,
                                relpos=(0.0, 0.0)))
    ax.set_xlabel(f'Total energy over the {n_maps} maps (Wh)')
    ax.set_ylabel(f'Total travel time over the {n_maps} maps (s)')
    ax.xaxis.set_major_locator(MultipleLocator(10))
    ax.yaxis.set_major_locator(MultipleLocator(1000))
    head = (bottom + side) / H
    fig.text(0.62 / W, head + 0.31 / H, '(a) Energy–time trade-off, v1', fontsize=7.8, fontweight='bold',
             va='bottom')
    fig.text(0.62 / W, head + 0.06 / H,
             f"$w_T/w_E$ from {v1.rhos[0]:g} (top left) to {v1.rhos[-1]:.0f} (bottom right);\n"
             f"numbers: maps flown over, of {n_maps}",
             fontsize=6.8, color=INK2, va='bottom', linespacing=1.3)

    # ---------------- (b) L* 와 가중치 비 ----------------
    rho = np.array(v1.rhos)
    l1 = np.array([v1.lstar(r) for r in rho])
    l0 = np.array([v0.lstar(r) for r in v0.rhos])
    y_top = 10.0 * math.ceil((max(l1.max(), l0.max(), max(v1.LADDER)) + 3.0) / 10.0)
    bx.set_xscale('log')
    bx.set_xlim(rho[0], rho[-1])
    bx.set_ylim(0, y_top)
    bx.fill_between(rho, l1, y_top, color=C_AIR, alpha=0.13, lw=0, zorder=0)           # 곡선 위 = 비행
    bx.fill_between(rho, 0, l1, color=C_GROUND, alpha=0.11, lw=0, zorder=0)            # 곡선 아래 = 지상
    bx.axvspan(kn['rho_lo'], kn['rho_hi'], color=INK2, alpha=0.16, lw=0, zorder=1)     # 무릎점의 wT/wE 구간
    bx.plot(v0.rhos, l0, color=V0_GRAY, lw=1.1, zorder=2)
    bx.plot(rho, l1, color=INK, lw=2.0, zorder=3)
    ladder = np.array(v1.LADDER, dtype=float)
    flown = ladder > kn['lstar']
    assert int(flown.sum()) == hops[k]                       # 곡선 위에 있는 맵 수 = 무릎점의 비행 맵 수
    for sel, col in ((flown, C_AIR), (~flown, C_GROUND)):
        bx.plot(np.full(sel.sum(), kn['rho']), ladder[sel], 'o', ms=3.3, mfc=col, mec='white', mew=0.5, zorder=4)
    bx.plot(kn['rho'], kn['lstar'], marker='_', ms=11, mew=1.5, color=INK, zorder=5)
    bx.annotate(f"tuned: $w_T/w_E$ = {kn['rho']:.2f}\n$L^*$ = {kn['lstar']:.1f} m",
                (kn['rho'], kn['lstar']), xytext=(kn['rho'] * 0.62, 0.33 * y_top), ha='right', va='center',
                fontsize=6.8, linespacing=1.35,
                arrowprops=dict(arrowstyle='-', lw=0.6, color=INK2, shrinkA=2, shrinkB=5.5, relpos=(1.0, 0.75)))
    bx.text(kn['rho'] * 1.28, ladder.min(), f'the {n_maps} maps\n({ladder.min():g}–{ladder.max():g} m detours)',
            ha='left', va='center', fontsize=6.5, color=INK2, linespacing=1.3)
    bx.text(rho[0] * 1.18, v1.lstar(rho[0] * 1.18) + 0.022 * y_top, 'v1 (main)', ha='left', va='bottom',
            fontsize=6.8, fontweight='bold')
    bx.text(rho[0] * 1.18, v0.lstar(rho[0] * 1.18) - 0.028 * y_top, 'v0', ha='left', va='top', fontsize=6.8,
            color=INK2)
    bx.text(math.sqrt(kn['rho'] * rho[-1]) * 1.15, 0.80 * y_top, 'planner flies over', ha='center', va='center',
            fontsize=7.0)
    bx.text(math.sqrt(rho[0] * kn['rho']) * 0.55, 0.16 * y_top, 'planner drives around', ha='center',
            va='center', fontsize=7.0)
    bx.grid(axis='y')
    decades = [10.0 ** e for e in range(math.ceil(math.log10(rho[0]) - 1e-9), math.floor(math.log10(rho[-1])) + 1)]
    bx.xaxis.set_major_locator(FixedLocator(decades))
    bx.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f'{v:g}'))
    bx.xaxis.set_minor_formatter(NullFormatter())
    bx.yaxis.set_major_locator(MultipleLocator(20))
    bx.set_xlabel(f"Time-to-energy weight ratio $w_T/w_E$  (log scale; $w_S$ = {kn['wS']:g})")
    bx.set_ylabel('Extra detour length $L$ (m)')
    fig.text(bx_left / W, head + 0.31 / H, '(b) Break-even detour $L^*$ versus weight ratio', fontsize=7.8,
             fontweight='bold', va='bottom')
    fig.text(bx_left / W, head + 0.06 / H,
             'curve: detour length at which flying over starts to cost less;\n'
             'grey band: knee range of (a); dots: the maps at the tuned ratio',
             fontsize=6.8, color=INK2, va='bottom', linespacing=1.3)
    return fig


def main() -> None:
    v1, v0 = tune_case('tune_v1.json'), tune_case('tune_main.json')
    report(v1, v0)
    fc.save(draw(v1, v0), 'fig_weight_tuning')


if __name__ == '__main__':
    main()
