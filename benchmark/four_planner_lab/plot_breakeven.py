#!/usr/bin/env python3
"""그림 1 — 손익분기 우회 길이. 장애물 하나를 '돌아가기' 와 '날아 넘기' 중 무엇으로 지나는가.

    python3 benchmark/four_planner_lab/plot_breakeven.py
    -> documents/reports/figures/fig_breakeven.{png,pdf}

선 (닫힌 식)
    tune_weights.py 를 results/tune_v1.json (v1) · tune_main.json (v0) 에 적힌 인자로 그대로 다시 돌려
    그 모듈의 상수(e_g, e_a, E_hop, D, D_F, 속도, 이착륙 시간)와 무릎점 가중치, lstar() 를 쓴다.
    맵 하나의 에너지·시간 식은 totals() 안의 두 줄을 옮긴 것이다. 옮긴 식으로 사다리 20개 맵의 합을
    다시 내어 totals() 와 같은지, 두 비용 선이 lstar 에서 만나는지 실행할 때마다 확인한다.
점 (플래너 탐색)
    장애물 하나짜리 맵에서 제안 방식이 실제로 찾은 경로의 비용 (sweep_barrier.py 의 계산).
    v1 은 results/barrier_tuned.json 을 읽는다. v0 는 저장된 결과가 없어 같은 맵에서 여기서 계산한다.
    플래너 모델에는 닫힌 식에 없는 고도 항이 있어 비행 경로의 값이 선보다 조금 크다 — 차이는 실행할 때 찍는다.
"""
from __future__ import annotations

import json
import math
import os
from multiprocessing import Pool

import numpy as np

import fig_common as fc
from fig_common import C_AIR, C_GROUND, INK, INK2, plt

from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Rectangle  # noqa: E402
from matplotlib.ticker import MultipleLocator  # noqa: E402

import breakeven_table  # noqa: E402
import map_lab  # noqa: E402
import sweep_barrier  # noqa: E402

# (에너지 세트, 그 세트로 tune_weights.py 를 돌린 기록, 그림에 쓸 이름)
SETS = (('estimated_v1', 'tune_v1.json', 'v1 (main robot)'),
        ('estimated_v0', 'tune_main.json', 'v0'))
DASH = (0, (3, 2))


def closed_form(setname: str, tune_file: str) -> dict:
    """tune_weights.py 의 모델로 '돌아가기' · '날아 넘기' 의 에너지·시간·비용과 손익분기 길이를 낸다."""
    saved = json.loads((fc.RESULTS / tune_file).read_text())
    m = fc.load_tune_weights(saved['P_G'], saved['P_A'], saved['knee']['wS'])
    knee = m.out['knee']
    for k, v in saved['knee'].items():                       # 다시 돌린 값 = 저장된 값
        assert math.isclose(knee[k], v, rel_tol=1e-9), (tune_file, k, knee[k], v)

    # 이 기록이 정말 그 에너지 세트의 것인가 — YAML 의 전력·속도·가중치(둘째 자리 반올림)와 맞춘다
    model = map_lab.load_model(setname)
    assert math.isclose(model.hover_power_w, m.P_A, rel_tol=1e-6), (setname, tune_file)
    assert math.isclose(model.ground_wh_per_m, m.e_g / 3600.0, rel_tol=2e-3), (setname, tune_file)
    assert math.isclose(model.air_wh_per_m, m.e_a / 3600.0, rel_tol=2e-3), (setname, tune_file)
    assert (model.ground_speed, model.air_speed, model.takeoff_s, model.landing_s) == (m.V_G, m.V_A, m.T_TO, m.T_L)
    wE, wS, wT = knee['wE'], knee['wS'], knee['wT']
    for a, b in ((model.w_energy, wE), (model.w_switch, wS), (model.w_time, wT)):
        assert abs(a - b) <= 0.005 + 1e-9, (setname, a, b)

    def cost(e_j, t_s, n_switch):                            # 저장소 비용식, 지상 1 m 로 정규화 (breakeven_table.py)
        return wE * e_j / m.e_g + wS * n_switch + wT * t_s * m.V_G

    def detour(L):                                           # 지상으로 D + L        (totals 의 '우회' 줄)
        e, t = m.e_g * (m.D + L), (m.D + L) / m.V_G
        return e / 3600.0, t, cost(e, t, 0)

    e = m.e_g * (m.D - m.D_F) + m.E_hop + m.e_a * m.D_F      # 지상 D - d_f, 이착륙, 비행 d_f  (totals 의 '비행' 줄)
    t = (m.D - m.D_F) / m.V_G + m.T_TO + m.T_L + m.D_F / m.V_A
    hop = (e / 3600.0, t, cost(e, t, 2))

    lstar = knee['lstar']
    l_energy = breakeven_table.lstar_energy(m.e_g, m.e_a, m.E_hop, m.D_F)     # 에너지만 볼 때의 손익분기
    # 확인: 옮긴 식의 20개 맵 합 = totals(), 비용 선은 lstar 에서, 에너지 선은 l_energy 에서 만난다
    E_sum, T_sum, _, ls = m.totals(knee['rho'])
    mine = [hop if L > ls else detour(L) for L in m.LADDER]
    assert math.isclose(ls, lstar, rel_tol=1e-12)
    assert math.isclose(sum(x[0] for x in mine), E_sum, rel_tol=1e-12)
    assert math.isclose(sum(x[1] for x in mine), T_sum, rel_tol=1e-12)
    assert math.isclose(detour(lstar)[2], hop[2], rel_tol=1e-9)
    assert math.isclose(breakeven_table.lstar(m.e_g, m.e_a, m.E_hop, m.D_F, wE, wS, wT), lstar, rel_tol=1e-9)
    assert math.isclose(detour(l_energy)[0], hop[0], rel_tol=1e-9)
    return dict(set=setname, m=m, wE=wE, wS=wS, wT=wT, detour=detour, hop=hop, lstar=lstar, l_energy=l_energy)


def planner_points(setname: str, case: dict) -> tuple[list[dict], str]:
    """장애물 하나짜리 맵에서 제안 방식이 고른 경로 — (추가 우회 L, 비용, 에너지, 시간, 비행 여부)."""
    rows = [r for r in json.loads((fc.RESULTS / 'barrier_tuned.json').read_text()) if r['gap'] > 0]
    mine = [r for r in rows if r['set'] == setname]
    source = 'results/barrier_tuned.json'
    if not mine:                                             # 저장된 결과가 없는 세트 -> 같은 맵에서 계산
        maps = sorted({(r['width'], r['depth'], r['h'], r['gap']) for r in rows})
        with Pool(min(len(maps), os.cpu_count() or 1)) as pool:
            mine = pool.map(sweep_barrier.job, [(setname, *mp) for mp in maps])
        source = 'sweep_barrier.job() 로 지금 계산 (barrier_tuned.json 과 같은 맵)'
    m, pts = case['m'], []
    for r in sorted(mine, key=lambda r: r['width']):
        hm = map_lab.barrier_map(r['width'], r['depth'], r['h'], gap=r['gap'])
        straight = math.dist(hm.start, hm.goal)
        p = r['proposed']
        flies = p['n_flights'] > 0
        # 닫힌 식과 같은 상황인가: 직선 거리 D, 날아 넘는 거리 d_f
        assert math.isclose(straight, m.D, abs_tol=1e-9), (straight, m.D)
        assert not flies or math.isclose(p['dist_air'], m.D_F, abs_tol=0.05), (p['dist_air'], m.D_F)
        pts.append(dict(width=r['width'], L=r['rover_only']['dist'] - straight, flies=flies,
                        C=p['C'], E=p['E'], T=p['T']))
    return pts, source


def build():
    cases = [closed_form(s, f) for s, f, _ in SETS]
    points = [planner_points(c['set'], c) for c in cases]
    return cases, points


def report(cases, points) -> None:
    """그린 값을 글로 찍는다 (그림의 표 판)."""
    for (setname, tune_file, _), c, (pts, source) in zip(SETS, cases, points):
        m, (he, ht, hc) = c['m'], c['hop']
        de, dt, dc = c['detour'](c['lstar'])
        print(f"[{setname}] {tune_file}: 지상 {m.P_G:g} W · 비행 {m.P_A:g} W · 가중치 "
              f"{c['wE']:.4f} / {c['wS']:g} / {c['wT']:.4f} · 직선 {m.D:g} m · 날아 넘는 거리 {m.D_F:g} m")
        print(f"  손익분기 L* {c['lstar']:.2f} m  (에너지만 보면 {c['l_energy']:.2f} m)")
        print(f"  날아 넘기       E {he:.4f} Wh · T {ht:.2f} s · C {hc:.3f}")
        print(f"  돌아가기 (L=L*) E {de:.4f} Wh · T {dt:.2f} s · C {dc:.3f}   -> L* 에서 비행으로 바꾸면 "
              f"E {he - de:+.3f} Wh, T {ht - dt:+.1f} s")
        print(f"  플래너 탐색 — {source}")
        for p in pts:
            ce, ct, cc = c['hop'] if p['flies'] else c['detour'](p['L'])
            print(f"    폭 {p['width']:>4g} m · 추가 우회 {p['L']:6.2f} m · {'비행' if p['flies'] else '지상'} · "
                  f"C {p['C']:7.3f} (닫힌 식 {cc:7.3f}) · E {p['E']:.4f} Wh ({ce:.4f}) · T {p['T']:6.2f} s ({ct:6.2f})")


def draw(cases, points):
    # 가로축 끝: 사다리의 가장 긴 우회와 에너지 손익분기가 모두 보이게 20 m 단위로 올림
    far = max(max(max(c['m'].LADDER), c['l_energy']) for c in cases)
    x_max = 20.0 * math.ceil((far + 5.0) / 20.0)
    W, H = fc.COL2, 5.05
    left, right, gap_c = 0.60, 0.17, 0.28
    bottom, gap_r, band_h, top_block = 0.42, 0.14, 0.15, 0.90
    pw = (W - left - right - gap_c) / 2
    ph = (H - bottom - top_block - 2 * gap_r) / 3
    fig = plt.figure(figsize=(W, H))

    ymax = [1.07 * max(c['detour'](x_max)[2] for c in cases),                       # 비용
            1.22 * max(max(c['detour'](x_max)[0], c['hop'][0]) for c in cases),     # 에너지 (위에 글자 자리)
            1.07 * max(c['detour'](x_max)[1] for c in cases)]                       # 시간
    ylabels = ['Planner cost $C$', 'Energy (Wh)', 'Travel time (s)']
    ysteps = [25, 1, 100]

    for col, ((_, _, title), c, (pts, _)) in enumerate(zip(SETS, cases, points)):
        m, lstar = c['m'], c['lstar']
        x0 = left + col * (pw + gap_c)
        x = np.unique(np.concatenate([np.linspace(0.0, x_max, 241), [lstar]]))
        det = c['detour'](x)                                  # (E, T, C) 배열
        series = [(det[2], c['hop'][2]), (det[0], c['hop'][0]), (det[1], c['hop'][1])]
        axes = []
        for row, (y_det, y_hop) in enumerate(series):
            ax = fc.axes_in(fig, x0, bottom + (2 - row) * (ph + gap_r), pw, ph)
            axes.append(ax)
            lo, hi = x <= lstar, x >= lstar
            y_hop = np.full_like(x, y_hop)
            ax.plot(x[lo], y_det[lo], color=C_GROUND, lw=2.0, zorder=3)              # 고른 쪽 = 굵은 실선
            ax.plot(x[hi], y_det[hi], color=C_GROUND, lw=1.0, ls=DASH, zorder=2)     # 안 고른 쪽 = 가는 점선
            ax.plot(x[lo], y_hop[lo], color=C_AIR, lw=1.0, ls=DASH, zorder=2)
            ax.plot(x[hi], y_hop[hi], color=C_AIR, lw=2.0, zorder=3)
            ax.axvline(lstar, color=INK2, lw=0.7, zorder=1)
            ax.set_xlim(0, x_max)
            ax.set_ylim(0, ymax[row])
            ax.xaxis.set_major_locator(MultipleLocator(20))
            ax.yaxis.set_major_locator(MultipleLocator(ysteps[row]))
            ax.grid(axis='y')
            ax.tick_params(labelbottom=(row == 2), labelleft=(col == 0))
            if col == 0:
                ax.set_ylabel(ylabels[row])
            if row == 2:
                ax.set_xlabel('Extra detour length $L$ (m)')
        a_cost, a_energy, a_time = axes

        # 비용: 손익분기 표시 + 플래너 탐색 결과
        a_cost.text(lstar - 2.0, 0.96 * ymax[0], f'break-even\n$L^*$ = {lstar:.1f} m', ha='right', va='top',
                    fontsize=6.8, linespacing=1.3)
        for p in pts:
            a_cost.plot(p['L'], p['C'], 'o', ms=4.4, mfc=C_AIR if p['flies'] else C_GROUND, mec='white',
                        mew=0.8, zorder=5)

        # 에너지·시간: L* 에서 비행으로 바꿀 때 달라지는 양
        e_det, t_det, _ = c['detour'](lstar)
        e_hop, t_hop, _ = c['hop']
        for ax, a, b in ((a_energy, e_det, e_hop), (a_time, t_det, t_hop)):
            ax.add_patch(FancyArrowPatch((lstar, a), (lstar, b), arrowstyle='-|>', mutation_scale=6.5,
                                         shrinkA=0, shrinkB=0, lw=0.9, color=INK, zorder=4))
        a_energy.text(lstar - 2.0, (e_det + e_hop) / 2, f'{e_hop - e_det:+.2f} Wh', ha='right', va='center',
                      fontsize=6.8)
        a_time.text(lstar + 2.5, (t_det + t_hop) / 2, f'{t_hop - t_det:+.0f} s'.replace('-', '−'),
                    ha='left', va='center', fontsize=6.8)
        # 에너지만 보면 두 선이 만나는 곳
        a_energy.plot(c['l_energy'], e_hop, 'o', ms=4.2, mfc='white', mec=INK, mew=0.9, zorder=6)
        a_energy.text(c['l_energy'] - 2.2, e_hop + 0.035 * ymax[1], f"equal energy\nat {c['l_energy']:.0f} m",
                      ha='right', va='bottom', fontsize=6.8, linespacing=1.3)

        # 축 위 띠: 플래너의 선택
        band = fc.axes_in(fig, x0, bottom + 3 * ph + 2 * gap_r + 0.04, pw, band_h)
        band.set_xlim(0, x_max)
        band.set_ylim(0, 1)
        band.axis('off')
        band.add_patch(Rectangle((0, 0), lstar, 1, fc=C_GROUND, ec='none'))
        band.add_patch(Rectangle((lstar, 0), x_max - lstar, 1, fc=C_AIR, ec='none'))
        band.axvline(lstar, color='white', lw=1.2)
        for xc, s in ((lstar / 2, 'planner drives around'), ((lstar + x_max) / 2, 'planner flies over')):
            band.text(xc, 0.46, s, color='white', ha='center', va='center', fontsize=6.4, fontweight='bold')

        y_head = (bottom + 3 * ph + 2 * gap_r + 0.04 + band_h) / H
        fig.text(x0 / W, y_head + 0.21 / H, title, fontsize=7.8, fontweight='bold', va='bottom')
        fig.text(x0 / W, y_head + 0.07 / H,
                 f"drive {m.P_G:g} W, fly {m.P_A:g} W  ·  $w_E$ / $w_S$ / $w_T$ = "
                 f"{c['wE']:.2f} / {c['wS']:.2f} / {c['wT']:.2f}",
                 fontsize=6.8, color=INK2, va='bottom')

    handles = [Line2D([], [], color=C_GROUND, lw=2.0), Line2D([], [], color=C_AIR, lw=2.0),
               Line2D([], [], color=INK2, lw=2.0), Line2D([], [], color=INK2, lw=1.0, ls=DASH),
               Line2D([], [], color=INK2, lw=0, marker='o', ms=4.4, mec='white', mew=0.8)]
    labels = ['drive around (detour)', 'fly over (one hop)', 'option the planner takes', 'option not taken',
              'planner search (A*)']
    fig.legend(handles, labels, loc='upper left', bbox_to_anchor=((left - 0.06) / W, 1.0 - 0.02 / H), ncol=5,
               handlelength=1.7, handletextpad=0.5, columnspacing=1.3, borderaxespad=0.0, borderpad=0.2)
    return fig


def main() -> None:
    cases, points = build()
    report(cases, points)
    fc.save(draw(cases, points), 'fig_breakeven')


if __name__ == '__main__':
    main()
