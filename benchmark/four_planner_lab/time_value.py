#!/usr/bin/env python3
"""시간 1 초의 가치 λ (W) 로 비용 가중치를 정한다 — REQUIREMENTS_TRACE D-12.

왜
    무릎점 튜닝(tune_weights.py)은 구조적으로 '선택이 바뀔 수 있는 우회 구간' 의 가운데를 고른다
    (보고서 2 절). 근거로 약하다. 대신 '1 초를 아끼려고 에너지를 얼마까지 더 쓸 것인가' 를 임무로 정한다.

식
    C = wE·E/E_ref + wS·n + wT·T/T_ref,  E_ref = 주행 1 m 의 에너지, T_ref = 주행 1 m 의 시간.
    플래너가 'ΔT 초 아끼기' 와 'ΔE 더 쓰기' 를 같게 보는 조건: wE·ΔE/E_ref = wT·ΔT/T_ref
        λ = ΔE/ΔT = (wT/wE) · E_ref/T_ref = (wT/wE) · P_주행          (E_ref/T_ref = 주행 전력)
    그래서 λ 를 정하면 wT/wE = λ / P_주행. wS 는 0.2 로 둔다 (L* 에 영향이 거의 없다, 보고서 2 절).

출력
    λ 마다 가중치, 닫힌 식 L* (tune_weights 와 같은 식, 변신 시간 포함),
    실제 플래너 L* (국면 지도의 시간 가중치 줄 — benchmark/results/phase_20261202/weight.tsv, 변신 시간 넣기 전 코드).

    python3 benchmark/four_planner_lab/time_value.py [지상 W] [비행 W] [변신 s]
"""
import math
from pathlib import Path
import sys

_argv, sys.argv = sys.argv, sys.argv[:1]       # plot_phase_map 은 import 때 argv[1] 을 데이터 폴더로 읽는다
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plot_phase_map as pm  # noqa: E402
sys.argv = _argv
PHASE = pm.REPO / 'benchmark/results/phase_20261202'

P_G = float(sys.argv[1]) if len(sys.argv) > 1 else 33.0
P_A = float(sys.argv[2]) if len(sys.argv) > 2 else 1025.0
T_TR = float(sys.argv[3]) if len(sys.argv) > 3 else 3.3
W_S = 0.2
V_G, V_A, T_TO, T_L, D_F = 0.3, 0.5, 5.0, 4.0, 1.1      # tune_weights.py 와 같다

e_g, e_a = P_G / V_G, P_A / V_A                 # J/m
H = P_A * (T_TO + T_L) / e_g                    # 이착륙 에너지 = 주행 몇 m
T_HOP = T_TO + T_L + 2 * T_TR


def weights(lam):
    rho = lam / P_G
    w_e = (1 - W_S) / (1 + rho)
    return w_e, (1 - W_S) - w_e, rho


def lstar(rho):
    w_e = (1 - W_S) / (1 + rho)
    w_t = (1 - W_S) - w_e
    c_g = w_e + w_t
    c_air = w_e * e_a / e_g + w_t * V_G / V_A
    return (w_e * H + 2 * W_S + w_t * T_HOP * V_G + (c_air - c_g) * D_F) / c_g


def measured():
    """국면 지도의 시간 가중치 줄: [(wT/wE, 실제 L*)] — wE = 0.8 - wT."""
    rows = pm.ladder_rows(PHASE / 'weight.tsv', 'weight')
    out = []
    for w_t, b in sorted(pm.boundary(rows).items()):
        if b and not b[1]:                      # 외삽 · '처음부터 비행' 은 뺀다
            out.append((w_t / ((1 - W_S) - w_t), b[0]))
    return out


def flip_rho(extra, table):
    """실제 L* 가 extra (m) 가 되는 wT/wE — 그보다 크면 그 맵에서 난다."""
    for (r0, l0), (r1, l1) in zip(table, table[1:]):
        if l1 <= extra <= l0:
            t = (l0 - extra) / (l0 - l1)
            return math.exp(math.log(r0) + t * (math.log(r1) - math.log(r0)))
    return None


def interp(rho, table):
    for (r0, l0), (r1, l1) in zip(table, table[1:]):
        if r0 <= rho <= r1:
            t = (math.log(rho) - math.log(r0)) / (math.log(r1) - math.log(r0))
            return l0 + t * (l1 - l0)
    return None


CASES = [
    (0.0, '에너지만 — 시간은 공짜'),
    (10.0, ''),
    (25.0, '전자장비 상시 전력 — 1 초 더 켜져 있는 값'),
    (P_G, '주행 전력 — 시간 · 에너지를 주행 1 m 단위로 같게 본다 (중립)'),
    (34.7, '지금 가중치 0.39 / 0.41'),
    (50.0, ''),
    (100.0, ''),
    (300.0, ''),
    (P_A, '비행 전력 — 1 초 아끼는 데 비행 1 초 분까지 쓴다'),
]


def main():
    # 국면 지도는 주행 33 W · 비행 1025 W 에서 쟀다 — 다른 전력이면 실제 L* 는 비운다
    table = measured() if (P_G, P_A) == (33.0, 1025.0) else []
    print(f'주행 {P_G:g} W · 비행 {P_A:g} W · 이착륙 {T_HOP:g} s (변신 {T_TR:g} s x 2) · wS {W_S}')
    print(f'에너지만 볼 때 L* = {lstar(0.0):.1f} m\n')
    print(f"{'λ (W)':>8}  {'wT/wE':>6}  {'wE / wS / wT':>18}  {'닫힌 식 L*':>10}  {'실제 L*':>9}  뜻")
    for lam, note in CASES:
        w_e, w_t, rho = weights(lam)
        real = interp(rho, table) if rho > 0 else None
        real_s = f'{real:.0f} m' if real is not None else '-'
        print(f'{lam:>8.1f}  {rho:>6.2f}  {w_e:>6.2f} / {W_S:.2f} / {w_t:<4.2f}  '
              f'{lstar(rho):>8.1f} m  {real_s:>9}  {note}')
    print('\n맵이 지상 -> 비행으로 뒤집히는 λ (이보다 크면 난다)')
    for name, extra in (('scn_loop', 64.2), ('scn_wc_sc8_x15_low', 130.0)):
        rho = flip_rho(extra, table)
        if rho is not None:
            print(f'  {name:<20} 추가 우회 {extra:5.1f} m: λ 약 {rho * P_G:.0f} W (wT/wE {rho:.2f})')
        elif extra > lstar(0.0):
            print(f'  {name:<20} 추가 우회 {extra:5.1f} m: 시간이 공짜(λ = 0)여도 난다 — '
                  f'에너지만 볼 때 L* {lstar(0.0):.0f} m 보다 길다')
    if table:
        print('\n실제 L* 는 국면 지도(변신 시간 넣기 전 코드)의 시간 가중치 줄을 wT/wE 로 보간 — '
              f'잰 범위 wT/wE {table[0][0]:.2f}~{table[-1][0]:.2f}')


if __name__ == '__main__':
    main()
