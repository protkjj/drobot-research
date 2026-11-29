#!/usr/bin/env python3
"""비행 손익분기 우회 길이 L* — 닫힌 식.

장애물(깊이 d_f 만큼 날아 넘는다)을 만났을 때
    날아 넘기   : 지상 (D - d_f) + 비행 d_f + 이착륙 1회
    돌아가기    : 지상 (D + L)
두 비용이 같아지는 추가 우회 길이 L 이 L* 다. L > L* 이면 비행이 싸다.

    C = wE * E / e_g + wS * n_switch + wT * T * v_g          (저장소 비용식, 지상 1 m 로 정규화)
    지상 1 m 비용   c_g   = wE + wT
    비행 1 m 비용   c_air = wE * (e_air / e_g) + wT * (v_g / v_air)
    이착륙 고정비   C_hop = wE * E_hop / e_g + 2 wS + wT * (t_to + t_ld) * v_g
    L* = (C_hop + (c_air - c_g) * d_f) / c_g

에너지만 볼 때(wE=1, wS=wT=0):  L*_E = (E_hop + (e_air - e_g) * d_f) / e_g
"""
from __future__ import annotations

W = dict(wE=0.5, wS=0.2, wT=0.3)
V_G, V_AIR, T_HOP = 0.3, 0.5, 9.0          # m/s, m/s, 이륙 5 s + 착륙 4 s


def lstar(e_g, e_air, e_hop, d_f, wE=0.5, wS=0.2, wT=0.3):
    c_g = wE + wT
    c_air = wE * e_air / e_g + wT * V_G / V_AIR
    c_hop = wE * e_hop / e_g + 2 * wS + wT * T_HOP * V_G
    return (c_hop + (c_air - c_g) * d_f) / c_g


def lstar_energy(e_g, e_air, e_hop, d_f):
    return (e_hop + (e_air - e_g) * d_f) / e_g


if __name__ == '__main__':
    # 1) 지금 두 세트 (높이 0.5 m 장애물, 고도 1.3 m: 이착륙 에너지에 고도 항 포함)
    print('지금 세트 — 장애물 높이 0.5 m (비행 고도 1.3 m)')
    print(f"  {'세트':<8} {'e_g':>6} {'e_air':>6} {'E_hop':>6} | L* (d_f = 1.1 / 2.1 / 4.1 m) | 에너지만 L*_E")
    for name, e_g, e_air, to, ld, alt in (('default', 0.5, 2.0, 5.0, 3.0, 2.0), ('derived', 0.5, 0.6, 0.5, 0.3, 0.4)):
        e_hop = to + ld + 2 * alt * 1.3
        ls = [lstar(e_g, e_air, e_hop, d) for d in (1.1, 2.1, 4.1)]
        le = [lstar_energy(e_g, e_air, e_hop, d) for d in (1.1, 2.1, 4.1)]
        print(f"  {name:<8} {e_g:>6.2f} {e_air:>6.2f} {e_hop:>6.2f} | " + ' / '.join(f'{x:5.1f}' for x in ls)
              + '              | ' + ' / '.join(f'{x:5.1f}' for x in le))

    # 2) 비율로 본 일반 표: r = 비행/주행 에너지 비(1 m 당), H = 이착륙 1회 에너지를 주행 거리로 환산 (m)
    print('\n일반 표 — L* (m), 날아 넘는 거리 d_f = 1.1 m, 가중치 0.5 / 0.2 / 0.3')
    ratios = [1.2, 2, 4, 6, 8, 12, 16]
    hops = [1.6, 5, 10, 16, 26, 50, 100]
    print('  H \\ r   ' + ''.join(f'{r:>8}' for r in ratios))
    for h in hops:
        print(f'  {h:>6}   ' + ''.join(f'{lstar(1.0, r, h, 1.1):>8.1f}' for r in ratios))
    print('  r = 비행 1 m 에너지 / 주행 1 m 에너지 · H = 이착륙 1회 에너지 / 주행 1 m 에너지 (m)')
    print('  참고: default 는 r = 4, H = 26.4 · derived 는 r = 1.2, H = 3.7 (높이 0.5 m 기준)')

    print('\n같은 표, 에너지만 (wE = 1)')
    print('  H \\ r   ' + ''.join(f'{r:>8}' for r in ratios))
    for h in hops:
        print(f'  {h:>6}   ' + ''.join(f'{lstar_energy(1.0, r, h, 1.1):>8.1f}' for r in ratios))

    # 3) 가중치에 따른 L* (default 세트)
    print('\n가중치에 따른 L* — default 세트, d_f = 1.1 m')
    for wE, wS, wT in ((0.7, 0.2, 0.1), (0.5, 0.2, 0.3), (0.3, 0.1, 0.6), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)):
        e_hop = 5.0 + 3.0 + 2 * 2.0 * 1.3
        if wE + wT == 0:
            continue
        print(f'  wE {wE} / wS {wS} / wT {wT}  ->  L* {lstar(0.5, 2.0, e_hop, 1.1, wE, wS, wT):6.1f} m')
