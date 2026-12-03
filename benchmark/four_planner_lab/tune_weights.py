#!/usr/bin/env python3
"""가중치 튜닝 — 우회 길이 사다리 맵에서 에너지–시간 절충 곡선의 무릎점을 고른다.

상황: 장애물 하나(날아 넘는 거리 d_f)를 만나 '날아 넘기' 와 '추가로 L 미터 돌아가기' 중 고른다.
맵 20개: L = 5, 10, ..., 100 m (방 크기부터 건물 한 바퀴 규모까지).
가중치는 wS 를 고정하고 rho = wT / wE 하나만 움직인다 (wE + wT = 1 - wS).

각 rho 에서 플래너 규칙(L > L*(rho) 이면 비행)대로 20개 맵을 풀어 총 에너지·총 시간을 구한다.
rho 를 올릴수록 시간은 줄고 에너지는 는다. 그 곡선을 0~1 로 정규화해
  (1) 양 끝을 이은 직선에서 가장 먼 점 (무릎점)
  (2) 이상점 (에너지 최소, 시간 최소) 에 가장 가까운 점
두 기준으로 고른다.

    python3 tune_weights.py [지상 W] [비행 W] [wS] [결과 json] [--transform-time 초]

--transform-time: 변신 한 번의 시간 (이륙 앞 · 착륙 뒤에 하나씩, 시간에만 — 로터는 돌지 않는다).
    플래너의 energy_model.mode_switch.transform_time 과 같은 뜻 (estimated_v0 · v1 = 3.3 s, 2026-12-02).
    기본 0 은 그 값이 들어가기 전의 튜닝(0.39 / 0.20 / 0.41)과 같은 계산이다.
"""
from __future__ import annotations

import json
import math
import sys

T_TR = 0.0
if '--transform-time' in sys.argv:
    i = sys.argv.index('--transform-time')
    T_TR = float(sys.argv[i + 1])
    del sys.argv[i:i + 2]
P_G = float(sys.argv[1]) if len(sys.argv) > 1 else 29.0      # 지상 전체 전력 (W)
P_A = float(sys.argv[2]) if len(sys.argv) > 2 else 675.0     # 비행 전체 전력 (W)
W_S = float(sys.argv[3]) if len(sys.argv) > 3 else 0.2
V_G, V_A, T_TO, T_L, D_F, D = 0.3, 0.5, 5.0, 4.0, 1.1, 9.0
LADDER = list(range(5, 101, 5))

e_g, e_a = P_G / V_G, P_A / V_A                 # J/m
E_hop = P_A * (T_TO + T_L)                      # J — 변신 시간은 에너지에 넣지 않는다
T_hop = T_TO + T_L + 2 * T_TR                   # s — 이착륙 한 번 (변신 둘 포함)
r, H = e_a / e_g, E_hop / e_g


def lstar(rho: float, w_s: float = W_S) -> float:
    wE = (1 - w_s) / (1 + rho)
    wT = (1 - w_s) - wE
    c_g = wE + wT
    return (wE * H + 2 * w_s + wT * T_hop * V_G + (wE * r + wT * V_G / V_A - c_g) * D_F) / c_g


def totals(rho: float):
    ls = lstar(rho)
    E = T = 0.0
    hops = 0
    for L in LADDER:
        if L > ls:                               # 비행
            E += e_g * (D - D_F) + E_hop + e_a * D_F
            T += (D - D_F) / V_G + T_hop + D_F / V_A
            hops += 1
        else:                                    # 우회
            E += e_g * (D + L)
            T += (D + L) / V_G
    return E / 3600.0, T, hops, ls


print(f'추정 세트: 지상 {P_G:g} W ({e_g / 3600:.4f} Wh/m) · 비행 {P_A:g} W ({e_a / 3600:.3f} Wh/m) · 1 m 당 비 {r:.1f} · '
      f'이착륙 {E_hop / 3600:.2f} Wh = 주행 {H:.1f} m · 이착륙 시간 {T_hop:g} s (변신 {T_TR:g} s x 2) · wS = {W_S}')
rhos = [10 ** (-2 + 3.3 * i / 400) for i in range(401)]           # 0.01 ~ 20
pts = {}
for rho in rhos:
    E, T, hops, ls = totals(rho)
    pts.setdefault(hops, []).append((rho, E, T, ls))
front = [(h, v[0][1], v[0][2], v[0][0], v[-1][0]) for h, v in sorted(pts.items())]   # hops, E, T, rho_lo, rho_hi
Es, Ts = [f[1] for f in front], [f[2] for f in front]
En = [(e - min(Es)) / (max(Es) - min(Es)) for e in Es]
Tn = [(t - min(Ts)) / (max(Ts) - min(Ts)) for t in Ts]
# (1) 무릎점: 양 끝 (En[0],Tn[0]) - (En[-1],Tn[-1]) 직선에서 가장 먼 점
x0, y0, x1, y1 = En[0], Tn[0], En[-1], Tn[-1]
dist = [abs((y1 - y0) * x - (x1 - x0) * y + x1 * y0 - y1 * x0) / math.hypot(y1 - y0, x1 - x0) for x, y in zip(En, Tn)]
# (2) 이상점 (0,0) 에 가장 가까운 점
ideal = min(range(len(front)), key=lambda i: math.hypot(En[i], Tn[i]))
# 무릎점이 동률이면 이상점에 가까운 쪽. v1 세트는 비행 9 개와 10 개의 거리가 부동소수 오차만큼만
# 다르다 (2026-12-03 확인, 차이 1e-16). 예전에는 그 오차로 10 개가 골렸고, 변신 시간을 넣자 9 개가 골렸다.
d_max = max(dist)
knee = min((i for i in range(len(front)) if dist[i] >= d_max - 1e-9),
           key=lambda i: math.hypot(En[i], Tn[i]))
knee_tied = sum(1 for d in dist if d >= d_max - 1e-9) > 1

print(f"\n  {'비행 맵 수':>8} {'비행 시작 L':>10} {'총 E (Wh)':>10} {'총 T (s)':>9} {'wT/wE 구간':>16}   표시")
for i, (h, E, T, lo, hi) in enumerate(front):
    first = LADDER[len(LADDER) - h] if h else None
    tied = knee_tied and dist[i] >= d_max - 1e-9
    mark = ('← 무릎점' if i == knee else '← 무릎점 동률' if tied else '') + \
        (' ← 이상점 최근접' if i == ideal else '')
    print(f"  {h:>8} {('> %d m' % (first - 5)) if h else '없음':>10} {E:>10.2f} {T:>9.0f} {lo:>7.2f} ~ {hi:<6.2f}   {mark}")

out = {}
for tag, i in (('knee', knee), ('ideal', ideal)):
    h, E, T, lo, hi = front[i]
    rho = math.sqrt(lo * hi)
    wE = (1 - W_S) / (1 + rho)
    out[tag] = {'rho_lo': lo, 'rho_hi': hi, 'rho': rho, 'wE': wE, 'wS': W_S, 'wT': (1 - W_S) - wE, 'lstar': lstar(rho)}
    print(f"\n[{tag}] wT/wE 구간 {lo:.2f}~{hi:.2f} (기하 중앙 {rho:.2f}) -> wE {wE:.2f} / wS {W_S} / wT {(1 - W_S) - wE:.2f} · 손익분기 우회 L* {lstar(rho):.1f} m")
print('\n참고 — 지금 값 0.5/0.2/0.3 (wT/wE 0.6): L* = %.1f m' % lstar(0.6))
print('전환 가중치 영향: wS 0 -> L* %.1f m, wS 0.2 -> %.1f m, wS 0.4 -> %.1f m (wT/wE 는 무릎점 값)' % (
    lstar(out['knee']['rho'], 0.0), lstar(out['knee']['rho'], 0.2), lstar(out['knee']['rho'], 0.4)))
if len(sys.argv) > 4:
    json.dump({'P_G': P_G, 'P_A': P_A, 'front': front, **out}, open(sys.argv[4], 'w'))
