#!/usr/bin/env python3
"""그림 — 물리 비행 한 번의 높이와 로터 전력 (시간 축, 계획과 실행을 겹쳐).

    python3 benchmark/four_planner_lab/plot_flight_profile.py [기록 JSON] [그림 이름]
    -> documents/reports/figures/fig_flight_profile.{png,pdf}
    (기본 기록: 본실험 배치의 scn_blocked · 제안 방식 1 회차)

위   몸체 높이. 실선 = 실행 (odom 의 높이), 점선 = 계획의 비행 프로파일 (이륙 5 s 동안 고도까지, 0.5 m/s 로
     착륙점 위까지, 4 s 동안 바닥까지 — energy_params 의 값, mode_manager 의 flight_profile 과 같은 식).
아래 시뮬 로터 전력 (energy_logger air_source:=rotor_sim — 가상 로터 회전 속도로 계산한 전기 전력).
시간 0 은 로터가 돌기 시작한 때다. 계획 프로파일도 거기서 시작한다.

로터 전력은 시뮬 기체(2.7 kg, x500 급 모터 상수)의 값이다. 논문의 에너지(v1 추정)와 기준이 다르다 —
이 그림은 '비행이 실제로 어떻게 진행됐나' 를 보이는 것이고 전력의 크기를 주장하지 않는다.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import fig_common as fc
from fig_common import C_AIR, INK, INK2, plt

DEFAULT_RUN = fc.SIM_RESULTS / 'batch' / 'main_20261130' / 'runs' / 'scn_blocked__proposed__estimated_v1__r01_a1.json'
ROTOR_ON_W = 20.0
TAKEOFF_S, LANDING_S, SPEED = 5.0, 4.0, 0.5     # energy_params: mode_switch.takeoff_time · landing_time, air_mode.speed
GROUND_Z_DRONE = -0.11                          # 팔을 편 채 바닥에 있을 때 base_footprint 의 높이


def load(path: Path) -> dict:
    d = json.loads(path.read_text())
    od, ap = d['odom'], d.get('air_power') or []
    assert od and len(od[0]) >= 5, '높이가 없는 기록이다 (물리 비행 기록이 아니다)'
    on = [p[0] for p in ap if p[1] > ROTOR_ON_W]
    assert on, '로터 전력 기록이 없다 (energy_logger air_source:=rotor_sim 없이 돌았다)'
    # 첫 비행만 그린다 — 로터가 처음 켜져서 꺼질 때까지
    t0 = on[0]
    t1 = next((a[0] for a, b in zip(ap, ap[1:]) if a[0] > t0 and a[1] > ROTOR_ON_W and b[1] <= ROTOR_ON_W), on[-1])
    snap = (d.get('takeoff_plans') or [{}])[0].get('switches') or []
    up = next(s for s in snap if int(s['type']) == 0)
    down = next(s for s in snap if int(s['type']) != 0 and s['pair_id'] == up['pair_id'])
    return dict(world=d['world'], planner=d.get('planner'), t0=t0, t1=t1,
                z=[(o[0] - t0, o[4]) for o in od if t0 - 2.0 <= o[0] <= t1 + 3.0],
                p=[(q[0] - t0, q[1]) for q in ap if t0 - 2.0 <= q[0] <= t1 + 3.0],
                alt=float(up['altitude']), dist=math.dist((up['x'], up['y']), (down['x'], down['y'])))


def planned(run: dict) -> list[tuple[float, float]]:
    """계획의 비행 프로파일 — (시간, 높이) 꺾은선. 바닥은 팔을 편 자세의 높이로 맞춘다."""
    tc = run['dist'] / SPEED
    return [(0.0, GROUND_Z_DRONE), (TAKEOFF_S, run['alt']), (TAKEOFF_S + tc, run['alt']),
            (TAKEOFF_S + tc + LANDING_S, GROUND_Z_DRONE)]


def draw(run: dict):
    W, H = fc.COL1, 2.95
    fig = plt.figure(figsize=(W, H))
    left, right = 0.50, 0.10
    aw = W - left - right
    ax1 = fc.axes_in(fig, left, 1.62, aw, 0.92)
    ax2 = fc.axes_in(fig, left, 0.36, aw, 0.92, sharex=ax1)

    pl = planned(run)
    t_plan, t_exec = pl[-1][0], run['t1'] - run['t0']
    ax1.plot([t for t, _ in pl], [z for _, z in pl], color=INK2, lw=1.1, ls=(0, (3.0, 2.0)), zorder=3,
             label=f'planned ({t_plan:.1f} s)')
    ax1.plot([t for t, _ in run['z']], [z for _, z in run['z']], color=C_AIR, lw=1.6, zorder=4,
             label=f'flown ({t_exec:.1f} s)')
    ax1.axhline(0.0, color=fc.AXIS, lw=0.6, zorder=1)
    ax1.set_ylabel('height (m)')
    ax1.set_ylim(-0.2, run['alt'] + 0.25)
    ax1.grid(axis='y')
    ax1.legend(loc='lower left', ncol=2, handlelength=2.4, columnspacing=1.4, borderaxespad=0.0, borderpad=0.0,
               bbox_to_anchor=(0.0, 1.04))
    plt.setp(ax1.get_xticklabels(), visible=False)

    ax2.plot([t for t, _ in run['p']], [w for _, w in run['p']], color=C_AIR, lw=1.6, zorder=4)
    on = [w for _, w in run['p'] if w > ROTOR_ON_W]
    mean_w = sum(on) / len(on)
    ax2.set_ylabel('rotor power (W)')
    ax2.set_xlabel('time since rotors on (s)')
    ax2.set_ylim(0, max(on) * 1.18)
    ax2.grid(axis='y')
    ax2.text(t_exec / 2, mean_w * 0.5, f'simulated rotors, 2.7 kg airframe\nmean {mean_w:.0f} W while on',
             ha='center', va='center', fontsize=6.6, color=INK2)
    ax2.set_xlim(-2.0, max(t_exec, t_plan) + 3.0)
    fig.text(0.08 / W, (H - 0.05) / H, f"One flight segment, planned vs flown ({run['world']})", fontsize=7.4,
             fontweight='bold', va='top', color=INK)
    return fig


def main() -> None:
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_RUN
    stem = sys.argv[2] if len(sys.argv) > 2 else 'fig_flight_profile'
    run = load(path)
    on = [w for _, w in run['p'] if w > ROTOR_ON_W]
    print(f"{path.name}: {run['world']} · {run['planner']} · 계획 고도 {run['alt']:.2f} m · 이착륙점 사이 {run['dist']:.2f} m")
    print(f"  계획 {planned(run)[-1][0]:.1f} s · 로터가 돈 시간 {run['t1'] - run['t0']:.1f} s · "
          f"최고 높이 {max(z for _, z in run['z']):.2f} m · 로터 전력 평균 {sum(on) / len(on):.0f} W, 최대 {max(on):.0f} W")
    fc.save(draw(run), stem)


if __name__ == '__main__':
    main()
