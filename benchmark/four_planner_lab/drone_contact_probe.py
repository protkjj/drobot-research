#!/usr/bin/env python3
"""드론 only 의 벽 닿음 판정 — 계획한 공중 경로와 실제 궤적이 넘을 수 없는 장애물에 얼마나 가까웠나 (읽기만 한다).

    python3 -B benchmark/four_planner_lab/drone_contact_probe.py <배치 폴더> [<배치 폴더> ...]

배치 폴더는 runs/*.json 이 있는 곳이다 (benchmark/results/batch/<배치> 또는 백업의 drobot_final_20261203/<배치>).
판정은 main_experiment_tables.py 의 flight_contact 와 같다: 비행 중 몸체 중심에서 넘을 수 없는 장애물(맵 정의의 벽 · 상자 가운데
가장 높이 뜬 높이 - 0.2 m 보다 높은 것)까지의 최소 수평 거리가 BODY_RADIUS_M(0.30 m)보다 작거나, 순항 중 요가 이륙 방향에서
YAW_CONTACT_DEG(10°)보다 많이 돌면 닿음.

실행마다 찍는 것
    plan_min   계획(runs/*.json 의 plan, 고도 > 0.1 m 인 점을 0.05 m 간격으로 보간)이 장애물에 가장 가까웠던 거리
    exec_min   실제 궤적(odom, 떠 있는 표본)의 최소 거리 = flight_contact 의 거리
    그 자리    exec_min 표본에서 가장 가까운 계획 점의 장애물 거리 · 계획에서 벗어난 양 · 그 자리 계획의 꺾임(앞뒤 0.6 m 의 방향 차)
    yaw        순항 중 요 최대 (flight_contact)
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import main_experiment_tables as mt  # noqa: E402

ee, SCENARIOS, walls_of = mt.ee, mt.SCENARIOS, mt.walls_of


def box_dist(b, x, y) -> float:
    return math.hypot(max(b[0] - x, 0.0, x - b[1]), max(b[2] - y, 0.0, y - b[3]))


def tall_boxes(run: dict, air: list) -> list:
    s = SCENARIOS[run['world']]
    top = max(o[4] for o in air)
    return [b for b in walls_of(s) + list(s['boxes']) if b[4] > top - 0.2]


def polyline(run: dict) -> list:
    p = [(q[0], q[1]) for q in run['plan'] if q[2] > 0.1]
    pts = []
    for a, b in zip(p, p[1:]):
        n = max(1, int(math.dist(a, b) / 0.05))
        pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n)]
    return pts + p[-1:]


def turn_deg(pts, i, half=12) -> float:
    a, b, c = pts[max(i - half, 0)], pts[i], pts[min(i + half, len(pts) - 1)]
    h1, h2 = math.atan2(b[1] - a[1], b[0] - a[0]), math.atan2(c[1] - b[1], c[0] - b[0])
    return abs(math.degrees(math.atan2(math.sin(h2 - h1), math.cos(h2 - h1))))


def probe(path: Path):
    run = json.loads(path.read_text())
    if run.get('result') != 'succeeded' or run.get('world') not in SCENARIOS:
        return None
    wall_min, yaw = mt.flight_contact(run)
    if wall_min is None:
        return None
    air = [o for o in run['odom'] if o[4] > ee.AIRBORNE_Z_M]
    tall = tall_boxes(run, air)
    near = lambda x, y: min(box_dist(b, x, y) for b in tall)  # noqa: E731
    pts = polyline(run)
    plan_min = min(near(x, y) for x, y in pts)
    o = min(air, key=lambda q: near(q[1], q[2]))
    i = min(range(len(pts)), key=lambda k: math.dist(pts[k], (o[1], o[2])))
    return dict(name=path.stem.replace('__drone_only__estimated_v1', ''), plan_min=plan_min, exec_min=wall_min, yaw=yaw,
                at=(o[1], o[2]), plan_there=near(*pts[i]), off=math.dist(pts[i], (o[1], o[2])), turn=turn_deg(pts, i),
                hit_d=wall_min < mt.BODY_RADIUS_M, hit_y=yaw > mt.YAW_CONTACT_DEG)


def main() -> None:
    for batch in map(Path, sys.argv[1:]):
        res = [r for f in sorted((batch / 'runs').glob('*__drone_only__*.json')) if (r := probe(f))]
        print(f'== {batch.name}  (드론 only {len(res)} 회, 판정: 거리 < {mt.BODY_RADIUS_M} m 또는 요 > {mt.YAW_CONTACT_DEG}°)')
        for r in res:
            flag = ('거리' if r['hit_d'] else '') + ('+요' if r['hit_y'] else '')
            print(f"  {r['name']:44s} 계획 최소 {r['plan_min']:.3f}  실제 최소 {r['exec_min']:.3f} @({r['at'][0]:.2f},{r['at'][1]:.2f})"
                  f"  그 자리 계획 {r['plan_there']:.3f} · 벗어남 {r['off']:.3f} · 꺾임 {r['turn']:3.0f}°  요 {r['yaw']:4.1f}°  {flag}")
        d = sum(r['hit_d'] for r in res)
        y = sum(r['hit_y'] for r in res)
        u = sum(r['hit_d'] or r['hit_y'] for r in res)
        both = sum(r['hit_d'] and r['hit_y'] for r in res)
        print(f'  닿음: 거리만 {d - both} · 요만 {y - both} · 둘 다 {both} · 합 {u} / {len(res)}')


if __name__ == '__main__':
    main()
