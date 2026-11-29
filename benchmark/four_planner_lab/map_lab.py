#!/usr/bin/env python3
"""map_lab — 네 방식을 같은 맵·같은 에너지 세트에서 비교한다 (저장소의 오프라인 벤치마크를 그대로 쓴다).

    rover_only        지상만 (Baseline 1, SMAC 2D 에 해당)          modal rover_detour
    drone_only        출발에서 이륙, 목표에서만 착륙 (Baseline 2)     modal drone_only
    shortest_hybrid   거리만 최적화, 장애물은 무조건 날아 넘음 (Baseline 3)
    proposed          에너지·전환·시간 비용 최소 (제안)              modal hybrid

shortest_hybrid 는 '거리만 세는 모델'로 경로를 찾은 뒤 실제 에너지 모델로 다시 값을 매긴다.
저장소 파일은 건드리지 않는다.
"""
from __future__ import annotations

import dataclasses
import math
import sys
from pathlib import Path

BENCH = Path(__file__).resolve().parents[1]          # benchmark/
sys.path.insert(0, str(BENCH))

import numpy as np  # noqa: E402

from cost.energy import EnergyModel  # noqa: E402
from envs.heightmap import HeightMap  # noqa: E402
from planners import smoothing  # noqa: E402
from planners.grid_search import astar  # noqa: E402
from planners.state_space import (AIR, GROUND, ROVER_MAX, _NEIGHBORS_8,  # noqa: E402
                                  ProblemSpec)

CFG = BENCH.parent / 'src/drobot_hybrid_planner/config'
WALL_H = 3.0
PLANNERS = ('rover_only', 'drone_only', 'shortest_hybrid', 'proposed')


class Spec(ProblemSpec):
    """휴리스틱 하한만 고친 ProblemSpec.

    원본은 지상 단가를 하한으로 쓴다. derived 처럼 비행 단가가 더 싼 세트에서는
    하한이 실제 비용을 넘어 A* 가 최적이 아니게 된다 — 가능한 수단 중 싼 쪽을 쓴다.
    """

    @property
    def _unit_cost_ground(self) -> float:
        m = self.model
        g = m.alpha * m.ground_wh_per_m + m.gamma / m.ground_speed
        a = m.alpha * m.air_wh_per_m + m.gamma / m.air_speed
        if self.modal == 'drone_only':
            return a
        return min(g, a) if self.allow_fly else g

    def _neighbors_3d(self, s: tuple):
        """drone_only 만 따로 만든다.

        원본은 착륙 조건이 `ground_ok and allow_ground` 인데 drone_only 는 allow_ground 가
        False 라 어디에도 내릴 수 없어 늘 '경로 없음' 이 된다. 여기서는 출발에서 이륙하고
        목표 칸에서만 내린다.
        """
        if self.modal != 'drone_only':
            yield from super()._neighbors_3d(s)
            return
        ix, iy, mode, level = s
        res = self.hm.resolution
        if mode == GROUND:
            for lv in range(len(self.air_levels)):
                if self.air_ok_at(ix, iy, lv):
                    yield (ix, iy, AIR, lv), self.model.takeoff(self.air_levels[lv])
            return
        z = self.air_levels[level]
        for dx, dy, k in _NEIGHBORS_8:
            nx_, ny_ = ix + dx, iy + dy
            if not self.air_ok_at(nx_, ny_, level):
                continue
            if dx != 0 and dy != 0 and not (self.air_ok_at(ix + dx, iy, level)
                                            and self.air_ok_at(ix, iy + dy, level)):
                continue
            clr = min(z - self.terrain(ix, iy), z - self.terrain(nx_, ny_))
            yield (nx_, ny_, AIR, level), self.model.air_move_horizontal(k * res, clearance=clr)
        gx, gy = self.hm.to_idx(*self.hm.goal)
        if (ix, iy) == (gx, gy) and self.terrain(ix, iy) <= ROVER_MAX + 1e-9:
            yield (ix, iy, GROUND, 0), self.model.landing(z)


def load_model(name: str) -> EnergyModel:
    f = {'default': 'energy_params.yaml', 'derived': 'energy_params_derived.yaml',
         'estimated_v0': 'energy_params_estimated_v0.yaml',
         'estimated_v1': 'energy_params_estimated_v1.yaml'}[name]
    return EnergyModel.from_yaml(CFG / f)


def distance_model(m: EnergyModel) -> EnergyModel:
    """거리만 세는 모델 — 지상·비행 1 m 가 같은 값, 이착륙은 사실상 공짜.

    아주 작은 값(1e-4)만 남겨 '갈 수 있으면 굴러가고, 낮게 난다' 로 동률을 깬다.
    """
    return dataclasses.replace(
        m, w_energy=1.0, w_switch=0.0, w_time=0.0,
        ground_wh_per_m=1.0, air_wh_per_m=1.0 + 1e-4,
        takeoff_wh=1e-4, landing_wh=1e-4, wh_per_altitude_m=1e-4,
        rover_climb_wh_per_m=0.0,      # 낮은 턱(<=0.15 m)을 밟는 데 거리 벌점을 주지 않는다
        ge_enabled=False)


def _flight_segments(path) -> list[float]:
    """경로의 비행 구간별 수평 길이 (m)."""
    segs, cur = [], None
    for a, b in zip(path, path[1:]):
        if a[3] == AIR and b[3] == AIR:
            cur = (cur or 0.0) + math.hypot(b[0] - a[0], b[1] - a[1])
        elif cur is not None:
            segs.append(cur)
            cur = None
    if cur is not None:
        segs.append(cur)
    return segs


def evaluate(hm: HeightMap, model: EnergyModel, planner: str, timeout: float = 120.0) -> dict:
    modal = {'rover_only': 'rover_detour', 'drone_only': 'drone_only',
             'shortest_hybrid': 'hybrid', 'proposed': 'hybrid'}[planner]
    true_spec = Spec(hm=hm, model=model, dims=3, modal=modal)
    if planner == 'shortest_hybrid':
        plan_spec = Spec(hm=hm, model=distance_model(model), dims=3, modal=modal)
    else:
        plan_spec = true_spec
    r = astar(plan_spec, timeout=timeout)
    if not r.found:
        return {'planner': planner, 'found': False, 'timed_out': r.timed_out}
    _, _, path = smoothing.smooth_result(plan_spec, r, is_grid=True)
    acc = smoothing.path_cost(true_spec, path)
    if acc is None:          # 다시 값을 못 매기면 격자 경로로
        path = smoothing.grid_path_to_xyz(plan_spec, r.path)
        acc = smoothing.path_cost(true_spec, path)
    segs = _flight_segments(path)
    return {
        'planner': planner, 'found': True,
        'E': acc.e_total, 'E_ground': acc.e_ground, 'E_air': acc.e_air, 'E_switch': acc.e_switch,
        'T': acc.time_s, 'dist': acc.dist_ground + acc.dist_air,
        'dist_ground': acc.dist_ground, 'dist_air': acc.dist_air,
        'n_switch': acc.n_switches, 'C': model.cost(acc),
        'max_flight_seg': max(segs) if segs else 0.0, 'n_flights': len(segs),
        'path': path,
    }


MAX_FLIGHT_SEG = 5.0     # 로봇 제약: 비행 한 구간 최대 거리 (m)


def evaluate_all(hm: HeightMap, model: EnergyModel, planners=PLANNERS) -> dict:
    """네 방식을 모두 돌린다.

    제안 방식은 '갈 수 있는 경로 중 C 가 가장 작은 것' 이다. 격자 A* 뒤의 스무딩이
    최적이 아니라서, 지상만 가는 경로나 최단거리 경로가 스무딩 뒤에 더 싸게 나올 때가 있다.
    그 경로들도 제안 방식이 갈 수 있는 경로이므로 후보에 넣고 최소를 고른다
    (저장소 modal_compare 의 상위집합 규칙과 같다). 전 구간 비행은 후보에 넣지 않는다 —
    로봇의 비행 한 구간 제약(5 m)을 넘기 때문이다.
    """
    out = {p: evaluate(hm, model, p) for p in planners}
    if 'proposed' in out:
        cands = [(k, out[k]) for k in ('proposed', 'rover_only', 'shortest_hybrid')
                 if k in out and out[k].get('found')
                 and out[k]['max_flight_seg'] <= MAX_FLIGHT_SEG + 1e-6]
        if cands:
            src, best = min(cands, key=lambda kv: kv[1]['C'])
            out['proposed'] = {**best, 'planner': 'proposed', 'picked_from': src}
        elif out['proposed'].get('found'):
            out['proposed']['picked_from'] = 'proposed(>5m)'
    return out


# ---------------------------------------------------------------------------
# 맵 만들기
# ---------------------------------------------------------------------------
def make_map(width: float, length: float, boxes, start, goal, res: float = 0.1,
             name: str = 'lab', wall: float = 0.1) -> HeightMap:
    """벽으로 둘러싼 방 + 상자들. boxes = [(x0, x1, y0, y1, h), ...] (m)."""
    nx, ny = int(round(width / res)), int(round(length / res))
    g = np.zeros((ny, nx), dtype=float)
    for (x0, x1, y0, y1, h) in boxes:
        ix0, ix1 = int(round(x0 / res)), int(round(x1 / res))
        iy0, iy1 = int(round(y0 / res)), int(round(y1 / res))
        g[iy0:iy1, ix0:ix1] = np.maximum(g[iy0:iy1, ix0:ix1], h)
    w = max(1, int(round(wall / res)))
    g[:w, :] = WALL_H
    g[-w:, :] = WALL_H
    g[:, :w] = WALL_H
    g[:, -w:] = WALL_H
    return HeightMap(grid=g, resolution=res, name=name, start=start, goal=goal)


def barrier_map(width: float, depth: float, h: float, gap: float = 1.0,
                xs: float = 2.0, length: float = 11.0, res: float = 0.1) -> HeightMap:
    """방 한가운데를 가로막는 상자 하나. 오른쪽 벽 옆에 폭 gap 의 통로만 남긴다 (gap=0 이면 막힘).

    출발 (xs, 1) -> 목표 (xs, length-1). 폭(width)을 키우면 통로가 멀어져 우회가 길어진다.
    """
    yc = length / 2
    x1 = width - 0.1 - gap
    return make_map(width, length, [(0.1, x1, yc - depth / 2, yc + depth / 2, h)],
                    start=(xs, 1.0), goal=(xs, length - 1.0), res=res,
                    name=f'barrier_w{width:g}_d{depth:g}_h{h:g}_g{gap:g}')


def fmt_row(name: str, r: dict) -> str:
    if not r.get('found'):
        return f'  {name:<16} 경로 없음'
    return (f"  {name:<16} E {r['E']:6.2f} Wh · T {r['T']:6.1f} s · 거리 {r['dist']:5.1f} m "
            f"(비행 {r['dist_air']:4.1f}) · 전환 {r['n_switch']} · C {r['C']:7.3f}"
            + (f" · 최장 비행 {r['max_flight_seg']:.1f} m" if r['n_flights'] else ''))


if __name__ == '__main__':
    # 자체 점검: 저장소의 base_map_h0.5 와 같은 배치 (6 x 11 m, 상자 x 0~4, y 4~7, 0.5 m)
    hm = make_map(6.0, 11.0, [(0.0, 4.0, 4.0, 7.0, 0.5)], start=(2.0, 1.0), goal=(2.0, 10.0),
                  name='like_base_map_h0.5')
    for setname in ('default', 'derived'):
        m = load_model(setname)
        print(f'[{setname}] 지상 {m.ground_wh_per_m} Wh/m @ {m.ground_speed} m/s · '
              f'비행 {m.air_wh_per_m} Wh/m @ {m.air_speed} m/s · 이륙 {m.takeoff_wh} · 착륙 {m.landing_wh} Wh')
        for p, r in evaluate_all(hm, m).items():
            print(fmt_row(p, r))
