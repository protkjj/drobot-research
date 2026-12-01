#!/usr/bin/env python3
"""그림 4 — 상황별 맵 여섯 개와 Gazebo 에서 실제로 간 궤적 (위에서 본 그림, 축 단위 m, 가로세로 같은 축척).

    python3 benchmark/four_planner_lab/plot_scenario_maps.py
    -> documents/reports/figures/fig_scenario_maps.{png,pdf}     여섯 맵을 한 장에
       documents/reports/figures/fig_map_<맵>.{png,pdf}          맵마다 한 장

    python3 benchmark/four_planner_lab/plot_scenario_maps.py main [배치 폴더]
    -> documents/reports/figures/fig_main_maps.{png,pdf}         본실험 여섯 맵(MAIN_SET)을 한 장에
       documents/reports/figures/fig_map_<맵>.{png,pdf}          처음 여섯 맵에 없던 맵만 한 장씩

    python3 benchmark/four_planner_lab/plot_scenario_maps.py step [턱 배치 폴더]
    -> documents/reports/figures/fig_step_maps.{png,pdf}         같은 방에서 장애물 높이만 다른 세 맵
       (scn_sill 4 cm · scn_curb 10 cm · scn_detour 0.5 m) x 두 방식(제안 · 최단거리)의 1 회차 궤적.
       scn_detour 는 본실험 배치(MAIN_BATCH)의 기록을 쓴다.

    python3 benchmark/four_planner_lab/plot_scenario_maps.py mixed [섞은 맵 배치 폴더]
    -> documents/reports/figures/fig_mixed_maps.{png,pdf}        장애물이 섞인 두 맵
       (scn_mixed_wide · scn_mixed_step) x 두 방식(제안 · 최단거리)의 1 회차 궤적.
       scn_mixed_wide 는 본실험 배치(MAIN_BATCH)의 기록을 쓴다.

    python3 benchmark/four_planner_lab/plot_scenario_maps.py public [공개 맵 배치 폴더]
    -> documents/reports/figures/fig_public_variant_maps.{png,pdf}   공개 맵 SC4 의 원본과 변형
       (scn_wc_sc4 · scn_wc_sc4_blocked) x 두 방식(제안 · 최단거리)의 1 회차 궤적.
       벽이 많아 상자마다 높이를 적지 않는다 — 높이는 범례의 회색 농도로 읽는다.

    python3 benchmark/four_planner_lab/plot_scenario_maps.py public9 [공개 맵 배치 폴더] [방식]
    python3 benchmark/four_planner_lab/plot_scenario_maps.py public_variants [공개 맵 배치 폴더] [방식]
    -> documents/reports/figures/fig_public_maps.{png,pdf}       공개 맵 아홉 개(원본 그대로)를 한 장에 — 그 방식(기본 제안)의 1 회차 궤적.
       맵마다 크기가 달라 칸마다 축척이 다르다 (축 눈금이 m 다). 장애물은 '날아 넘을 수 있는 높이인가' 두 등급으로만 칠한다.

맵     scenario_defs.py 의 정의 그대로 — 둘레 벽, 장애물(회색 농도와 숫자 = 높이), 출발, 목표.
궤적   benchmark/results/sim_<맵>_estimated_v1.json 의 odom (제안 플래너, 맵마다 1회 실행).
       main 이면 배치 폴더(tools/run_batch.py 의 출력, 기본 MAIN_BATCH)의 제안 방식 1 회차 실행.
비행   운동학 재생 기록: mode_timeline 의 TAKING_OFF ~ GROUND 사이에서 odom 위치가 한 번에 뛰는 곳이다. 뛰기 직전
       표본이 이륙점, 직후 표본이 착륙점이고 그 사이는 기록된 위치가 없어 점선으로 잇는다.
       물리 비행 기록(odom 에 높이가 있다, 2026-11-30 부터): 같은 구간에서 높이가 AIRBORNE_Z 를 넘는 표본들이 비행이다.
       처음과 마지막 표본이 이륙점·착륙점이고, 그 사이는 실제로 난 경로를 점선으로 그린다.
       기록의 mode_switches 는 '마지막으로 받은 계획' 의 이착륙점이라 실제 비행과 다를 수 있어 쓰지 않는다
       (scn_blocked 는 목표 바로 앞의 0.2 m 짜리 계획이, scn_short_detour · scn_tall 은 실행되지 않은 계획이 들어 있다).
확대   궤적이 맵에 비해 아주 짧으면(scn_loop) 그 둘레를 키운 그림을 가장 큰 장애물 위에 같이 넣는다 (1 m 눈금자 포함).
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

import fig_common as fc
from fig_common import C_AIR, C_GROUND, INK, INK2, plt

from matplotlib import patheffects  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch, Rectangle  # noqa: E402
from matplotlib.ticker import MultipleLocator  # noqa: E402

from scenario_defs import (FIRST_SET, MAIN_SET, MIXED_STEP_SET, PUBLIC_ADDED, PUBLIC_LOWERED, PUBLIC_PAIR,  # noqa: E402
                           PUBLIC_SET, PUBLIC_VARIANT_SET, SCENARIOS, STEP_SET, WALL_T, walls_of)

SET = 'estimated_v1'
ORDER = ('scn_open', 'scn_short_detour', 'scn_blocked', 'scn_mixed', 'scn_tall', 'scn_loop')   # 그림에 놓는 순서
ORDER_MAIN = ('scn_open', 'scn_detour', 'scn_blocked', 'scn_mixed_wide', 'scn_tall', 'scn_loop')   # 본실험 맵
MAIN_BATCH = fc.SIM_RESULTS / 'batch' / 'main_20261130'
STEP_BATCH = fc.SIM_RESULTS / 'batch' / 'step_20261130'
# 턱 그림: 같은 방에서 장애물 높이만 다른 세 맵 (낮은 것부터) x 두 방식
STEP_FAMILY = STEP_SET + ('scn_detour',)
STEP_PLANNERS = (('proposed', 'proposed'), ('shortest_hybrid', 'shortest hybrid'))
PAD = 0.45                # 방 둘레에 두는 여백 (m)
JUMP_MIN = 0.5            # 이보다 크게 한 번에 뛰면 비행 (주행 표본 간격은 1 cm 안쪽)
AIRBORNE_Z = 0.05         # 물리 비행 기록에서 높이가 이보다 크면 떠 있는 것 (executed_energy.AIRBORNE_Z_M 과 같다)
DASH = (0, (2.4, 1.5))
ZOOM_IF, ZOOM_MAX = 0.4, 2.5   # 궤적의 가로 범위가 맵 너비의 이 비율보다 작으면 확대 그림을 넣는다 / 배율 상한
ZOOM_LINK = '#c9c9c9'     # 확대 그림과 원래 자리를 잇는 선 (어두운 장애물 위에 긋는다)
# 높이 등급별 회색 (낮음 -> 높음). 한 색상의 밝기 단계로 검사한 것: 단조, 단계 차 충분, 가장 밝은 것도 바탕과 2:1 이상
HEIGHT_GRAYS = ('#b0b0b0', '#7d7d7d', '#3d3d3d')
HEIGHTS = sorted({b[4] for n in FIRST_SET + MAIN_SET for b in walls_of(SCENARIOS[n]) + list(SCENARIOS[n]['boxes'])})
assert len(HEIGHTS) == len(HEIGHT_GRAYS), f'높이 등급이 {len(HEIGHTS)}개다 — HEIGHT_GRAYS 를 맞출 것'
GRAY = dict(zip(HEIGHTS, HEIGHT_GRAYS))
LABEL_INK = dict(zip(HEIGHTS, (INK, 'white', 'white')))     # 채운 색 위에 놓는 글자 색
# 턱 그림의 높이 등급 (0.04 · 0.1 · 0.5 · 3 m) — 같은 밝기 범위를 네 단계로 나눴다. 이 그림 안에서만 쓴다
STEP_HEIGHTS = sorted({b[4] for n in STEP_FAMILY for b in walls_of(SCENARIOS[n]) + list(SCENARIOS[n]['boxes'])})
STEP_HEIGHT_GRAYS = ('#b0b0b0', '#8a8a8a', '#646464', '#3d3d3d')
assert len(STEP_HEIGHTS) == len(STEP_HEIGHT_GRAYS), f'턱 그림의 높이 등급이 {len(STEP_HEIGHTS)}개다'
# 섞은 맵 그림: 장애물이 섞인 두 맵 x 두 방식. 높이 등급이 다섯(0.04 · 0.1 · 0.2 · 0.5 · 3 m)이라 같은 밝기 범위를
# 다섯 단계로 나눴다 (밝기 L* 72 · 61 · 49 · 38 · 26 — 단계 차 11 이상). 이 그림 안에서만 쓴다
MIXED_BATCH = fc.SIM_RESULTS / 'batch' / 'mixed_step_20261201'
MIXED_FAMILY = ('scn_mixed_wide',) + MIXED_STEP_SET
MIXED_HEIGHTS = sorted({b[4] for n in MIXED_FAMILY for b in walls_of(SCENARIOS[n]) + list(SCENARIOS[n]['boxes'])})
MIXED_HEIGHT_GRAYS = ('#b0b0b0', '#939393', '#757575', '#595959', '#3d3d3d')
assert len(MIXED_HEIGHTS) == len(MIXED_HEIGHT_GRAYS), f'섞은 맵 그림의 높이 등급이 {len(MIXED_HEIGHTS)}개다'
# 공개 맵 그림 (World Collection)
#   public   SC4 의 원본과 변형 x 두 방식. 높이 등급은 셋(0.04 · 0.5 · 2 m)이라 HEIGHT_GRAYS 를 그대로 쓴다
#   public9  아홉 맵을 한 장에 (제안 방식). 높이가 여섯 가지(1.2 ~ 4 m)인데 읽는 데 필요한 것은 '날아 넘을 수 있나' 라
#            두 등급으로만 칠한다 — NO_FLY_H 이하 / 초과
PUBLIC_BATCH = fc.SIM_RESULTS / 'batch' / 'public_20261201'
LADDER_BATCH = fc.SIM_RESULTS / 'batch' / 'step_ladder_20261201'     # 턱 높이 사다리의 네 맵
PUBLIC_HEIGHTS = sorted({b[4] for n in PUBLIC_PAIR for b in walls_of(SCENARIOS[n]) + list(SCENARIOS[n]['boxes'])})
assert len(PUBLIC_HEIGHTS) == len(HEIGHT_GRAYS), f'공개 맵 그림의 높이 등급이 {len(PUBLIC_HEIGHTS)}개다'
NO_FLY_H = 1.55           # 이보다 높으면 날아 넘지 못한다 (elevation_layer 의 fly_over_max)
#   public_variants  변형 일곱 개를 한 장에. 더한 상자(문턱 · 바리케이드)는 깊이가 0.2 m 라 이 축척에서 보이지 않는다 —
#                    테두리를 두르고 이름표로 가리킨다. 낮춘 선반(RP2)에는 새 높이를 적는다.
#                    높이 등급은 넷: 문턱 / 0.5 m (바리케이드 · 낮춘 선반) / 날아 넘을 수 있는 원본 상자 / 벽
ADDED_MAX_H = 1.0         # 변형에서 더하거나 낮춘 상자는 이보다 낮다 (원본의 상자는 모두 1.2 m 이상)
STEP_MAX_H = 0.05         # 이 높이까지는 밟고 지나간다 (플래너의 max_step_height)


def passage(size, box) -> float:
    """상자와 맞은편 벽 사이에 남는 통로 폭 (m). 0 이면 방을 끝까지 가로막는다."""
    _, _, y0, y1, _ = box
    return round(max(y0 - WALL_T, (size[1] - WALL_T) - y1, 0.0), 6)


def describe(name: str) -> str:
    """패널 제목에 붙이는 영어 설명. 숫자는 scenario_defs.py 에서 계산한다."""
    s = SCENARIOS[name]
    b = s['boxes']
    hh = [f'{x[4]:g} m' for x in b]
    gap = [passage(s['size'], x) for x in b]
    if name == 'scn_open':
        assert not b
        return 'open floor, no obstacle'
    if name in ('scn_short_detour', 'scn_detour'):
        assert gap[0] > 0
        return f'{hh[0]} box, {gap[0]:g} m side passage'
    if name == 'scn_blocked':
        assert gap[0] == 0
        return f'{hh[0]} barricade, no passage'
    if name in ('scn_mixed', 'scn_mixed_wide'):
        assert gap[0] > 0 and gap[1] == 0 and gap[2] > 0
        return f'{hh[0]} hurdle, {hh[1]} barricade, {hh[2]} box'
    if name == 'scn_tall':
        assert gap[0] > 0
        return f'{hh[0]} wall, {gap[0]:g} m side passage'
    if name == 'scn_loop':
        return f'corridor loop blocked by a {hh[1]} barricade'
    if name in STEP_SET:
        assert gap[0] > 0
        kind = 'sill' if name == 'scn_sill' else 'curb'
        return f'{b[0][4] * 100:g} cm {kind}, {gap[0]:g} m side passage'
    if name in MIXED_STEP_SET:                               # 단(통로 있음) · 그 통로의 문턱 · 막힌 바리케이드
        assert gap[0] > 0 and gap[2] == 0
        assert b[1][2] == b[0][3] and abs((s['size'][1] - WALL_T) - b[1][3]) < 1e-9, '문턱이 단의 통로를 채워야 한다'
        return f'{b[0][4] * 100:g} cm curb, {b[1][4] * 100:g} cm sill, {hh[2]} barricade'
    if name in PUBLIC_SET + PUBLIC_VARIANT_SET:              # 원본 그대로 / 문턱 · 바리케이드를 더한 것
        parts = [w for w in s['source'].split('_') if w not in ('kr', 'rb')]
        tall = sorted({x[4] for x in b if x[4] > NO_FLY_H})
        flyable = sorted({x[4] for x in b if 1.0 <= x[4] <= NO_FLY_H})
        walls = f'{tall[0]:g} m walls' if len(tall) == 1 else f'{tall[0]:g}–{tall[-1]:g} m walls'
        if flyable:
            walls += f', {flyable[0]:g} m blocks' if len(flyable) == 1 else f', {flyable[0]:g}–{flyable[-1]:g} m blocks'
        base = f"{parts[0]} {' '.join(parts[1:])}: {walls}"
        if name in PUBLIC_SET:
            return base
        sills = [x for x in PUBLIC_ADDED[name] if x[4] <= STEP_MAX_H]
        low = [x for x in PUBLIC_ADDED[name] if x[4] > STEP_MAX_H]
        lowered = PUBLIC_LOWERED[name]
        assert len({x[4] for x in sills}) == 1 and len(low) + (1 if lowered else 0) == 1
        where = f' in all {len(sills)} doors' if len(sills) > 1 else ''
        if lowered:                                          # 높이를 바꾼 변형 (RP2)
            return f'{parts[0]} + {len(lowered)} racks lowered to {lowered[0][4]:g} m + {sills[0][4] * 100:g} cm sill{where}'
        return f'{parts[0]} + {sills[0][4] * 100:g} cm sill{where} + {low[0][4]:g} m barricade'
    raise KeyError(name)


def flight_spans(od: np.ndarray, timeline) -> list[tuple[int, int]]:
    """비행 구간마다 표본 번호 (a, b) — odom[a] 가 이륙점, odom[b] 가 착륙점이다.

    운동학 재생 기록은 위치가 한 번에 뛰므로 b = a + 1 이고 그 사이에 기록된 위치가 없다.
    물리 비행 기록은 a .. b 가 떠 있던 표본들이라 실제로 난 경로가 그 안에 있다.
    """
    step = np.hypot(np.diff(od[:, 1]), np.diff(od[:, 2]))
    has_z = od.shape[1] >= 5
    spans = []
    for i, (t0, state) in enumerate(timeline):
        if state != 'TAKING_OFF':
            continue
        t1 = next((t for t, s in timeline[i + 1:] if s == 'GROUND'), od[-1, 0])
        inside = np.nonzero((od[:-1, 0] >= t0) & (od[1:, 0] <= t1))[0]
        up = inside[od[inside, 4] > AIRBORNE_Z] if has_z else inside[:0]
        if len(up):
            spans.append((int(up[0]), int(up[-1])))
        else:
            j = int(inside[np.argmax(step[inside])])
            spans.append((j, j + 1))
    # 확인: 한 번에 뛴 비행의 걸음만 크고, 그 밖의 걸음은 모두 작다
    jumps = [a for a, b in spans if b == a + 1]
    rest = np.delete(step, jumps)
    assert all(step[j] > JUMP_MIN for j in jumps) and rest.max() < JUMP_MIN, (spans, float(rest.max()))
    return spans


def path_length(xy: np.ndarray, deadband: float = 0.05) -> float:
    """떨림을 걸러 낸 경로 길이 (executed_energy.filtered_length 와 같은 식)."""
    total, anchor = 0.0, xy[0]
    for q in xy[1:]:
        d = float(math.dist(anchor, q))
        if d >= deadband:
            total, anchor = total + d, q
    return total + float(math.dist(anchor, xy[-1]))


def load_run(name: str, path=None) -> dict:
    """맵 하나의 실행 기록. path 를 안 주면 benchmark/results/sim_<맵>_<세트>.json."""
    d = json.loads((path or fc.SIM_RESULTS / f'sim_{name}_{SET}.json').read_text())
    assert d['world'] == name, (d['world'], name)
    od = np.array(d['odom'], dtype=float)                   # t, x, y, yaw (, z)
    flights = flight_spans(od, d['mode_timeline'])
    hops = [path_length(od[a:b + 1, 1:3]) for a, b in flights]
    return dict(name=name, odom=od, flights=flights, hops=hops, result=d['result'], duration=d['duration_s'],
                goal=tuple(d['goal']))


def first_run(batch: Path, name: str, planner: str) -> Path:
    """배치에서 그 맵 · 방식의 1 회차 기록 파일. 기동 실패로 다시 돌린 실행은 파일 이름 끝이 _a2 · _a3 이라 runs.csv 에서 찾는다."""
    with open(batch / 'runs.csv', newline='') as f:
        rows = [r for r in csv.DictReader(f)
                if r['world'] == name and r['planner'] == planner and r['energy'] == SET and int(r['repeat']) == 1]
    assert len(rows) == 1, f'{batch} 에 {name} · {planner} 1 회차가 {len(rows)} 건이다'
    return batch / 'runs' / rows[0]['json'].strip()


def keepout_points(run: dict) -> np.ndarray:
    """글자가 피해야 할 점: 궤적(비행 구간은 촘촘히 채움), 출발, 목표."""
    s, od = SCENARIOS[run['name']], run['odom']
    pts = [od[::5, 1:3], np.array([s['start'], s['goal']], dtype=float)]
    pts += [np.linspace(od[a, 1:3], od[b, 1:3], 40) if b == a + 1 else od[a:b + 1:5, 1:3]
            for a, b in run['flights']]
    return np.vstack(pts)


def rect_points(x0, x1, y0, y1, step=0.3) -> np.ndarray:
    """사각형 안을 채우는 점 (글자가 그 자리를 피하게 할 때 쓴다)."""
    nx, ny = int(math.ceil((x1 - x0) / step)) + 1, int(math.ceil((y1 - y0) / step)) + 1
    gx, gy = np.meshgrid(np.linspace(x0, x1, nx), np.linspace(y0, y1, ny))      # 가장자리를 넘지 않게
    return np.column_stack([gx.ravel(), gy.ravel()])


def _clearance_pt(cx, cy, w, h, pts, px, py) -> float:
    """상자(중심 cx, cy · 크기 w, h)에서 점들까지의 가장 짧은 거리 (pt)."""
    dx = np.maximum(np.abs(pts[:, 0] - cx) - w / 2, 0.0) / px
    dy = np.maximum(np.abs(pts[:, 1] - cy) - h / 2, 0.0) / py
    return float(np.hypot(dx, dy).min())


def label_height(ax, box, others, keepout: np.ndarray, x_room, fs: float, y_room=None) -> None:
    """장애물에 높이를 적는다. 안에 들어가면 안에(가로, 안 되면 세로), 안 들어가면 바로 옆에 둔다.

    들어갈 수 있는 자리 가운데 keepout 점들에서 충분히 떨어진 곳을 고르고, 그중 장애물 가운데에 가까운 곳을 쓴다.
    그런 자리가 없고 y_room 을 받았으면 (궤적이 작은 장애물의 양옆을 다 지날 때) 옆으로 더 떨어진 자리에 적고
    가는 선으로 잇는다.
    """
    x0, x1, y0, y1, hgt = box
    text = f'{hgt:g} m'
    px, py = fc.data_per_point(ax)
    tw, th, m = 0.60 * fs * len(text), 1.05 * fs, 1.6       # 글자 상자와 여백 (pt)
    wd, hd = (tw + 2 * m) * px, (th + 2 * m) * py           # 가로로 쓸 때의 크기 (m)
    wr, hr = (th + 2 * m) * px, (tw + 2 * m) * py           # 세로로 쓸 때

    def span(lo, hi, size, n):
        lo, hi = lo + size / 2, hi - size / 2
        return list(np.linspace(lo, hi, n)) if hi > lo else ([(lo + hi) / 2] if hi > lo - 1e-9 else [])

    cands = [(0, cx, cy, wd, hd, 0) for cx in span(x0, x1, wd, 9) for cy in span(y0, y1, hd, 15)]
    cands += [(0, cx, cy, wr, hr, 90) for cx in span(x0, x1, wr, 3) for cy in span(y0, y1, hr, 15)]
    gap = 2.0 * px
    for cx in (x0 - gap - wd / 2, x1 + gap + wd / 2):       # 옆에 가로로
        for cy in span(y0, y1, hd, 15):
            free = (x_room[0] <= cx - wd / 2 and cx + wd / 2 <= x_room[1]
                    and all(cx + wd / 2 <= o[0] or cx - wd / 2 >= o[1] or cy + hd / 2 <= o[2] or cy - hd / 2 >= o[3]
                            for o in others))
            if free:
                cands.append((1, cx, cy, wd, hd, 0))
    assert cands, f'높이 글자를 둘 자리가 없다: {box}'
    scored = [(c, _clearance_pt(c[1], c[2], c[3], c[4], keepout, px, py)) for c in cands]
    mid = ((x0 + x1) / 2, (y0 + y1) / 2)
    ok = [c for c, d in scored if d >= 5.0]
    far = []
    if not ok and y_room is not None:                        # 떨어진 자리 (가로 글자) — 방 안, 다른 장애물 밖, 궤적 밖
        for side in (-1, 1):
            near = x0 - gap - wd / 2 if side < 0 else x1 + gap + wd / 2
            for k in range(1, 13):
                cx = near + side * 0.4 * k
                for cy in span(max(y0 - 2.0, y_room[0]), min(y1 + 2.0, y_room[1]), hd, 11):
                    free = (x_room[0] <= cx - wd / 2 and cx + wd / 2 <= x_room[1]
                            and all(cx + wd / 2 <= o[0] or cx - wd / 2 >= o[1] or cy + hd / 2 <= o[2]
                                    or cy - hd / 2 >= o[3] for o in others))
                    if free and _clearance_pt(cx, cy, wd, hd, keepout, px, py) >= 5.0:
                        far.append((2, cx, cy, wd, hd, 0))
    if ok:
        kind, cx, cy, _, _, rot = min(ok, key=lambda c: (c[0], math.hypot((c[1] - mid[0]) / px, (c[2] - mid[1]) / py)))
    elif far:
        kind, cx, cy, _, _, rot = min(far, key=lambda c: math.hypot((c[1] - mid[0]) / px, (c[2] - mid[1]) / py))
        # 이음선: 글자 상자의 장애물 쪽 변에서 장애물의 가까운 변으로. 장애물 변 위의 닿는 점은 궤적에서 가장 먼 곳
        lx = cx + wd / 2 - m * px if cx < x0 else cx - wd / 2 + m * px
        bx = x0 if cx < x0 else x1

        def seg_clear(by, ly):
            pts = np.column_stack([np.linspace(lx, bx, 12), np.linspace(ly, by, 12)])
            d = np.hypot((pts[:, None, 0] - keepout[None, :, 0]) / px, (pts[:, None, 1] - keepout[None, :, 1]) / py)
            return float(d.min())
        ends = [(by, ly) for by in np.linspace(y0 + 0.05, y1 - 0.05, 7)
                for ly in np.linspace(cy - hd / 2 + m * py, cy + hd / 2 - m * py, 5)]
        by, ly = max(ends, key=lambda e: (round(seg_clear(*e), 1), -abs(e[0] - e[1])))
        ax.plot([lx, bx], [ly, by], color=INK2, lw=0.5, solid_capstyle='butt', zorder=6)
    else:
        kind, cx, cy, _, _, rot = max(scored, key=lambda cd: cd[1])[0]
    ax.text(cx, cy, text, ha='center', va='center', rotation=rot, fontsize=fs,
            color=LABEL_INK[hgt] if kind == 0 else INK, zorder=7)


def draw_scene(ax, run: dict) -> None:
    """벽 · 장애물 · 궤적 · 출발 · 목표를 그린다 (축 범위와 글자는 부르는 쪽에서 정한다)."""
    s, od = SCENARIOS[run['name']], run['odom']
    for x0, x1, y0, y1, hgt in walls_of(s) + list(s['boxes']):
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=GRAY[hgt], ec='none', zorder=2))
    # 궤적: 비행 구간에서 끊어 주행 구간만 실선으로
    halo = [patheffects.Stroke(linewidth=3.0, foreground='white'), patheffects.Normal()]
    starts = [0] + [b for _, b in run['flights']]
    ends = [a + 1 for a, _ in run['flights']] + [len(od)]
    for a, b in zip(starts, ends):
        ax.plot(od[a:b, 1], od[a:b, 2], color=C_GROUND, lw=1.5, zorder=5, path_effects=halo,
                solid_joinstyle='round', gid='driven')
    for a, b in run['flights']:
        (xa, ya), (xb, yb) = od[a, 1:3], od[b, 1:3]
        # 한 번에 뛴 기록은 두 점을 잇고, 실제로 난 기록은 난 경로를 그린다
        ax.plot(od[a:b + 1, 1], od[a:b + 1, 2], color=C_AIR, lw=1.6, ls=DASH, zorder=6, gid='flown')
        ax.plot(xa, ya, marker='^', ms=5.4, mfc=C_AIR, mec='white', mew=0.7, zorder=8, gid='takeoff')
        ax.plot(xb, yb, marker='v', ms=5.4, mfc=C_AIR, mec='white', mew=0.7, zorder=8, gid='landing')
    ax.plot(*s['start'], marker='s', ms=4.6, mfc='white', mec=INK, mew=0.9, zorder=9, gid='start')
    ax.plot(*s['goal'], marker='*', ms=8.0, mfc='white', mec=INK, mew=0.8, zorder=9, gid='goal')


def zoom_window(run: dict):
    """궤적이 맵에 비해 아주 짧으면 키워 보일 창 (x0, x1, y0, y1), 아니면 None."""
    s, od = SCENARIOS[run['name']], run['odom']
    w, h = s['size']
    xs = np.concatenate([od[:, 1], [s['start'][0], s['goal'][0]]])
    ys = np.concatenate([od[:, 2], [s['start'][1], s['goal'][1]]])
    if np.ptp(xs) > ZOOM_IF * w:
        return None
    mx, my = 1.2, 1.6                                        # 궤적 둘레에 더 보이는 폭 (m)
    return (max(xs.min() - mx, 0.0), min(xs.max() + mx, w), max(ys.min() - my, 0.0), min(ys.max() + my, h))


def add_zoom(ax, run: dict, win, keepout: np.ndarray, fs: float):
    """창(win)을 키운 그림을 가장 큰 장애물 위에 놓는다. 키운 그림이 차지한 자리 (x0, x1, y0, y1) 를 돌려준다."""
    fig = ax.figure
    wx0, wx1, wy0, wy1 = win
    boxes = SCENARIOS[run['name']]['boxes']
    host = max(boxes, key=lambda b: (b[1] - b[0]) * (b[3] - b[2]))
    m = 0.9                                                  # 장애물 가장자리에서 띄우는 거리 (m)
    mag = min(ZOOM_MAX, (host[1] - host[0] - 2 * m) / (wx1 - wx0), (host[3] - host[2] - 3 * m) / (wy1 - wy0))
    assert mag > 1.3, f"{run['name']}: 확대 그림을 놓을 자리가 모자라다 (배율 {mag:.2f})"
    iw, ih = (wx1 - wx0) * mag, (wy1 - wy0) * mag
    ix0 = min(max((wx0 + wx1) / 2 - iw / 2, host[0] + m), host[1] - m - iw)
    below = (wy0 + wy1) / 2 < (host[2] + host[3]) / 2        # 창이 장애물 아래쪽에 있다 -> 그쪽 가장자리에 붙인다
    iy0 = host[2] + 1.2 * m if below else host[3] - 1.2 * m - ih
    (fx0, fy0), (fx1, fy1) = fig.transFigure.inverted().transform(
        ax.transData.transform([(ix0, iy0), (ix0 + iw, iy0 + ih)]))
    iax = fig.add_axes([fx0, fy0, fx1 - fx0, fy1 - fy0], zorder=ax.get_zorder() + 1)
    iax.set_xlim(wx0, wx1)
    iax.set_ylim(wy0, wy1)
    iax.set_aspect('equal')
    iax.set_xticks([])
    iax.set_yticks([])
    for sp in iax.spines.values():
        sp.set_visible(True)
        sp.set_color(ZOOM_LINK)
        sp.set_linewidth(0.8)
    draw_scene(iax, run)
    for i, b in enumerate(boxes):                            # 창 안에 있는 장애물의 높이는 키운 그림에 적는다
        if in_window(b, win):
            clipped = (max(b[0], wx0), min(b[1], wx1), max(b[2], wy0), min(b[3], wy1), b[4])
            label_height(iax, clipped, [o[:4] for k, o in enumerate(boxes) if k != i], keepout, (wx0, wx1), fs)
    # 눈금자: 네 구석 가운데 궤적에서 가장 먼 곳
    bar, px, py = 1.0, *fc.data_per_point(iax)
    corners = [(x, y) for x in (wx0 + 5 * px, wx1 - 5 * px - bar) for y in (wy0 + 6 * py, wy1 - 15 * py)]
    bx, by = max(corners, key=lambda c: _clearance_pt(c[0] + bar / 2, c[1] + 4 * py, bar, 10 * py, keepout, px, py))
    iax.plot([bx, bx + bar], [by, by], color=INK, lw=1.2, solid_capstyle='butt', zorder=9)
    iax.text(bx + bar / 2, by + 1.5 * py, f'{bar:g} m', ha='center', va='bottom', fontsize=fs - 0.3, zorder=9)
    # 원래 자리 표시와 이음선
    ax.add_patch(Rectangle((wx0, wy0), wx1 - wx0, wy1 - wy0, fc='none', ec=INK2, lw=0.6, zorder=9))
    src_y, dst_y = (wy1, iy0) if below else (wy0, iy0 + ih)
    for xa, xb in ((wx0, ix0), (wx1, ix0 + iw)):
        ax.plot([xa, xb], [src_y, dst_y], color=ZOOM_LINK, lw=0.6, zorder=3)
    return ix0, ix0 + iw, iy0, iy0 + ih


def in_window(box, win) -> bool:
    """장애물의 가운데가 확대 창 안에 있는가."""
    return win is not None and win[0] <= (box[0] + box[1]) / 2 <= win[1] and win[2] <= (box[2] + box[3]) / 2 <= win[3]


def draw_map(ax, run: dict, fs: float = 6.5) -> None:
    s = SCENARIOS[run['name']]
    w, h = s['size']
    ax.set_xlim(-PAD, w + PAD)
    ax.set_ylim(-PAD, h + PAD)
    ax.set_aspect('equal')
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.xaxis.set_major_locator(MultipleLocator(5))
    ax.yaxis.set_major_locator(MultipleLocator(3 if h <= 8 else 5))
    ax.tick_params(length=2.0, pad=1.5)
    draw_scene(ax, run)

    keep = keepout_points(run)
    win = zoom_window(run)
    if win is not None:                                      # 키운 그림과 원래 자리도 글자가 피한다
        zoom = add_zoom(ax, run, win, keep, fs)
        keep = np.vstack([keep, rect_points(*zoom), rect_points(*win)])
    if run['name'] in PUBLIC_SET + PUBLIC_VARIANT_SET:       # 벽이 수십 개라 상자마다 적지 않는다 — 높이는 범례로 읽는다
        return
    for i, b in enumerate(s['boxes']):
        if not in_window(b, win):
            label_height(ax, b, [o[:4] for k, o in enumerate(s['boxes']) if k != i], keep, (WALL_T, w - WALL_T), fs,
                         y_room=(WALL_T, h - WALL_T))


def legend_handles(runs: list[dict]) -> tuple[list, list]:
    """(궤적·표식 항목, 높이 항목) — 주어진 실행에 실제로 나오는 것만."""
    flew = any(r['flights'] for r in runs)
    track = [Line2D([], [], color=C_GROUND, lw=1.5, label='driven path (odometry)')]
    if flew:
        track += [Line2D([], [], color=C_AIR, lw=1.6, ls=DASH, label='flown segment'),
                  Line2D([], [], color=C_AIR, lw=0, marker='^', ms=5.4, mec='white', mew=0.7, label='take-off'),
                  Line2D([], [], color=C_AIR, lw=0, marker='v', ms=5.4, mec='white', mew=0.7, label='landing')]
    track += [Line2D([], [], color=INK, lw=0, marker='s', ms=4.6, mfc='white', mew=0.9, label='start'),
              Line2D([], [], color=INK, lw=0, marker='*', ms=8.0, mfc='white', mew=0.8, label='goal')]
    present = sorted({b[4] for r in runs for b in walls_of(SCENARIOS[r['name']]) + list(SCENARIOS[r['name']]['boxes'])})
    heights = [Patch(fc=GRAY[v], ec='none', label=f'{v:g} m') for v in present]
    return track, heights


def add_legends(fig, runs: list[dict], x_in: float, y_in: float, x_heights_in: float) -> None:
    """왼쪽 위 모서리를 (x_in, y_in) 에 맞춰 궤적 범례를, x_heights_in 에 높이 범례를 놓는다 (인치)."""
    fw, fh = fig.get_size_inches()
    track, heights = legend_handles(runs)
    kw = dict(loc='upper left', borderaxespad=0.0, borderpad=0.0, handlelength=2.2, handletextpad=0.6,
              labelspacing=0.42, fontsize=6.8)
    fig.legend(handles=track, bbox_to_anchor=(x_in / fw, y_in / fh), ncol=2, columnspacing=1.3, **kw)
    leg = fig.legend(handles=heights, bbox_to_anchor=(x_heights_in / fw, y_in / fh), ncol=1, title='height',
                     title_fontsize=6.8, alignment='left', **kw)
    leg.get_title().set_color(INK2)


def draw_all(runs: dict):
    W = fc.COL2
    left, gap_c, right = 0.42, 0.50, 0.10
    cw = (W - left - gap_c - right) / 2                      # 한 칸 너비
    head, ticks, gap_r, foot, top_pad = 0.21, 0.18, 0.09, 0.40, 0.07
    order = tuple(runs)                                      # 놓는 순서 = runs 의 순서
    size = {n: SCENARIOS[n]['size'] for n in order}
    hgt = {n: cw * (size[n][1] + 2 * PAD) / (size[n][0] + 2 * PAD) for n in order}   # 칸 너비에 맞춘 패널 높이
    rows = [order[0:2], order[2:4], order[4:6]]
    row_h = [max(hgt[n] for n in r) for r in rows]
    H = foot + row_h[2] + head + sum(gap_r + ticks + row_h[k] + head for k in (1, 0)) + top_pad
    fig = plt.figure(figsize=(W, H))
    top = H - top_pad
    for k, row in enumerate(rows):
        y_top = top - head
        for c, name in enumerate(row):
            x0 = left + c * (cw + gap_c)
            ax = fc.axes_in(fig, x0, y_top - hgt[name], cw, hgt[name])
            draw_map(ax, runs[name])
            fig.text(x0 / W, (y_top + 0.045) / H, name, fontsize=7.6, fontweight='bold', va='bottom')
            fig.text((x0 + cw) / W, (y_top + 0.045) / H, describe(name), fontsize=6.6, color=INK2, va='bottom',
                     ha='right')
            if c == 0:
                ax.set_ylabel('y (m)', labelpad=2)
            if k == len(rows) - 1:
                ax.set_xlabel('x (m)', labelpad=2)
        top = y_top - row_h[k] - ticks - gap_r
    # 범례: 마지막 줄 왼쪽 칸에서 낮은 패널 아래 남는 자리
    add_legends(fig, list(runs.values()), left, foot + row_h[2] - hgt[rows[2][0]] - ticks - 0.24, left + cw - 0.62)
    return fig


def draw_single(run: dict):
    name = run['name']
    w, h = SCENARIOS[name]['size']
    W, left, right = fc.COL1, 0.40, 0.08
    aw = W - left - right
    ah = aw * (h + 2 * PAD) / (w + 2 * PAD)
    n_rows = max(math.ceil(len(legend_handles([run])[0]) / 2), len(legend_handles([run])[1]) + 1)
    foot = 0.40 + 0.142 * n_rows
    H = foot + ah + 0.27
    fig = plt.figure(figsize=(W, H))
    ax = fc.axes_in(fig, left, foot, aw, ah)
    draw_map(ax, run)
    ax.set_xlabel('x (m)', labelpad=2)
    ax.set_ylabel('y (m)', labelpad=2)
    fig.text(left / W, (foot + ah + 0.055) / H, name, fontsize=7.6, fontweight='bold', va='bottom')
    fig.text((W - right) / W, (foot + ah + 0.055) / H, describe(name), fontsize=6.6, color=INK2, va='bottom',
             ha='right')
    add_legends(fig, [run], 0.08, foot - 0.40, W - right - 0.62)
    return fig


def source_title(name: str) -> str:
    """공개 맵의 원본 이름 (예: 'SC8 zigzag')."""
    parts = [w for w in SCENARIOS[name]['source'].split('_') if w not in ('kr', 'rb')]
    return f"{parts[0]} {' '.join(parts[1:])}"


def mark_added(ax, run: dict, fs: float = 6.0) -> None:
    """변형에 더한 낮은 상자(바리케이드 · 문턱)에 테두리를 두르고, 이름표를 가는 선으로 잇는다. 낮춘 선반에는 새 높이를 적는다.

    더한 상자는 깊이가 0.2 m 라 맵 전체를 그리는 축척에서는 선 하나로도 보이지 않는다. 문턱이 여럿이면(SC4 · RP2) 궤적에 가장
    가까운 것 하나에만 이름표를 단다. 이름표는 궤적 · 출발 · 목표 · 다른 이름표에서 떨어진 자리 가운데 상자에 가장 가까운 곳에
    놓는다 (바탕이 흰색이라 벽 위에 놓여도 읽힌다).
    """
    od = run['odom']
    added = PUBLIC_ADDED.get(run['name'], [])
    lowered = PUBLIC_LOWERED.get(run['name'], [])
    if not added and not lowered:
        return
    for x0, x1, y0, y1, hgt in added:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=GRAY[hgt], ec=INK, lw=0.6, zorder=3))
    keep0 = keepout_points(run)
    px0, py0 = fc.data_per_point(ax)
    for x0, x1, y0, y1, hgt in lowered:                      # 선반 안, 궤적에서 가장 먼 자리에 새 높이
        text = f'{hgt:g} m'
        wd, hd = (0.60 * fs * len(text) + 3.2) * px0, (1.05 * fs + 3.2) * py0
        spots = [(cx, (y0 + y1) / 2) for cx in np.linspace(x0 + wd / 2, x1 - wd / 2, 25)] if x1 - x0 >= y1 - y0 else \
                [((x0 + x1) / 2, cy) for cy in np.linspace(y0 + hd / 2, y1 - hd / 2, 25)]
        cx, cy = max(spots, key=lambda q: round(_clearance_pt(q[0], q[1], wd, hd, keep0, px0, py0), 1))
        ax.text(cx, cy, text, ha='center', va='center', fontsize=fs, color=INK, zorder=7, gid='lowered')
    if not added:
        return

    def to_path(b) -> float:
        return float(np.hypot(od[:, 1] - (b[0] + b[1]) / 2, od[:, 2] - (b[2] + b[3]) / 2).min())
    sills = [b for b in added if b[4] <= STEP_MAX_H]
    targets = [(b, f'barricade {b[4]:g} m') for b in added if b[4] > STEP_MAX_H]
    if sills:
        b = min(sills, key=to_path)
        targets.append((b, f'sill {b[4] * 100:g} cm'))
    px, py = fc.data_per_point(ax)
    (xl, xh), (yl, yh) = ax.get_xlim(), ax.get_ylim()
    centres = np.array([[(b[0] + b[1]) / 2, (b[2] + b[3]) / 2] for b, _ in targets])
    avoid = [keep0]

    def nearest(cx, cy, lx, ly, wd, hd):                     # 이름표 상자에서 (cx, cy) 에 가장 가까운 점
        return min(max(cx, lx - wd / 2), lx + wd / 2), min(max(cy, ly - hd / 2), ly + hd / 2)
    for k, (b, text) in enumerate(targets):
        cx, cy = centres[k]
        tw, th, m = 0.56 * fs * len(text), 1.05 * fs, 1.6    # 글자 상자와 여백 (pt)
        wd, hd = (tw + 2 * m) * px, (th + 2 * m) * py
        pts = np.vstack(avoid + [np.delete(centres, k, axis=0)])
        cands = []
        for r in (3.0, 5.0, 7.0, 9.0, 13.0, 18.0, 24.0, 31.0, 39.0, 48.0):  # 상자 가운데에서 이름표 가까운 변까지 (pt)
            for j in range(24):
                a = 2 * math.pi * j / 24
                lx, ly = cx + math.cos(a) * (r * px + wd / 2), cy + math.sin(a) * (r * py + hd / 2)
                if xl <= lx - wd / 2 and lx + wd / 2 <= xh and yl <= ly - hd / 2 and ly + hd / 2 <= yh:
                    # 이음선이 궤적을 가로지르지 않게 — 상자 쪽 끝(궤적이 지나는 곳)에서 5 pt 를 뺀 나머지의 여유
                    qx, qy = nearest(cx, cy, lx, ly, wd, hd)
                    n = max(2, int(math.hypot((qx - cx) / px, (qy - cy) / py) / 1.5))
                    seg = np.column_stack([np.linspace(cx, qx, n), np.linspace(cy, qy, n)])
                    far = seg[np.hypot((seg[:, 0] - cx) / px, (seg[:, 1] - cy) / py) > 5.0]
                    lead = 99.0 if not len(far) else float(np.hypot((far[:, None, 0] - avoid[0][None, :, 0]) / px,
                                                                    (far[:, None, 1] - avoid[0][None, :, 1]) / py).min())
                    cands.append((r, lx, ly, min(_clearance_pt(lx, ly, wd, hd, pts, px, py), lead + 1.0)))
        assert cands, f"{run['name']}: 이름표를 둘 자리가 없다 ({text})"
        ok = [c for c in cands if c[3] >= 4.0]
        _, lx, ly, _ = min(ok, key=lambda c: (c[0], -c[3])) if ok else max(cands, key=lambda c: c[3])
        qx, qy = nearest(cx, cy, lx, ly, wd, hd)
        ax.plot([cx, qx], [cy, qy], color=INK, lw=0.5, solid_capstyle='butt', zorder=10)
        ax.text(lx, ly, text, ha='center', va='center', fontsize=fs, color=INK, zorder=11, gid='added',
                bbox=dict(boxstyle='square,pad=0.22', fc='white', ec=INK2, lw=0.4))
        avoid.append(rect_points(lx - wd / 2, lx + wd / 2, ly - hd / 2, ly + hd / 2, step=min(wd, hd) / 3))


def draw_grid(runs: dict, n_cols: int = 3):
    """공개 맵 아홉 개 — 칸마다 맵 하나. 맵 크기가 달라 칸마다 축척이 다르고, 줄 높이는 그 줄에서 가장 높은 패널에 맞춘다."""
    W = fc.COL2
    left, gap_c, right = 0.36, 0.40, 0.08
    cw = (W - left - right - (n_cols - 1) * gap_c) / n_cols
    head, ticks, gap_r, top_pad, foot = 0.34, 0.18, 0.10, 0.07, 0.74
    order = tuple(runs)
    if any(PUBLIC_ADDED.get(n) or PUBLIC_LOWERED.get(n) for n in order):       # 더한 상자 · 낮춘 선반의 범례 한 줄
        foot += 0.20
    size = {n: SCENARIOS[n]['size'] for n in order}
    hgt = {n: cw * (size[n][1] + 2 * PAD) / (size[n][0] + 2 * PAD) for n in order}
    rows = [order[k:k + n_cols] for k in range(0, len(order), n_cols)]
    row_h = [max(hgt[n] for n in r) for r in rows]
    H = top_pad + sum(head + h for h in row_h) + (len(rows) - 1) * (ticks + gap_r) + ticks + foot
    fig = plt.figure(figsize=(W, H))
    top = H - top_pad
    for k, row in enumerate(rows):
        y_top = top - head
        for c, name in enumerate(row):
            x0 = left + c * (cw + gap_c)
            ax = fc.axes_in(fig, x0, y_top - hgt[name], cw, hgt[name])
            draw_map(ax, runs[name], fs=6.0)
            ax.xaxis.set_major_locator(MultipleLocator(10))
            ax.yaxis.set_major_locator(MultipleLocator(10))
            ax.tick_params(labelsize=6.0)
            mark_added(ax, runs[name])                       # 변형에 더한 상자 (원본에는 없다)
            fig.text(x0 / W, (y_top + 0.175) / H, name, fontsize=7.0, fontweight='bold', va='bottom')
            # 높이는 범례의 등급으로 읽는다 — 칸 머리에는 원본의 이름만 (높이까지 적으면 칸 너비를 넘는다)
            fig.text(x0 / W, (y_top + 0.045) / H, source_title(name), fontsize=6.0, color=INK2, va='bottom')
            if c == 0:
                ax.set_ylabel('y (m)', labelpad=2, fontsize=6.5)
            if k == len(rows) - 1:
                ax.set_xlabel('x (m)', labelpad=2, fontsize=6.5)
        top = y_top - row_h[k] - ticks - gap_r
    # 범례: 궤적 · 표식 한 줄, 높이 두 등급 한 줄
    flown = any(r['flights'] for r in runs.values())
    track = [Line2D([], [], color=C_GROUND, lw=1.5, label='driven path (odometry)')]
    if flown:
        track += [Line2D([], [], color=C_AIR, lw=1.6, ls=DASH, label='flown segment'),
                  Line2D([], [], color=C_AIR, lw=0, marker='^', ms=5.4, mec='white', mew=0.7, label='take-off'),
                  Line2D([], [], color=C_AIR, lw=0, marker='v', ms=5.4, mec='white', mew=0.7, label='landing')]
    track += [Line2D([], [], color=INK, lw=0, marker='s', ms=4.6, mfc='white', mew=0.9, label='start'),
              Line2D([], [], color=INK, lw=0, marker='*', ms=8.0, mfc='white', mew=0.8, label='goal')]
    kw = dict(loc='upper left', borderaxespad=0.0, borderpad=0.0, handlelength=2.2, handletextpad=0.6,
              columnspacing=1.5, fontsize=6.8)
    fig.legend(handles=track, bbox_to_anchor=(left / W, (foot - 0.28) / H), ncol=len(track), **kw)
    boxes = [b for r in runs.values() for b in SCENARIOS[r['name']]['boxes']]
    all_added = [b for r in runs.values() for b in PUBLIC_ADDED.get(r['name'], [])]
    all_lowered = [b for r in runs.values() for b in PUBLIC_LOWERED.get(r['name'], [])]
    low = sorted({b[4] for b in boxes if ADDED_MAX_H <= b[4] <= NO_FLY_H})
    tall = sorted({b[4] for b in boxes if b[4] > NO_FLY_H})
    span = lambda v: f'{v[0]:g} m' if len(v) == 1 else f'{v[0]:g}–{v[-1]:g} m'   # noqa: E731
    heights = [Patch(fc=GRAY[tall[0]], ec='none', label=f'{span(tall)} high — cannot be flown over')]
    if low:
        heights.append(Patch(fc=GRAY[low[0]], ec='none', label=f'{span(low)} high — can be flown over (limit {NO_FLY_H:g} m)'))
    fig.legend(handles=heights, bbox_to_anchor=(left / W, (foot - 0.48) / H), ncol=2, **kw)
    added = sorted({b[4] for b in all_added}, reverse=True)
    if added or all_lowered:                                 # 변형에서 더한 상자 · 낮춘 선반 — 한 줄 더
        how = lambda v: 'can be driven over' if v <= STEP_MAX_H else 'can be flown over'   # noqa: E731
        size = lambda v: f'{v * 100:g} cm' if v < 0.1 else f'{v:g} m'        # noqa: E731
        extra = [Patch(fc=GRAY[v], ec=INK, lw=0.6, label=f'added {size(v)} box — {how(v)}') for v in added]
        extra += [Patch(fc=GRAY[v], ec='none', label=f'rack lowered to {size(v)} — can be flown over')
                  for v in sorted({b[4] for b in all_lowered})]
        fig.legend(handles=extra, bbox_to_anchor=(left / W, (foot - 0.68) / H), ncol=len(extra), **kw)
    return fig


def draw_step(panels: list[dict]):
    """턱 그림 · 섞은 맵 그림 — 줄마다 맵 하나, 칸마다 방식 하나. panels: [{run, planner 이름}] 을 줄 순서로."""
    W = fc.COL2
    left, gap_c, right = 0.42, 0.50, 0.10
    cw = (W - left - gap_c - right) / 2
    head, ticks, gap_r, top_pad, col_head = 0.21, 0.18, 0.09, 0.07, 0.20
    n_cols = len(STEP_PLANNERS)
    rows = [panels[k:k + n_cols] for k in range(0, len(panels), n_cols)]
    size = SCENARIOS[panels[0]['run']['name']]['size']
    ph = cw * (size[1] + 2 * PAD) / (size[0] + 2 * PAD)       # 세 맵이 같은 방이라 패널 크기가 같다
    runs = [q['run'] for q in panels]
    track, heights = legend_handles(runs)
    n_leg = max(math.ceil(len(track) / 2), len(heights) + 1)
    foot = 0.40 + 0.142 * n_leg + 0.12
    H = foot + len(rows) * (ph + head) + (len(rows) - 1) * (gap_r + ticks) + col_head + top_pad
    fig = plt.figure(figsize=(W, H))
    top = H - top_pad
    for c, (_, label) in enumerate(STEP_PLANNERS):            # 칸 머리: 방식
        fig.text((left + c * (cw + gap_c)) / W, (top - 0.02) / H, f"({'ab'[c]}) {label}", fontsize=7.8,
                 fontweight='bold', va='top')
    top -= col_head
    for k, row in enumerate(rows):
        y_top = top - head
        for c, q in enumerate(row):
            name = q['run']['name']
            x0 = left + c * (cw + gap_c)
            ax = fc.axes_in(fig, x0, y_top - ph, cw, ph)
            draw_map(ax, q['run'])
            fig.text(x0 / W, (y_top + 0.045) / H, name, fontsize=7.6, fontweight='bold', va='bottom')
            fig.text((x0 + cw) / W, (y_top + 0.045) / H, describe(name), fontsize=6.6, color=INK2, va='bottom',
                     ha='right')
            if c == 0:
                ax.set_ylabel('y (m)', labelpad=2)
            if k == len(rows) - 1:
                ax.set_xlabel('x (m)', labelpad=2)
        top = y_top - ph - ticks - gap_r
    add_legends(fig, runs, left, foot - 0.40 - 0.12, left + cw + gap_c)
    return fig


def report(runs: dict) -> None:
    """그린 값을 글로 찍는다 (그림의 표 판)."""
    for name in runs:
        r, od = runs[name], runs[name]['odom']
        line = (f"{name:<17} {r['result']} · {r['duration']:.1f} s · odom {len(od)}점 "
                f"({od[0, 1]:.2f}, {od[0, 2]:.2f}) -> ({od[-1, 1]:.2f}, {od[-1, 2]:.2f}) · 목표 {r['goal']}")
        if r['flights']:
            for (a, b), d in zip(r['flights'], r['hops']):
                line += (f" · 비행 {d:.2f} m{'' if b == a + 1 else ' (난 경로)'}: ({od[a, 1]:.2f}, {od[a, 2]:.2f}) "
                         f"t={od[a, 0]:.1f} s -> ({od[b, 1]:.2f}, {od[b, 2]:.2f})")
        else:
            line += ' · 지상만'
        print(line)


def main() -> None:
    assert set(ORDER) == set(FIRST_SET), sorted(FIRST_SET)   # 11-29 Gazebo 기록이 있는 맵
    assert set(ORDER_MAIN) == set(MAIN_SET), sorted(MAIN_SET)
    if len(sys.argv) > 1 and sys.argv[1] == 'step':          # 턱 그림 — 세 높이 x 두 방식, 각 1 회차
        batch = Path(sys.argv[2]) if len(sys.argv) > 2 else STEP_BATCH
        GRAY.clear()
        GRAY.update(zip(STEP_HEIGHTS, STEP_HEIGHT_GRAYS))
        LABEL_INK.clear()
        LABEL_INK.update(zip(STEP_HEIGHTS, (INK, INK, 'white', 'white')))
        panels = []
        for name in STEP_FAMILY:
            src = batch if name in STEP_SET else MAIN_BATCH   # scn_detour 는 본실험 배치의 기록
            for planner, _ in STEP_PLANNERS:
                run = load_run(name, first_run(src, name, planner))
                print(f'[{planner}] ', end='')
                report({name: run})
                panels.append(dict(run=run, planner=planner))
        fc.save(draw_step(panels), 'fig_step_maps')
        return
    if len(sys.argv) > 1 and sys.argv[1] == 'mixed':         # 섞은 맵 그림 — 두 맵 x 두 방식, 각 1 회차
        batch = Path(sys.argv[2]) if len(sys.argv) > 2 else MIXED_BATCH
        GRAY.clear()
        GRAY.update(zip(MIXED_HEIGHTS, MIXED_HEIGHT_GRAYS))
        LABEL_INK.clear()
        LABEL_INK.update(zip(MIXED_HEIGHTS, (INK, INK, 'white', 'white', 'white')))
        panels = []
        for name in MIXED_FAMILY:
            src = batch if name in MIXED_STEP_SET else MAIN_BATCH   # scn_mixed_wide 는 본실험 배치의 기록
            for planner, _ in STEP_PLANNERS:
                run = load_run(name, first_run(src, name, planner))
                print(f'[{planner}] ', end='')
                report({name: run})
                panels.append(dict(run=run, planner=planner))
        fc.save(draw_step(panels), 'fig_mixed_maps')
        return
    if len(sys.argv) > 1 and sys.argv[1] == 'public':        # 공개 맵 그림 — 원본 · 변형 x 두 방식, 각 1 회차
        batch = Path(sys.argv[2]) if len(sys.argv) > 2 else PUBLIC_BATCH
        GRAY.clear()
        GRAY.update(zip(PUBLIC_HEIGHTS, HEIGHT_GRAYS))
        panels = []
        for name in PUBLIC_PAIR:
            for planner, _ in STEP_PLANNERS:
                run = load_run(name, first_run(batch, name, planner))
                print(f'[{planner}] ', end='')
                report({name: run})
                panels.append(dict(run=run, planner=planner))
        fc.save(draw_step(panels), 'fig_public_variant_maps')
        return
    if len(sys.argv) > 1 and sys.argv[1] == 'public9':       # 공개 맵 아홉 개를 한 장에
        batch = Path(sys.argv[2]) if len(sys.argv) > 2 else PUBLIC_BATCH
        planner = sys.argv[3] if len(sys.argv) > 3 else 'proposed'
        GRAY.clear()                                         # 두 등급: 날아 넘을 수 있는 높이 / 없는 높이
        for name in PUBLIC_SET:
            for b in SCENARIOS[name]['boxes']:
                GRAY[b[4]] = HEIGHT_GRAYS[0] if b[4] <= NO_FLY_H else HEIGHT_GRAYS[-1]
        runs = {name: load_run(name, first_run(batch, name, planner)) for name in PUBLIC_SET}
        report(runs)
        fc.save(draw_grid(runs), 'fig_public_maps' if planner == 'proposed' else f'fig_public_maps_{planner}')
        return
    if len(sys.argv) > 1 and sys.argv[1] == 'public_variants':   # 변형 일곱 개를 한 장에
        batch = Path(sys.argv[2]) if len(sys.argv) > 2 else PUBLIC_BATCH
        planner = sys.argv[3] if len(sys.argv) > 3 else 'proposed'
        GRAY.clear()                                         # 네 등급 (낮은 것부터 밝게): 문턱 · 바리케이드 · 넘을 수 있는 상자 · 벽
        for name in PUBLIC_VARIANT_SET:
            for b in SCENARIOS[name]['boxes']:
                GRAY[b[4]] = STEP_HEIGHT_GRAYS[0 if b[4] <= STEP_MAX_H else 1 if b[4] < ADDED_MAX_H
                                               else 2 if b[4] <= NO_FLY_H else 3]
        runs = {name: load_run(name, first_run(batch, name, planner)) for name in PUBLIC_VARIANT_SET}
        report(runs)
        fc.save(draw_grid(runs), 'fig_public_variant_grid' if planner == 'proposed' else f'fig_public_variant_grid_{planner}')
        return
    if len(sys.argv) > 1 and sys.argv[1] == 'main':          # 본실험 맵 — 배치의 제안 방식 1 회차
        batch = Path(sys.argv[2]) if len(sys.argv) > 2 else MAIN_BATCH
        runs = {name: load_run(name, first_run(batch, name, 'proposed')) for name in ORDER_MAIN}
        report(runs)
        fc.save(draw_all(runs), 'fig_main_maps')
        for name in ORDER_MAIN:
            if name not in FIRST_SET:
                fc.save(draw_single(runs[name]), f'fig_map_{name}')
        return
    runs = {name: load_run(name) for name in ORDER}
    report(runs)
    fc.save(draw_all(runs), 'fig_scenario_maps')
    for name in ORDER:
        fc.save(draw_single(runs[name]), f'fig_map_{name}')


if __name__ == '__main__':
    main()
