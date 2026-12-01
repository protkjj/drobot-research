#!/usr/bin/env python3
"""사선 관점 그림 — 맵의 장애물을 높이대로 세우고, Gazebo 에서 실제로 간 궤적을 그 위에 올린다.

    python3 benchmark/four_planner_lab/plot_path_3d.py
    -> documents/reports/figures/fig_3d_<맵>.{png,pdf}            실험 맵 아홉 개, 맵마다 한 장 (제안 방식 1 회차)

    python3 benchmark/four_planner_lab/plot_path_3d.py methods <맵> [<맵> ...]
    -> documents/reports/figures/fig_3d_<맵>_methods.{png,pdf}    한 맵에서 제안 방식과 최단거리 하이브리드 (각 1 회차)

    python3 benchmark/four_planner_lab/plot_path_3d.py maps <맵> [<맵> ...]
    -> documents/reports/figures/fig_3d_<맵>.{png,pdf}            고른 맵만 (제안 방식 1 회차) — 공개 맵 · 턱 높이 사다리

    --batch <폴더> 를 붙이면 그 배치의 기록을 쓴다 (맵별 기본 배치 대신).

위에서 본 그림(plot_scenario_maps.py)과 같은 기록 · 같은 색을 쓴다. 다른 점은 높이가 보인다는 것이다 —
비행 구간은 기록된 높이(odom 의 z)에, 주행 구간은 바닥에 그린다.

읽을 때 알아야 할 것 (그림 아래에도 적는다)
    투영     원근 없는 평행 투영. 왼쪽 앞에서 AZIM 도 돌아 ELEV 도 위에서 내려다본다.
    높이     HEIGHT_X 배로 키워 그린다. 방이 20 m 인데 문턱이 4 cm 라 실제 비율로는 보이지 않는다.
             오른쪽의 눈금자가 실제 1 m 다.
    벽       방 둘레 벽은 그리지 않고 바닥 테두리만 그린다 (그리면 안이 가린다).
             방 안의 넘을 수 없는 벽(NO_FLY_H 보다 높은 것 — 3 m, 공개 맵은 2 m)은 WALL_CUT m 에서 잘라 반투명하게 그리고 그렇게 적는다.
    글자     장애물마다 이름과 높이를 적는다. 공개 맵(PUBLIC_SET)은 벽 스무 개 · 문턱 열 개라 종류마다 하나만 적는다.
    가림     상자에 가린 궤적은 보이지 않는다 (반투명한 벽 뒤는 비쳐 보인다). 점마다 카메라 쪽으로
             광선을 쏘아 그려진 상자에 걸리는지 본다.

기록은 배치 폴더의 1 회차다 — 본실험 여섯 맵은 MAIN_BATCH, 턱 두 맵은 STEP_BATCH, 턱이 섞인 맵은 MIXED_BATCH.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fig_common as fc  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import plot_scenario_maps as psm  # noqa: E402
from fig_common import AXIS, C_AIR, C_GROUND, GRID, INK, INK2  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402
from scenario_defs import (MAIN_SET, MIXED_STEP_SET, PUBLIC_SET, PUBLIC_VARIANT_SET, SCENARIOS, STEP_HEIGHT_SET,  # noqa: E402
                           STEP_SET, WALL_T)

AZIM, ELEV, HEIGHT_X = 12.0, 38.0, 3.0
WALL_CUT = 1.0            # 넘을 수 없는 벽을 이 높이(m)에서 잘라 그린다
NO_FLY_H = 1.55           # 이보다 높으면 날아 넘지 못한다 (elevation_layer 의 fly_over_max) — 벽으로 그린다
BATCH_OVERRIDE: list = []  # --batch 로 준 폴더 (있으면 맵별 기본 배치 대신 쓴다)
CA, SA = math.cos(math.radians(AZIM)), math.sin(math.radians(AZIM))
CE, SE = math.cos(math.radians(ELEV)), math.sin(math.radians(ELEV))
TO_CAMERA = np.array([-CE * SA, -CE * CA, SE / HEIGHT_X])   # 장면에서 카메라 쪽 (실제 높이 단위)
FLOOR, TOP, FRONT, SIDE, EDGE = '#f4f4f4', '#d2d2d2', '#b4b4b4', '#9b9b9b', '#7c7c7c'
WALL_ALPHA = 0.42
FS = 6.8                  # 장애물 글자 크기 (pt)
METHODS = (('proposed', 'proposed'), ('shortest_hybrid', 'shortest hybrid'))


def batch_of(name: str) -> Path:
    if BATCH_OVERRIDE:
        return BATCH_OVERRIDE[0]
    if name in PUBLIC_SET + PUBLIC_VARIANT_SET:
        return psm.PUBLIC_BATCH
    if name in STEP_HEIGHT_SET:
        return psm.LADDER_BATCH
    if name in STEP_SET:
        return psm.STEP_BATCH
    if name in MIXED_STEP_SET:
        return psm.MIXED_BATCH
    assert name in MAIN_SET, f'{name} 은 배치 기록이 있는 맵이 아니다'
    return psm.MAIN_BATCH


def proj(x, y, z=0.0):
    """세계 좌표 -> 화면 (u, v). z 는 실제 높이 (여기서 HEIGHT_X 배 한다)."""
    x, y, z = np.asarray(x, float), np.asarray(y, float), np.asarray(z, float) * HEIGHT_X
    return x * CA - y * SA, (x * SA + y * CA) * SE + z * CE


def depth(x, y):
    return (x * SA + y * CA) * CE


def drawn_boxes(name: str) -> list[tuple]:
    """(x0, x1, y0, y1, 그리는 높이, 실제 높이, 벽인가) — 벽은 WALL_CUT 에서 자른다."""
    return [(b[0], b[1], b[2], b[3], min(b[4], WALL_CUT) if b[4] > NO_FLY_H else b[4], b[4], b[4] > NO_FLY_H)
            for b in SCENARIOS[name]['boxes']]


def hidden(pts: np.ndarray, boxes) -> np.ndarray:
    """점마다 카메라 쪽 광선이 그려진 상자에 걸리는가 — slab 법. pts: (n, 3) 실제 좌표.

    걸린 점은 상자보다 먼저(밑에) 그린다. 불투명한 상자 뒤는 그래서 보이지 않고, 반투명한 벽 뒤는 비쳐 보인다.
    """
    out = np.zeros(len(pts), dtype=bool)
    for x0, x1, y0, y1, hd, _, _ in boxes:
        lo, hi = np.array([x0, y0, 0.0]), np.array([x1, y1, hd])
        with np.errstate(divide='ignore', invalid='ignore'):
            t0, t1 = (lo - pts) / TO_CAMERA, (hi - pts) / TO_CAMERA
        near, far = np.minimum(t0, t1).max(axis=1), np.maximum(t0, t1).min(axis=1)
        out |= (far > np.maximum(near, 1e-6) + 1e-9) & (far > 1e-6)
    return out


def poly(ax, pts3, face, z, ec=EDGE, lw=0.4, alpha=1.0, ls='-'):
    u, v = proj(*np.array(pts3, float).T)
    ax.add_patch(Polygon(np.column_stack([u, v]), closed=True, fc=face, ec=ec, lw=lw, alpha=alpha, ls=ls,
                         joinstyle='round', zorder=z))


def kind_of(name: str, box) -> str:
    h = box[4]
    if h > NO_FLY_H:
        return 'wall'
    if h <= 0.05:
        return 'sill'
    if h <= 0.15:
        return 'curb'
    if h <= 0.3:
        return 'hurdle'
    # 양옆 어디에도 지나갈 틈이 없으면 바리케이드 — 벽이나 다른 장애물에 닿아 있는 쪽은 막힌 것이다
    x0, x1, y0, y1 = box[:4]
    hgt = SCENARIOS[name]['size'][1]
    others = [o for o in SCENARIOS[name]['boxes'] if o is not box and o[0] < x1 and o[1] > x0]
    open_low = y0 > WALL_T + 1e-9 and not any(abs(o[3] - y0) < 1e-9 for o in others)
    open_high = y1 < hgt - WALL_T - 1e-9 and not any(abs(o[2] - y1) < 1e-9 for o in others)
    return 'box' if open_low or open_high else 'barricade'


def box_text(name: str, box) -> str:
    h = box[4]
    if h > NO_FLY_H:
        return f'wall {h:g} m (drawn to {WALL_CUT:g} m)'
    return f'{kind_of(name, box)} {h * 100:g} cm' if h < 0.2 else f'{kind_of(name, box)} {h:g} m'


def labelled(name: str) -> dict:
    """공개 맵에서 글자를 적을 상자 {id(상자): 글자} — 종류마다 하나: 목표에 가장 가까운 문턱, 바리케이드, 맨 앞 왼쪽 벽."""
    s = SCENARIOS[name]
    out = {}
    sills = [b for b in s['boxes'] if b[4] <= 0.05]
    if sills:
        gx, gy = s['goal']
        near = min(sills, key=lambda b: math.hypot((b[0] + b[1]) / 2 - gx, (b[2] + b[3]) / 2 - gy))
        out[id(near)] = f'sill {near[4] * 100:g} cm (in all {len(sills)} doors)'
    for b in s['boxes']:
        if 0.05 < b[4] <= NO_FLY_H:
            out[id(b)] = box_text(name, b)
    walls = [b for b in s['boxes'] if b[4] > NO_FLY_H]
    if walls:
        front = min(walls, key=lambda b: (b[2], b[0]))
        out[id(front)] = box_text(name, front)
    return out


def draw_room(ax, name: str):
    """바닥 · 눈금 · 장애물 · 높이 자. 궤적 가운데 가린 부분은 장애물보다 먼저 그려야 하므로 draw_run 이 따로 그린다."""
    w, h = SCENARIOS[name]['size']
    poly(ax, [(0, 0, 0), (w, 0, 0), (w, h, 0), (0, h, 0)], FLOOR, 1, ec=AXIS, lw=0.9)
    for gx in np.arange(5, w, 5):                            # 바닥 눈금 — 5 m 마다
        ax.plot(*proj([gx, gx], [0, h]), color=GRID, lw=0.5, zorder=1.1)
    for gy in np.arange(5, h, 5):
        ax.plot(*proj([0, w], [gy, gy]), color=GRID, lw=0.5, zorder=1.1)
    # 상자: 먼 것부터. 보이는 면은 왼쪽 옆면(x0), 앞면(y0), 윗면
    for x0, x1, y0, y1, hd, _, wall in sorted(drawn_boxes(name), key=lambda b: -depth((b[0] + b[1]) / 2, (b[2] + b[3]) / 2)):
        kw = dict(alpha=WALL_ALPHA, ls=(0, (3, 2)), lw=0.5) if wall else {}
        poly(ax, [(x0, y0, 0), (x0, y1, 0), (x0, y1, hd), (x0, y0, hd)], SIDE, 2, **kw)
        poly(ax, [(x0, y0, 0), (x1, y0, 0), (x1, y0, hd), (x0, y0, hd)], FRONT, 2, **kw)
        poly(ax, [(x0, y0, hd), (x1, y0, hd), (x1, y1, hd), (x0, y1, hd)], TOP, 2, **kw)
    for gx in np.arange(0, w + 0.1, 5):                      # 눈금: 앞 변(x), 왼 변(y)
        u, v = proj(gx, 0)
        ax.plot([u, u], [v, v - 0.18], color=AXIS, lw=0.6, zorder=1.2)
        ax.text(u, v - 0.32, f'{gx:g}', ha='center', va='top', fontsize=6.8, color=INK2)
    u, v = proj(w / 2 + 1.2, 0)
    ax.text(u, v - 1.05, 'x (m)', ha='center', va='top', fontsize=7.5, color=INK2)
    for gy in np.arange(0, h + 0.1, 5):
        u, v = proj(0, gy)
        ax.plot([u, u - 0.18], [v, v], color=AXIS, lw=0.6, zorder=1.2)
        ax.text(u - 0.32, v, f'{gy:g}', ha='right', va='center', fontsize=6.8, color=INK2)
    u, v = proj(0, h / 2)
    ax.text(u - 1.25, v, 'y (m)', ha='center', va='center', rotation=90, fontsize=7.5, color=INK2)
    u0, v0 = proj(w, 0, 0)                                   # 높이 자: 오른쪽 앞 모서리에 1 m
    _, v1 = proj(w, 0, 1.0)
    ax.plot([u0 + 0.55, u0 + 0.55], [v0, v1], color=INK2, lw=0.9, solid_capstyle='butt', zorder=6)
    for vv in (v0, v1):
        ax.plot([u0 + 0.45, u0 + 0.65], [vv, vv], color=INK2, lw=0.6, zorder=6)
    ax.text(u0 + 0.8, (v0 + v1) / 2, f'1 m high\n(heights ×{HEIGHT_X:g})', ha='left', va='center', fontsize=6.5, color=INK2)


def draw_run(ax, name: str, run: dict) -> np.ndarray:
    """궤적과 표식. 글자가 피해야 할 화면 점들 (n, 2) 을 돌려준다."""
    s = SCENARIOS[name]
    od = run['odom']
    xyz = od[:, [1, 2, 4]].copy() if od.shape[1] >= 5 else np.column_stack([od[:, 1], od[:, 2], np.zeros(len(od))])
    xyz[:, 2] = np.clip(xyz[:, 2], 0.0, None)
    # 장애물 위에 있는 점(문턱을 밟고 지나가는 동안)은 그 윗면에 올려 그린다 — 몸체 중심의 기록 높이는
    # 오르는 동안 윗면보다 낮아서, 그대로 두면 상자 속에 든 것으로 보고 가린다
    for x0, x1, y0, y1, hd, _, _ in drawn_boxes(name):
        on = (xyz[:, 0] >= x0) & (xyz[:, 0] <= x1) & (xyz[:, 1] >= y0) & (xyz[:, 1] <= y1)
        xyz[on, 2] = np.maximum(xyz[on, 2], hd + 1e-3)
    air = np.zeros(len(od), dtype=bool)
    for a, b in run['flights']:
        air[a:b + 1] = True
    hid = hidden(xyz, drawn_boxes(name))
    u, v = proj(*xyz.T)

    def spans(mask):
        idx = np.flatnonzero(mask)
        if not len(idx):
            return []
        cut = np.flatnonzero(np.diff(idx) > 1)
        return [(idx[a], idx[b]) for a, b in zip(np.r_[0, cut + 1], np.r_[cut, len(idx) - 1])]

    for is_air, color, lw in ((False, C_GROUND, 1.6), (True, C_AIR, 1.7)):
        for vis in (False, True):                            # 가린 부분은 상자 밑(zorder 1.5)에 그린다
            for a, b in spans((air == is_air) & (hid != vis)):
                a2, b2 = max(a - 1, 0), min(b + 1, len(od) - 1)
                ax.plot(u[a2:b2 + 1], v[a2:b2 + 1], color=color, lw=lw, zorder=5 if vis else 1.5, solid_capstyle='round')
    keep = [np.column_stack([u, v])[::4]]
    for a, b in run['flights']:                              # 이륙 · 착륙: 바닥의 그 자리에
        ax.plot(*proj(od[a, 1], od[a, 2]), marker='^', ms=5.6, color=C_AIR, mec='white', mew=0.7, zorder=7)
        ax.plot(*proj(od[b, 1], od[b, 2]), marker='v', ms=5.6, color=C_AIR, mec='white', mew=0.7, zorder=7)
    for pt, kw in ((s['start'], dict(marker='s', ms=4.8, mew=0.9)), (s['goal'], dict(marker='*', ms=8.4, mew=0.8))):
        ax.plot(*proj(*pt), mfc='white', mec=INK, zorder=7, **kw)
        keep.append(np.array([proj(*pt)], dtype=float))
    return np.vstack(keep)


def label_boxes(ax, name: str, keep: np.ndarray, upp: float) -> None:
    """장애물 이름과 높이. 후보 자리 가운데 궤적 · 다른 글자에서 충분히 떨어진 첫 자리에 적는다.

    upp = 화면 1 pt 의 데이터 길이. 후보: 먼 끝 위 → 앞쪽 바닥 왼쪽 → 앞쪽 바닥 오른쪽 → 먼 쪽 바닥 왼쪽.
    짧은 것(문턱)은 옆으로 빼서 적고 선으로 잇는다.
    """
    placed: list[tuple[float, float, float, float]] = []    # (u0, u1, v0, v1)

    def clearance(rect) -> float:
        a0, a1, b0, b1 = rect
        du = np.maximum.reduce([a0 - keep[:, 0], np.zeros(len(keep)), keep[:, 0] - a1])
        dv = np.maximum.reduce([b0 - keep[:, 1], np.zeros(len(keep)), keep[:, 1] - b1])
        d = float(np.hypot(du, dv).min())
        for p0, p1, q0, q1 in placed:
            d = min(d, math.hypot(max(a0 - p1, 0.0, p0 - a1), max(b0 - q1, 0.0, q0 - b1)))
        return d

    def rect_at(u, v, text, ha, va):
        tw, th = 0.58 * FS * len(text) * upp, 1.15 * FS * upp
        a0 = u - tw if ha == 'right' else u - tw / 2 if ha == 'center' else u
        b0 = v if va == 'bottom' else v - th / 2 if va == 'center' else v - th
        return a0, a0 + tw, b0, b0 + th

    for box, (x0, x1, y0, y1, hd, _, _) in zip(SCENARIOS[name]['boxes'], drawn_boxes(name)):
        text = labelled(name).get(id(box), '') if name in PUBLIC_SET + PUBLIC_VARIANT_SET else box_text(name, box)
        if not text:
            continue
        # 후보: (글자 자리 u, v, 가로 맞춤, 세로 맞춤, 선으로 이을 장애물 쪽 점 — 없으면 None)
        if y1 - y0 < 2.0:                                    # 짧은 것: 옆으로 빼서 적고 선으로 잇는다
            au, av = proj((x0 + x1) / 2, (y0 + y1) / 2, hd)
            cands = [(au + dx, av + dy, ha, 'center', (au, av)) for dx, dy, ha in
                     ((-2.6, 1.15, 'right'), (2.6, 1.15, 'left'), (-3.4, 0.2, 'right'), (3.4, 0.2, 'left'))]
        else:
            fu, fv = proj((x0 + x1) / 2, y1, hd)
            cands = [(fu, fv + 0.28, 'center', 'bottom', None),
                     (*proj(x0 - 0.3, y0 + 0.7, 0.0), 'right', 'center', None),
                     (*proj(x1 + 0.45, y0 + 0.7, 0.0), 'left', 'center', None),
                     (*proj(x0 - 0.3, y1 - 0.7, 0.0), 'right', 'center', None),
                     (*proj(x0 - 0.3, (y0 + y1) / 2, 0.0), 'right', 'center', None)]
            # 먼 끝에 다른 장애물이 붙어 있으면(단 끝의 문턱) 그 위는 비워 둔다
            if any(o is not box and abs(o[2] - y1) < 1e-9 and o[0] < x1 and o[1] > x0 for o in SCENARIOS[name]['boxes']):
                cands = cands[1:]
            # 그래도 궤적에 걸리면 먼 끝에서 위로 빼서 적고 선으로 잇는다
            cands += [(fu + dx, fv + dy, ha, 'center', (fu, fv)) for dx, dy, ha in
                      ((-2.4, 1.5, 'right'), (2.4, 1.5, 'left'), (-3.6, 2.4, 'right'), (3.6, 2.4, 'left'))]
        scored = [(c, clearance(rect_at(c[0], c[1], text, c[2], c[3]))) for c in cands]
        ok = [c for c, d in scored if d >= 0.30]
        u, v, ha, va, anchor = ok[0] if ok else max(scored, key=lambda cd: cd[1])[0]
        if anchor is not None:
            ax.annotate(text, anchor, xytext=(u, v), fontsize=FS, color=INK, ha=ha, va=va, zorder=8,
                        arrowprops=dict(arrowstyle='-', lw=0.5, color=INK2, shrinkA=1.5, shrinkB=0.5))
        else:
            ax.text(u, v, text, fontsize=FS, color=INK, ha=ha, va=va, zorder=8)
        placed.append(rect_at(u, v, text, ha, va))


def extent(name: str) -> tuple[float, float, float, float]:
    w, h = SCENARIOS[name]['size']
    c = np.array([proj(x, y, 0.0) for x in (0, w) for y in (0, h)]
                 + [proj(x, b[3], b[4]) for b in drawn_boxes(name) for x in b[:2]]
                 + [proj(x, y, 1.0) for x in (0, w) for y in (0, h)])     # 비행 높이(0.85 m)까지 들어가게
    return c[:, 0].min() - 1.7, c[:, 0].max() + 3.6, c[:, 1].min() - 1.5, c[:, 1].max() + 1.0


def legend_and_note(fig, runs: list[dict], name: str, W: float, H: float, left: float, right: float) -> None:
    # 비행 높이는 그림마다 글자로 적지 않고 범례에 한 번 적는다 (기록된 최고 높이 — 비행마다 거의 같다)
    peaks = [float(r['odom'][a:b + 1, 4].max()) for r in runs for a, b in r['flights'] if r['odom'].shape[1] >= 5]
    handles = [Line2D([], [], color=C_GROUND, lw=1.6, label='driven path (odometry)')]
    if peaks:
        lo, hi = min(peaks), max(peaks)
        height = f'{hi:.2f} m' if hi - lo < 0.005 else f'{lo:.2f}–{hi:.2f} m'
        handles += [Line2D([], [], color=C_AIR, lw=1.7, label=f'flown segment (measured, {height} high)'),
                    Line2D([], [], color=C_AIR, lw=0, marker='^', ms=5.4, mec='white', mew=0.7, label='take-off'),
                    Line2D([], [], color=C_AIR, lw=0, marker='v', ms=5.4, mec='white', mew=0.7, label='landing')]
    handles += [Line2D([], [], color=INK, lw=0, marker='s', ms=4.6, mfc='white', mew=0.9, label='start'),
                Line2D([], [], color=INK, lw=0, marker='*', ms=8.0, mfc='white', mew=0.8, label='goal')]
    fig.legend(handles=handles, loc='lower left', bbox_to_anchor=((left + 0.08) / W, 0.30 / H), ncol=6, columnspacing=1.4,
               handlelength=2.0, handletextpad=0.6, borderaxespad=0.0, borderpad=0.0, fontsize=6.8)
    walls = any(b[6] for b in drawn_boxes(name))
    if SCENARIOS[name].get('wall', ()) is None:              # 공개 맵 — 둘레 벽도 상자 목록에 있어 같이 그린다
        note = f'Parallel projection, heights drawn ×{HEIGHT_X:g}. Walls cut at {WALL_CUT:g} m.'
    else:
        note = (f'Parallel projection, heights drawn ×{HEIGHT_X:g}. Room walls (3 m) not drawn'
                + (f'; inner walls cut at {WALL_CUT:g} m.' if walls else '.'))
    fig.text((W - right - 0.05) / W, 0.10 / H, note, fontsize=6.5, color=INK2, ha='right', va='bottom')


def draw(name: str, panels: list[tuple[str, dict]]):
    """panels: [(패널 제목 — 한 장이면 '', 실행 기록)]."""
    u0, u1, v0, v1 = extent(name)
    W = fc.COL2
    left, right, top, gap, foot = 0.05, 0.05, 0.30, 0.30, 0.62
    pw = W - left - right
    ph = pw * (v1 - v0) / (u1 - u0)
    H = top + len(panels) * ph + (len(panels) - 1) * gap + foot
    fig = plt.figure(figsize=(W, H))
    upp = (u1 - u0) / (pw * 72.0)
    for k, (label, run) in enumerate(panels):
        y_top = H - top - k * (ph + gap)
        ax = fig.add_axes([left / W, (y_top - ph) / H, pw / W, ph / H])
        ax.set_xlim(u0, u1)
        ax.set_ylim(v0, v1)
        ax.set_aspect('equal')
        ax.axis('off')
        draw_room(ax, name)
        keep = draw_run(ax, name, run)
        label_boxes(ax, name, keep, upp)
        if label:
            fig.text((left + 0.08) / W, (y_top + 0.05) / H, f"({'abcd'[k]}) {label}", fontsize=7.8, fontweight='bold', va='bottom')
    head_y = (H - top + 0.05) / H
    if panels[0][0]:
        fig.text((W - right - 0.05) / W, head_y, f'{name} — {psm.describe(name)}', fontsize=6.8, color=INK2, ha='right', va='bottom')
    else:
        fig.text((left + 0.08) / W, head_y, name, fontsize=7.8, fontweight='bold', va='bottom')
        fig.text((W - right - 0.05) / W, head_y, psm.describe(name), fontsize=6.8, color=INK2, ha='right', va='bottom')
    legend_and_note(fig, [r for _, r in panels], name, W, H, left, right)
    return fig


def load(name: str, planner: str) -> dict:
    return psm.load_run(name, psm.first_run(batch_of(name), name, planner))


def main() -> None:
    if '--batch' in sys.argv:
        k = sys.argv.index('--batch')
        BATCH_OVERRIDE.append(Path(sys.argv[k + 1]))
        del sys.argv[k:k + 2]
    if len(sys.argv) > 1 and sys.argv[1] == 'methods':       # 한 맵에서 두 방식
        for name in sys.argv[2:]:
            fc.save(draw(name, [(label, load(name, p)) for p, label in METHODS]), f'fig_3d_{name}_methods')
        return
    if len(sys.argv) > 1 and sys.argv[1] == 'maps':          # 고른 맵만 — 제안 방식
        for name in sys.argv[2:]:
            run = load(name, 'proposed')
            print(f"{name}: 비행 {len(run['flights'])} 회 · {run['result']}")
            fc.save(draw(name, [('', run)]), f'fig_3d_{name}')
        return
    for name in MAIN_SET + STEP_SET + MIXED_STEP_SET:        # 맵마다 한 장 — 제안 방식
        run = load(name, 'proposed')
        print(f"{name}: 비행 {len(run['flights'])} 회 · {run['result']}")
        fc.save(draw(name, [('', run)]), f'fig_3d_{name}')


if __name__ == '__main__':
    main()
