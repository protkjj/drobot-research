#!/usr/bin/env python3
"""Gazebo 로 돌릴 World Collection 월드 아홉 개의 벽 상자 · 시작 자세를 worlds.json 으로 옮긴다.

    python3 -I benchmark/world_collection/make_worlds_json.py dumps/world_collection/upstream/worlds          # 쓴다
    python3 -I benchmark/world_collection/make_worlds_json.py dumps/world_collection/upstream/worlds --check  # 같은지만 본다

worlds.json 은 원본(Apache-2.0)을 고친 것이다 — 벽 상자의 좌표를 왼쪽 아래 모서리가 (0, 0) 이 되게 옮겨 적었다.
형상(상자의 크기 · 높이 · 서로의 자리)은 원본과 같다. 이 파일을 ../four_planner_lab/scenario_defs.py 가 읽어
상황별 맵 scn_wc_* 를 만든다 (월드 SDF · 높이맵은 다른 scn_* 맵과 같은 도구로 만든다).

출발 · 목표 (맵마다 경로 하나)
    원본이 준 시작 자세(S1 · S2 · S3)의 쌍 가운데 지상으로 가는 길이 가장 긴 쌍. 번호가 작은 쪽이 출발이다.
    (처음에는 직선 거리가 가장 먼 쌍으로 잡았는데, SC3 는 복도를 곧장 가는 길이, RP2 는 아래쪽 벽을 따라 곧장 가는 길이 됐다 —
    맵의 구조를 지나지 않는다. 지상 경로의 길이로 바꾸면 SC3 는 막다른 가지 안으로, RP2 는 선반 사이를 지나 오른쪽 위로 간다.)
    미로는 시작 자세가 하나뿐이라 왼쪽 아래 모서리 칸 가운데 → 오른쪽 위 모서리 칸 가운데로 우리가 정했다 (칸 2.5 m).
    창고 RP2 의 목표도 우리가 정했다 — 오른쪽 위 사무실의 안쪽 방 (SET_GOAL). 입구 S1 에서 가장 먼 방이고 문 둘(폭 1.2 m)을 지난다.
    원본의 시작 자세 쌍(S1 → S2)으로는 선반 사이만 지나고 문을 지나지 않는다.

지상 경로 (ground_path)
    벽 · 장애물에서 0.4 m 이상 떨어진 칸만 지나는 가장 짧은 길 — 0.1 m 격자, 여덟 방향. 플래너의 경로가 아니라
    출발 · 목표와 변형의 자리를 정하는 데만 쓰는 기준선이다 (플래너의 에너지 값 · 가중치와 무관하게 정해지도록).

변형 (variant) — 원본에 상자 둘을 더한다. 좁은 통로(벽에서 벽까지 4 m 이하)가 경로에 있는 맵만
    바리케이드 0.5 m   경로의 한가운데에 가장 가까운 좁은 통로를 벽에서 벽까지 막는다
    문턱 4 cm          경로의 3/4 지점에 가장 가까운 좁은 통로에 벽에서 벽까지 놓는다 (바리케이드에서 경로로 4 m 넘게 뒤.
                       뒤에 그런 자리가 없으면 4 m 넘게 앞에서 1/4 지점에 가장 가까운 곳)
    둘 다 깊이 0.2 m (원본의 벽 두께). 통로 단면은 그 자리의 진행 방향에 수직인 축 방향으로, 넘을 수 없는 벽(1.55 m 초과)까지다.
    경로가 곧게 지나는 곳에만 둔다 (앞뒤 1 m 사이에 방향이 20 도 넘게 바뀌지 않는 곳) — 턱을 돌면서 · 비스듬히 넘는 것은
    Gazebo 에서 확인한 적이 없다. 양쪽 벽이 상자의 깊이 전체를 받치는 곳이어야 한다 (벽 끝에 걸치지 않는다).
    SC4 는 먼저 만든 변형(문마다 문턱 + 복도 바리케이드, scenario_defs.py)이 있어 여기서는 만들지 않는다.
    블록 들판 SC7a · SC7b 는 좁은 통로가 없어 만들지 않는다.

RP2 의 변형 — 통로를 막는 대신 높이를 바꾼다 (rp2_variant)
    위 규칙대로 선반 사이 통로에 바리케이드를 놓으면 옆 통로로 0.3 m 만 돌면 돼 아무 방식도 달라지지 않는다. 그래서
    선반을 낮춘다    출발 - 목표 직선이 지나는 선반(높이 3 m, 긴 변 10 m 이상)을 0.5 m 로 — 넘을 수도 있고 돌아갈 수도 있는 장애물이 된다
    문에 문턱        사무실의 문(같은 줄의 벽 조각 사이 1.5 m 이하의 틈) 둘에 4 cm 문턱 — 문 폭을 다 채우고 깊이는 벽 두께
    선반을 1.2 m 로 낮추면 어느 방식도 넘지 않고(드론 only 만 그 위를 지난다), 0.5 m 면 최단거리 방식이 하나를 넘는다 (플래너만 돌린 결과).
    사무실 바깥 문을 0.5 m 로 막아 제안 방식이 날게 하는 안은 쓰지 않았다 — 목표 바로 앞에서 막히면 제안 방식의 탐색이 창고 전체를
    훑어 계획 한 번에 12 s 가 걸린다 (README).

받은 파일은 읽기만 한다 (-I). 같은 폴더의 변환기(wc_to_heightmap.py)의 읽는 부분을 쓴다.
"""
import heapq
import importlib.util
import itertools
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location('wc_to_heightmap', HERE / 'wc_to_heightmap.py')
conv = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(conv)

REPOSITORY = 'https://github.com/mertgulerx/world-collection'
COMMIT = 'b9702a92a601a3dbb3bf899d89476e5840181c43'
# (상황별 맵 이름, 원본 폴더). 순서가 표 · 그림의 순서다
WORLDS = (('scn_wc_sc4', 'SC4_office_strip'), ('scn_wc_sc8', 'SC8_zigzag'), ('scn_wc_sc2a', 'SC2a_narrow_passage_1m2'),
          ('scn_wc_sc3', 'SC3_dead_end_comb'), ('scn_wc_maze_perfect', 'F1_maze_s08_perfect_kr'),
          ('scn_wc_maze_braid50', 'F1_maze_s08_braid50_kr'), ('scn_wc_sc7a', 'SC7a_clutter_field_low'),
          ('scn_wc_sc7b', 'SC7b_clutter_field_high'), ('scn_wc_rp2', 'RP2_industrial_warehouse'))
# 시작 자세가 둘이 안 되는 월드의 경로: (이름, 출발, 목표) — 옮긴 좌표
EXTRA_ROUTE = {'F1_maze_s08_perfect_kr': ('C1-C2', (1.35, 1.35), (18.85, 18.85)),
               'F1_maze_s08_braid50_kr': ('C1-C2', (1.35, 1.35), (18.85, 18.85))}


# 지상 경로 · 변형의 값
GRID = 0.1            # 지상 경로를 찾는 격자 (m)
CLEARANCE = 0.4       # 경로가 장애물에서 떨어지는 거리 (m) — 플래너의 min_ground_clearance (global_sensors:=false) 와 같다
NO_FLY_H = 1.55       # 이보다 높으면 날아 넘지 못한다 — 통로의 '벽'
NARROW = 4.0          # 벽에서 벽까지 이 폭 이하면 좁은 통로 (m)
DEPTH = 0.2           # 더하는 상자의 깊이 (m) — 원본의 벽 두께
BARRICADE_H, SILL_H = 0.5, 0.04
SILL_AFTER = 4.0      # 문턱은 바리케이드에서 경로로 이만큼 넘게 뒤에 둔다 (m) — 착륙한 뒤 다시 달리다가 만나게
END_MARGIN = 1.5      # 출발 · 목표에서 경로로 이만큼 안쪽에만 둔다 (m)
STRAIGHT_DEG = 20.0   # 앞뒤 1 m 사이의 방향 변화가 이보다 작은 곳에만 둔다 (도)
NO_VARIANT = ('SC4_office_strip',)     # 먼저 만든 변형이 따로 있다 (scenario_defs.py)
# 목표를 따로 정한 월드: (경로 이름, 출발 시작 자세, 목표) — 옮긴 좌표. RP2: 사무실 안쪽 방(x 51.4~56.3, y 29.0~36.9)의 가운데쯤
SET_GOAL = {'RP2_industrial_warehouse': ('S1-office', 'S1', (53.8, 33.0))}
# 높이를 바꾸는 변형을 쓰는 월드 (rp2_variant)
HEIGHT_VARIANT = ('RP2_industrial_warehouse',)
RACK_H, RACK_MIN_LEN, RACK_LOW_H = 3.0, 10.0, 0.5     # 선반: 이 높이 · 긴 변이 이 길이 이상 / 낮춘 높이
DOOR_MAX_W, WALL_MAX_T = 1.5, 0.3                      # 문: 같은 줄의 벽 조각 사이 이 폭 이하의 틈 / 벽 조각의 두께 상한


def r4(v):
    return round(v + 0.0, 4)


def ground_path(boxes, size, start, goal):
    """장애물에서 CLEARANCE 이상 떨어진 칸만 지나는 가장 짧은 길 [(x, y)] — GRID 격자, 여덟 방향. 없으면 None."""
    nx, ny = round(size[0] / GRID), round(size[1] / GRID)
    blocked = [[False] * nx for _ in range(ny)]
    k = math.ceil(CLEARANCE / GRID)
    for x0, x1, y0, y1, _ in boxes:
        # 상자에서 CLEARANCE 안의 칸 중심을 막는다
        for j in range(max(0, int(y0 / GRID) - k), min(ny, math.ceil(y1 / GRID) + k)):
            cy = (j + 0.5) * GRID
            dy = max(y0 - cy, 0.0, cy - y1)
            for i in range(max(0, int(x0 / GRID) - k), min(nx, math.ceil(x1 / GRID) + k)):
                cx = (i + 0.5) * GRID
                if math.hypot(max(x0 - cx, 0.0, cx - x1), dy) < CLEARANCE - 1e-9:
                    blocked[j][i] = True
    si, sj, gi, gj = int(start[0] / GRID), int(start[1] / GRID), int(goal[0] / GRID), int(goal[1] / GRID)
    if blocked[sj][si] or blocked[gj][gi]:
        return None
    dist, prev, queue = {(si, sj): 0.0}, {}, [(0.0, si, sj)]
    steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, 2 ** 0.5), (1, -1, 2 ** 0.5), (-1, 1, 2 ** 0.5), (-1, -1, 2 ** 0.5)]
    while queue:
        d, i, j = heapq.heappop(queue)
        if (i, j) == (gi, gj):
            break
        if d > dist[(i, j)]:
            continue
        for di, dj, c in steps:
            a, b = i + di, j + dj
            if not (0 <= a < nx and 0 <= b < ny) or blocked[b][a] or (di and dj and (blocked[j][a] or blocked[b][i])):
                continue
            nd = d + c * GRID
            if nd < dist.get((a, b), 1e18):
                dist[(a, b)] = nd
                prev[(a, b)] = (i, j)
                heapq.heappush(queue, (nd, a, b))
    if (gi, gj) not in dist:
        return None
    cells, c = [], (gi, gj)
    while c != (si, sj):
        cells.append(c)
        c = prev[c]
    cells.append(c)
    return [((i + 0.5) * GRID, (j + 0.5) * GRID) for i, j in reversed(cells)]


def path_length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def cross_section(boxes, size, p, heading):
    """p 를 지나고 진행 방향에 수직인 축 방향의 통로 단면 — 깊이 DEPTH 의 띠를 양쪽 벽까지 늘인 상자 (x0, x1, y0, y1).

    벽 = NO_FLY_H 보다 높은 상자. 띠 안에 다른 것(낮은 장애물)이 있거나 벽을 못 만나면 None.
    """
    across_y = abs(math.cos(heading)) >= abs(math.sin(heading))       # 진행이 x 쪽이면 단면은 y 방향
    u, v = (0, 2) if across_y else (2, 0)                             # u: 띠의 두께 축, v: 띠가 뻗는 축
    c = round(p[0 if across_y else 1] / 0.05) * 0.05                  # 띠의 가운데 — 5 cm 격자에 맞춘다
    lo_u, hi_u = c - DEPTH / 2, c + DEPTH / 2
    pv = p[1 if across_y else 0]
    lo_v, hi_v = None, None
    for b in boxes:
        if b[u] < hi_u - 1e-9 and b[u + 1] > lo_u + 1e-9:             # 띠와 겹치는 상자
            if b[4] <= NO_FLY_H:
                if b[v] < pv + NARROW and b[v + 1] > pv - NARROW:    # 가까이에 낮은 장애물 — 이 자리는 쓰지 않는다
                    return None
                continue
            full = b[u] <= lo_u + 1e-9 and b[u + 1] >= hi_u - 1e-9    # 띠의 깊이 전체를 받치는 벽인가
            if b[v + 1] <= pv + 1e-9:
                if lo_v is None or b[v + 1] > lo_v[0]:
                    lo_v = (b[v + 1], full)
            elif b[v] >= pv - 1e-9:
                if hi_v is None or b[v] < hi_v[0]:
                    hi_v = (b[v], full)
            else:
                return None                                           # p 가 벽 안이다
    if lo_v is None or hi_v is None or not (lo_v[1] and hi_v[1]):
        return None
    lo_v, hi_v = lo_v[0], hi_v[0]
    return (r4(lo_u), r4(hi_u), r4(lo_v), r4(hi_v)) if across_y else (r4(lo_v), r4(hi_v), r4(lo_u), r4(hi_u))


def variant(boxes, size, path):
    """경로에 더할 바리케이드 · 문턱 {'barricade': 상자, 'sill': 상자, ...}. 좁은 통로가 둘 없으면 None."""
    seg = [math.dist(a, b) for a, b in zip(path, path[1:])]
    total, along = sum(seg), [0.0]
    for s in seg:
        along.append(along[-1] + s)
    span = round(1.0 / GRID)                                          # 진행 방향: 앞뒤 1 m 를 이은 방향
    cands = []                                                        # (경로 위 거리, 단면 상자, 폭)
    for k, p in enumerate(path):
        if not END_MARGIN <= along[k] <= total - END_MARGIN:
            continue
        a, b = path[max(0, k - span)], path[min(len(path) - 1, k + span)]
        turn = math.atan2(b[1] - p[1], b[0] - p[0]) - math.atan2(p[1] - a[1], p[0] - a[0])
        if abs(math.degrees(math.atan2(math.sin(turn), math.cos(turn)))) > STRAIGHT_DEG:
            continue                                                  # 돌고 있는 곳
        box = cross_section(boxes, size, p, math.atan2(b[1] - a[1], b[0] - a[0]))
        if box is None:
            continue
        width = max(box[1] - box[0], box[3] - box[2])
        if width <= NARROW + 1e-9:
            cands.append((along[k], box, width))
    if not cands:
        return None
    s_b, box_b, w_b = min(cands, key=lambda c: (round(abs(c[0] - total / 2), 6), c[0]))
    later = [c for c in cands if c[0] > s_b + SILL_AFTER]
    earlier = [c for c in cands if c[0] < s_b - SILL_AFTER]
    if later:
        s_s, box_s, w_s = min(later, key=lambda c: (round(abs(c[0] - 0.75 * total), 6), c[0]))
    elif earlier:                                                     # 뒤에 자리가 없으면 앞쪽 — 경로의 1/4 지점에 가장 가까운 곳
        s_s, box_s, w_s = min(earlier, key=lambda c: (round(abs(c[0] - 0.25 * total), 6), c[0]))
    else:
        return None
    return {'barricade': list(box_b) + [BARRICADE_H], 'barricade_at_m': r4(s_b), 'barricade_width_m': r4(w_b),
            'sill': list(box_s) + [SILL_H], 'sill_at_m': r4(s_s), 'sill_width_m': r4(w_s)}


def segment_hits(b, p, q) -> bool:
    """선분 p-q 가 상자 b 의 바닥 면을 지나는가 (Liang–Barsky)."""
    t0, t1 = 0.0, 1.0
    for d, lo, hi, s in ((q[0] - p[0], b[0], b[1], p[0]), (q[1] - p[1], b[2], b[3], p[1])):
        if abs(d) < 1e-12:
            if not lo <= s <= hi:
                return False
            continue
        a, c = (lo - s) / d, (hi - s) / d
        t0, t1 = max(t0, min(a, c)), min(t1, max(a, c))
        if t0 > t1:
            return False
    return True


def doors(boxes):
    """문 [(x0, x1, y0, y1)] — 같은 줄 · 같은 높이의 얇은 벽 조각 둘 사이의 틈 가운데 폭 DOOR_MAX_W 이하인 것. 깊이는 벽 두께."""
    out = []
    for u, v in ((2, 0), (0, 2)):                                    # u: 벽 두께 축, v: 벽이 뻗는 축
        lines = {}
        for b in boxes:
            if b[u + 1] - b[u] <= WALL_MAX_T + 1e-9 and b[v + 1] - b[v] > b[u + 1] - b[u]:
                lines.setdefault((b[u], b[u + 1], b[4]), []).append((b[v], b[v + 1]))
        for (lo, hi, _), segs in lines.items():
            segs.sort()
            for (_, a), (c, _) in zip(segs, segs[1:]):
                if 1e-6 < c - a <= DOOR_MAX_W + 1e-9:
                    out.append((r4(a), r4(c), r4(lo), r4(hi)) if v == 0 else (r4(lo), r4(hi), r4(a), r4(c)))
    return sorted(out)


def rp2_variant(boxes, start, goal, path):
    """높이를 바꾸는 변형 {'lowered': [낮춘 선반 (새 높이)], 'sills': [문턱]} — 머리말의 'RP2 의 변형'."""
    racks = [b for b in boxes if b[4] == RACK_H and max(b[1] - b[0], b[3] - b[2]) >= RACK_MIN_LEN and segment_hits(b, start, goal)]
    on_route = [d for d in doors(boxes)                              # 지상 경로가 지나는 문만
                if any(d[0] - 1e-9 <= x <= d[1] + 1e-9 and d[2] - 1e-9 <= y <= d[3] + 1e-9 for x, y in path)]
    if not racks or not on_route:
        raise SystemExit(f'RP2 의 변형: 낮출 선반 {len(racks)} 개 · 경로 위의 문 {len(on_route)} 개')
    return {'lowered': [list(b[:4]) + [RACK_LOW_H] for b in racks], 'lowered_from_m': RACK_H,
            'sills': [list(d) + [SILL_H] for d in on_route]}


def world_entry(wdir: Path) -> dict:
    sdfs = sorted(wdir.glob('*.sdf'))
    if len(sdfs) != 1:
        raise SystemExit(f'{wdir}: SDF 가 정확히 하나가 아니다')
    shapes = conv.read_shapes(sdfs[0].read_text(errors='replace'))
    if any(s[0] != 'box' for s in shapes):
        raise SystemExit(f'{wdir.name}: 상자가 아닌 형상이 있다 — 상황별 맵은 상자만 다룬다')
    ox, oy = min(s[1] for s in shapes), min(s[3] for s in shapes)
    boxes = sorted([r4(s[1] - ox), r4(s[2] - ox), r4(s[3] - oy), r4(s[4] - oy), r4(s[5])] for s in shapes)
    size = [max(b[1] for b in boxes), max(b[3] for b in boxes)]
    spawns = {i: [r4(float(x) - ox), r4(float(y) - oy)] for i, x, y in
              re.findall(r'\{id: (\w+), x: ([-\d.]+), y: ([-\d.]+)', (wdir / 'world.yaml').read_text(errors='replace'))}
    pairs = list(itertools.combinations(sorted(spawns), 2))
    if wdir.name in SET_GOAL:                                        # 목표를 따로 정한 월드 — 시작 자세 쌍의 길이는 견주려고 같이 적는다
        route, a, goal = SET_GOAL[wdir.name]
        start, goal = spawns[a], list(goal)
        path = ground_path(boxes, size, start, goal)
        route_lengths = {f'{p[0]}-{p[1]}': r4(path_length(ground_path(boxes, size, spawns[p[0]], spawns[p[1]]))) for p in pairs}
        route_lengths[route] = r4(path_length(path)) if path else -1.0
    elif pairs:
        # 지상 경로가 가장 긴 쌍. 길이가 같으면 번호가 앞선 쌍
        paths = {p: ground_path(boxes, size, spawns[p[0]], spawns[p[1]]) for p in pairs}
        lengths = {p: (path_length(q) if q else -1.0) for p, q in paths.items()}
        a, b = max(pairs, key=lambda p: (round(lengths[p], 6), [-ord(c) for c in p[0] + p[1]]))
        route, start, goal, path = f'{a}-{b}', spawns[a], spawns[b], paths[(a, b)]
        route_lengths = {f'{p[0]}-{p[1]}': r4(v) for p, v in lengths.items()}
    else:
        route, start, goal = EXTRA_ROUTE[wdir.name]
        start, goal = list(start), list(goal)
        path = ground_path(boxes, size, start, goal)
        route_lengths = {route: r4(path_length(path))}
    if path is None:
        raise SystemExit(f'{wdir.name}: {route} 의 지상 경로가 없다')
    if wdir.name in HEIGHT_VARIANT:
        var = rp2_variant(boxes, start, goal, path)
    else:
        var = None if wdir.name in NO_VARIANT else variant(boxes, size, path)
    return {'world': wdir.name, 'size': size, 'shift': [r4(-ox), r4(-oy)], 'route': route, 'start': start, 'goal': goal,
            'ground_path_m': route_lengths, 'spawns': spawns, 'heights': sorted({b[4] for b in boxes}),
            'variant': var, 'boxes': boxes}


def render(root: Path) -> str:
    out = {'source': {'title': 'World Collection', 'repository': REPOSITORY, 'commit': COMMIT, 'license': 'Apache-2.0',
                      'changes': 'collision boxes translated so that the lower-left corner of each world is at (0, 0); '
                                 'geometry otherwise unchanged'},
           'worlds': {name: world_entry(root / folder) for name, folder in WORLDS}}
    # 상자 한 줄에 하나씩 — 사람이 훑어볼 수 있게
    text = json.dumps(out, ensure_ascii=False, indent=1)
    text = re.sub(r'\[\s+(-?[\d.]+),\s+(-?[\d.]+),\s+(-?[\d.]+),\s+(-?[\d.]+),\s+(-?[\d.]+)\s+\]', r'[\1, \2, \3, \4, \5]', text)
    text = re.sub(r'\[\s+(-?[\d.]+),\s+(-?[\d.]+)\s+\]', r'[\1, \2]', text)
    return text + '\n'


def main() -> int:
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if len(args) != 1:
        raise SystemExit(__doc__)
    text = render(Path(args[0]))
    dst = HERE / 'worlds.json'
    if '--check' in sys.argv:
        same = dst.is_file() and dst.read_text() == text
        print(f"worlds.json: {'같음' if same else '다름'}")
        return 0 if same else 1
    dst.write_text(text)
    worlds = json.loads(text)['worlds']
    for name, w in worlds.items():
        print(f"{name:22s} {w['world']:26s} {w['size'][0]:5.1f} x {w['size'][1]:4.1f} m  상자 {len(w['boxes']):3d}  "
              f"{w['route']}: {tuple(w['start'])} -> {tuple(w['goal'])}  지상 경로 {w['ground_path_m']}")
        v = w['variant']
        if v and 'lowered' in v:
            print(f"{'':22s} 변형: 선반 {len(v['lowered'])} 개를 {v['lowered_from_m']} -> {v['lowered'][0][4]} m 로 "
                  f"{[b[:4] for b in v['lowered']]} · 문턱 {v['sills']}")
        elif v:
            print(f"{'':22s} 변형: 바리케이드 {v['barricade']} (경로 {v['barricade_at_m']} m, 폭 {v['barricade_width_m']} m) · "
                  f"문턱 {v['sill']} (경로 {v['sill_at_m']} m, 폭 {v['sill_width_m']} m)")
        else:
            print(f"{'':22s} 변형 없음")
    return 0


if __name__ == '__main__':
    sys.exit(main())
