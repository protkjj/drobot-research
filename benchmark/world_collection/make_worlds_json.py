#!/usr/bin/env python3
"""Gazebo 로 돌릴 World Collection 월드 아홉 개의 벽 상자 · 시작 자세를 worlds.json 으로 옮긴다.

    python3 -I benchmark/world_collection/make_worlds_json.py dumps/world_collection/upstream/worlds          # 쓴다
    python3 -I benchmark/world_collection/make_worlds_json.py dumps/world_collection/upstream/worlds --check  # 같은지만 본다

worlds.json 은 원본(Apache-2.0)을 고친 것이다 — 벽 상자의 좌표를 왼쪽 아래 모서리가 (0, 0) 이 되게 옮겨 적었다.
형상(상자의 크기 · 높이 · 서로의 자리)은 원본과 같다. 이 파일을 ../four_planner_lab/scenario_defs.py 가 읽어
상황별 맵 scn_wc_* 를 만든다 (월드 SDF · 높이맵은 다른 scn_* 맵과 같은 도구로 만든다).

출발 · 목표 (맵마다 경로 하나)
    원본이 준 시작 자세(S1 · S2 · S3) 가운데 직선 거리가 가장 먼 쌍. 번호가 작은 쪽이 출발이다.
    미로는 시작 자세가 하나뿐이라 왼쪽 아래 모서리 칸 가운데 → 오른쪽 위 모서리 칸 가운데로 우리가 정했다 (칸 2.5 m).

받은 파일은 읽기만 한다 (-I). 같은 폴더의 변환기(wc_to_heightmap.py)의 읽는 부분을 쓴다.
"""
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


def r4(v):
    return round(v + 0.0, 4)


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
    if pairs:
        # 가장 먼 쌍. 거리가 같으면 번호가 앞선 쌍
        a, b = max(pairs, key=lambda p: (round(math.dist(spawns[p[0]], spawns[p[1]]), 6), [-ord(c) for c in p[0] + p[1]]))
        route, start, goal = f'{a}-{b}', spawns[a], spawns[b]
    else:
        route, start, goal = EXTRA_ROUTE[wdir.name]
        start, goal = list(start), list(goal)
    return {'world': wdir.name, 'size': size, 'shift': [r4(-ox), r4(-oy)], 'route': route, 'start': start, 'goal': goal,
            'spawns': spawns, 'heights': sorted({b[4] for b in boxes}), 'boxes': boxes}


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
        print(f"{name:22s} {w['world']:26s} {w['size'][0]:5.1f} x {w['size'][1]:4.1f} m  상자 {len(w['boxes']):3d}  높이 {w['heights']}  "
              f"{w['route']}: {tuple(w['start'])} -> {tuple(w['goal'])} (직선 {math.dist(w['start'], w['goal']):.1f} m)")
    return 0


if __name__ == '__main__':
    sys.exit(main())
