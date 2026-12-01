#!/usr/bin/env python3
"""공개 맵의 높이 · 크기를 바꾼 후보를 만든다 — 플래너만 돌려 '어떻게 바꾸면 무엇을 고르나' 를 보는 데 쓴다.

    python3 benchmark/world_collection/height_candidates.py            # dumps/world_collection/candidates/ 에 높이맵을 쓴다
    docker exec drobot_ros2 bash -lc 'cd /app && benchmark/world_collection/height_candidates.py --run'   # 네 방식으로 돌린다

README 의 '변형의 규칙 — RP2' 와 '설계한 두 맵' 의 표가 여기서 나온다. 맵으로 등록한 것은 그 가운데 셋뿐이다
(scn_wc_rp2_lowered · scn_wc_sc8_x15_low · scn_wc_sc7b_steps — scenario_defs.py). 나머지는 '바꿔도 달라지지 않는다' 를 확인한 후보다.

후보 (출발 · 목표는 worlds.json 의 것, 1.5 배 맵은 같이 1.5 배)
    rp2c_low12 · rp2c_low05        창고: 출발 - 목표 직선이 지나는 선반 셋을 1.2 m · 0.5 m 로
    rp2c_doors                     창고: 사무실 바깥 문을 0.5 m 로 막고 안쪽 문에 4 cm 문턱 (제안 방식의 계획이 12 s 걸린다 — --run 의 제한 시간을 넘는다)
    rp2c_low05_doors               위 둘을 같이
    sc8c_low12 · sc8c_low05        지그재그 복도: 복도 사이의 벽을 1.2 m · 0.5 m 로
    sc8c_x15_low05                 지그재그 복도를 1.5 배로 키우고 벽을 0.5 m 로
    mazec_low12 · mazec_low05      미로(perfect): 안쪽 벽을 1.2 m · 0.5 m 로
    sc7ac_step · sc7bc_step        블록 들판: 1.2 m 블록을 4 cm 로
    sc7bc_low05                    블록 들판(SC7b): 1.2 m 블록을 0.5 m 로
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
import make_worlds_json as mw  # noqa: E402
import wc_to_heightmap as wh  # noqa: E402

OUT = REPO / 'dumps' / 'world_collection' / 'candidates'
WORLDS = json.loads((HERE / 'worlds.json').read_text())['worlds']
TIMEOUT_S = 30


def inner(b, size, edge=0.35) -> bool:
    """둘레 벽이 아닌 상자인가 — 맵 가장자리에서 edge 안쪽에만 놓인 상자는 둘레 벽이다 (scenario_defs._inner 와 같다)."""
    return not (b[1] <= edge or b[0] >= size[0] - edge or b[3] <= edge or b[2] >= size[1] - edge)


def relevel(world: str, pick, height: float):
    w = WORLDS[world]
    return [b[:4] + [height] if pick(b, w['size']) else b for b in w['boxes']], w['size'], w['start'], w['goal']


def candidates() -> dict:
    """이름 -> (상자, 크기, 출발, 목표)"""
    tall_inner = lambda b, size: inner(b, size) and b[4] >= 1.9          # noqa: E731
    blocks = lambda b, size: abs(b[4] - 1.2) < 1e-9                      # noqa: E731
    out = {}
    rp2 = WORLDS['scn_wc_rp2']
    racks = lambda b, size: (b[4] == mw.RACK_H and max(b[1] - b[0], b[3] - b[2]) >= mw.RACK_MIN_LEN     # noqa: E731
                             and mw.segment_hits(b, rp2['start'], rp2['goal']))
    doors = [list(d) for d in mw.doors(rp2['boxes'])]
    assert len(doors) == 2, doors
    doors.sort(key=lambda d: d[2])                                       # 바깥 문(아래 벽)이 먼저
    blocked = [doors[0] + [mw.BARRICADE_H], doors[1] + [mw.SILL_H]]
    for tag, h in (('low12', 1.2), ('low05', 0.5)):
        out[f'rp2c_{tag}'] = relevel('scn_wc_rp2', racks, h)
    out['rp2c_doors'] = (rp2['boxes'] + blocked, rp2['size'], rp2['start'], rp2['goal'])
    low = relevel('scn_wc_rp2', racks, 0.5)
    out['rp2c_low05_doors'] = (low[0] + blocked,) + low[1:]
    for tag, h in (('low12', 1.2), ('low05', 0.5)):
        out[f'sc8c_{tag}'] = relevel('scn_wc_sc8', tall_inner, h)
    boxes, size, start, goal = relevel('scn_wc_sc8', tall_inner, 0.5)
    k = 1.5
    out['sc8c_x15_low05'] = ([[b[0] * k, b[1] * k, b[2] * k, b[3] * k, b[4]] for b in boxes], [size[0] * k, size[1] * k],
                             [round(start[0] * k, 2), round(start[1] * k, 2)], [round(goal[0] * k, 2), round(goal[1] * k, 2)])
    for tag, h in (('low12', 1.2), ('low05', 0.5)):
        out[f'mazec_{tag}'] = relevel('scn_wc_maze_perfect', tall_inner, h)
    out['sc7ac_step'] = relevel('scn_wc_sc7a', blocks, 0.04)
    out['sc7bc_step'] = relevel('scn_wc_sc7b', blocks, 0.04)
    out['sc7bc_low05'] = relevel('scn_wc_sc7b', blocks, 0.5)
    return out


def write_all() -> dict:
    OUT.mkdir(parents=True, exist_ok=True)
    made = candidates()
    for name, (boxes, size, start, goal) in made.items():
        grid, nx, ny, ox, oy = wh.rasterize([('box',) + tuple(b) for b in boxes])
        assert abs(ox) < 1e-9 and abs(oy) < 1e-9, (name, ox, oy)
        (OUT / f'{name}.heightmap').write_text('\n'.join(
            ['# drobot heightmap v1', f'# source: 후보 {name} (benchmark/world_collection/height_candidates.py)',
             f'{nx} {ny} {wh.RES:.6f} {0.0:.6f} {0.0:.6f}'] + [' '.join(f'{v:.4f}' for v in row) for row in grid]) + '\n')
        print(f'{name:18s} {size[0]:5.1f} x {size[1]:4.1f} m  {tuple(start)} -> {tuple(goal)}')
    return made


def run(made: dict) -> int:
    """후보마다 플래너만 네 방식으로 (tools/planner_methods.sh). 컨테이너 안, 시뮬이 꺼져 있을 때."""
    bad = 0
    for name, (_, size, start, goal) in made.items():
        env = dict(os.environ, MAPS_DIR=str(OUT), WORLDS=name, START=f'{start[0]} {start[1]}', GOAL=f'{goal[0]} {goal[1]}',
                   GLOBAL_SIZE=f'{math.ceil(size[0] + 3)} {math.ceil(size[1] + 3)}', TIMEOUT=str(TIMEOUT_S), TAG=name)
        done = subprocess.run([str(REPO / 'tools' / 'planner_methods.sh')], env=env, cwd=REPO, capture_output=True, text=True)
        print('\n'.join(done.stdout.strip().splitlines()[-8:]))
        bad += done.returncode != 0
    return bad


if __name__ == '__main__':
    made = write_all()
    sys.exit(run(made) if '--run' in sys.argv else 0)
