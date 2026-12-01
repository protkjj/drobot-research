#!/usr/bin/env python3
"""변환기(wc_to_heightmap.py) 테스트 — 손으로 만든 작은 SDF 로 규칙을 확인한다. 받은 파일이 없어도 돈다.

    python3 -m pytest benchmark/world_collection -q
"""
from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location('wc_to_heightmap', HERE / 'wc_to_heightmap.py')
conv = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(conv)


def box(name, x, y, z, sx, sy, sz, yaw=0.0, collision=True):
    kind = 'collision' if collision else 'visual'
    return (f'<model name="{name}"><pose>{x} {y} {z} 0 0 {yaw}</pose><link name="l">'
            f'<{kind} name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></{kind}></link></model>')


def world(*models) -> str:
    return '<?xml version="1.0"?><sdf version="1.9"><world name="w">' + ''.join(models) + '</world></sdf>'


def write_world(tmp_path: Path, sdf: str, spawns='- {id: S1, x: -1.0, y: -0.5, yaw: 0.0}\n- {id: S2, x: 1.0, y: 0.5, yaw: 0.0}\n'):
    d = tmp_path / 'T1_test_world'
    d.mkdir()
    (d / 'T1_test_world.sdf').write_text(sdf)
    (d / 'world.yaml').write_text('id: T1\nspawns:\n' + spawns)
    return d


ROOM = [box('floor', 0, 0, -0.025, 6, 4, 0.05),                    # 바닥 판 — 윗면이 0 이라 뺀다
        box('west', -1.95, 0, 1.0, 0.1, 2.0, 2.0),                 # x -2.0 ~ -1.9, y -1 ~ 1, 높이 2
        box('east', 1.95, 0, 1.0, 0.1, 2.0, 2.0),                  # x 1.9 ~ 2.0
        box('low', 0.0, 0.0, 0.25, 0.2, 1.0, 0.5),                 # 0.5 m 상자: x -0.1 ~ 0.1, y -0.5 ~ 0.5
        box('mark', 0.5, 0.5, 0.5, 0.3, 0.3, 1.0, collision=False)]  # visual 만 — 뺀다


def test_boxes_are_shifted_to_the_corner_and_floor_is_dropped(tmp_path):
    d = write_world(tmp_path, world(*ROOM))
    out = tmp_path / 'out'
    sys.argv = ['wc_to_heightmap.py', str(d), str(out)]
    conv.main()
    meta = json.loads((out / 'wc_t1.json').read_text())
    assert meta['name'] == 'wc_t1' and meta['world'] == 'T1_test_world'
    assert meta['size_m'] == [4.0, 2.0] and meta['shift_m'] == [2.0, 1.0]       # 벽 둘이 범위를 정한다 (바닥 판은 아니다)
    assert meta['heights_m'] == [0.5, 2.0] and meta['shapes'] == 3
    assert meta['spawns'] == {'S1': [1.0, 0.5], 'S2': [3.0, 1.5]}             # 시작 자세도 같이 옮긴다
    lines = (out / 'wc_t1.heightmap').read_text().splitlines()
    assert lines[0].startswith('#') and 'T1_test_world' in lines[1] and 'Apache-2.0' in lines[1]
    nx, ny, res, ox, oy = lines[2].split()
    assert (int(nx), int(ny), float(res), float(ox), float(oy)) == (80, 40, 0.05, 0.0, 0.0)
    grid = [[float(v) for v in ln.split()] for ln in lines[3:]]
    assert len(grid) == 40 and all(len(r) == 80 for r in grid)
    assert grid[20][0] == 2.0 and grid[20][1] == 2.0 and grid[20][2] == 0.0     # 서쪽 벽: 두 칸 (0.1 m)
    assert grid[20][78] == 2.0 and grid[20][79] == 2.0 and grid[20][77] == 0.0
    assert grid[20][38] == 0.5 and grid[20][41] == 0.5 and grid[20][37] == 0.0 and grid[20][42] == 0.0
    assert grid[9][39] == 0.0 and grid[10][39] == 0.5 and grid[29][39] == 0.5 and grid[30][39] == 0.0
    assert grid[30][50] == 0.0                                                # visual 만 있는 것은 높이가 없다


def test_overlap_takes_the_maximum_and_quarter_turn_swaps_the_sides():
    shapes = conv.read_shapes(world(box('a', 0, 0, 0.5, 2.0, 0.2, 1.0), box('b', 0, 0, 0.25, 0.2, 2.0, 0.5),
                                    box('c', 3.0, 0, 0.1, 1.0, 0.2, 0.2, yaw=1.5707963267948966)))
    assert ('box', 2.9, 3.1, -0.5, 0.5, 0.2) == tuple(round(v, 6) if not isinstance(v, str) else v for v in shapes[2])
    grid, nx, ny, ox, oy = conv.rasterize(shapes)
    assert (round(ox, 6), round(oy, 6)) == (-1.0, -1.0) and (nx, ny) == (82, 40)
    i, j = round((0.0 - ox) / conv.RES), round((0.0 - oy) / conv.RES)
    assert grid[j][i] == 1.0                                # 겹친 칸은 높은 쪽
    assert grid[j + 10][i] == 0.5 and grid[j][i + 10] == 1.0


def test_cylinder_is_a_disc():
    cyl = ('<model name="p"><pose>0 0 1 0 0 0</pose><link name="l"><collision name="c"><geometry>'
           '<cylinder><radius>0.5</radius><length>2</length></cylinder></geometry></collision></link></model>')
    grid, nx, ny, _, _ = conv.rasterize(conv.read_shapes(world(cyl)))
    assert (nx, ny) == (20, 20)
    assert grid[10][10] == 2.0 and grid[0][0] == 0.0 and grid[19][19] == 0.0   # 가운데는 기둥, 모서리는 바닥
    assert grid[10][0] == 2.0 and grid[0][10] == 2.0


@pytest.mark.parametrize('sdf, why', [
    (world(box('tilted', 0, 0, 0.5, 1, 1, 1, yaw=0.3)), '비스듬한'),
    ('<!DOCTYPE x [<!ENTITY e "x">]>' + world(box('a', 0, 0, 0.5, 1, 1, 1)), 'DOCTYPE'),
    (world('<model name="m"><link name="l"><collision name="c"><geometry><mesh><uri>a.dae</uri></mesh></geometry>'
           '</collision></link></model>'), '상자 · 원기둥이 아닌'),
])
def test_unsupported_input_stops(sdf, why):
    with pytest.raises(SystemExit) as e:
        conv.read_shapes(sdf)
    assert why in str(e.value)
