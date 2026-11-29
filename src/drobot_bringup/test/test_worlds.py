# Copyright 2026 leo11dk
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
월드 SDF 의 <world name> 이 파일 이름과 같아야 한다.

mode_manager 는 world 파라미터(= 파일 이름, RUN.md 의 -p world:=...)로
/world/<이름>/set_pose 를 부른다. 이름이 다르면 그 서비스가 없어 자세 전송이
'응답 없음' 으로 실패하고, 비행 구간이 매번 실패해 변신만 반복한다.
2026-11-20 확인 — nogap·narrow 는 base_map_h0.5 를 복사하며 이름이 그대로 남아 있었다.
"""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest


def _repo_root() -> Path:
    for start in (Path(__file__).resolve(), Path(__file__).absolute()):
        for p in start.parents:
            if (p / 'src' / 'drobot_description' / 'worlds').is_dir():
                return p
    raise RuntimeError('저장소 루트를 찾지 못했다')


WORLD_DIR = _repo_root() / 'src/drobot_description/worlds'
WORLDS = sorted(list(WORLD_DIR.glob('*.sdf')) + list((WORLD_DIR / 'benchmark').glob('*.sdf')))


@pytest.mark.parametrize('sdf', WORLDS, ids=[w.stem for w in WORLDS])
def test_world_name_matches_file_name(sdf):
    world = ET.parse(sdf).getroot().find('world')
    assert world is not None, f'{sdf.name}: <world> 가 없다'
    assert world.get('name') == sdf.stem, (
        f'{sdf.name}: <world name="{world.get("name")}"> — 파일 이름 {sdf.stem!r} 과 달라 '
        f'mode_manager 의 /world/{sdf.stem}/set_pose 가 없다')


# ---------------------------------------------------------------------------
# 출발·목표 — navigation.launch.py 가 spawn_positions.yaml 에서 읽는다 (2026-11-29).
# 예전에는 모든 월드가 (2.0, 1.0) -> (2.0, 10.0) 고정이라 벤치마크 맵에서는 엉뚱한 자리였다.
# ---------------------------------------------------------------------------
SPAWN = _repo_root() / 'src/drobot_bringup/config/spawn_positions.yaml'
MAP_DIR = _repo_root() / 'src/drobot_description/maps'
CLEAR_M = 0.35   # footprint 반폭 0.19 + 여유 — 출발·목표가 장애물에 붙어 있으면 안 된다


def _entry(world):
    import yaml
    return yaml.safe_load(SPAWN.read_text())['worlds'].get(world)


def _heightmap(world):
    rows = [ln for ln in (MAP_DIR / f'{world}.heightmap').read_text().splitlines()
            if ln.strip() and not ln.startswith('#')]
    w, h, res, ox, oy = rows[0].split()
    grid = [[float(v) for v in ln.split()] for ln in rows[1:1 + int(h)]]
    return grid, int(w), int(h), float(res), float(ox), float(oy)


def _clearance(world, x, y):
    """(x, y) 에서 높이 > 0 인 칸까지의 최소 거리 (m)."""
    grid, w, h, res, ox, oy = _heightmap(world)
    best = 99.0
    for j in range(h):
        for i in range(w):
            if grid[j][i] > 1e-6:
                cx, cy = ox + (i + 0.5) * res, oy + (j + 0.5) * res
                best = min(best, ((cx - x) ** 2 + (cy - y) ** 2) ** 0.5)
    return best


@pytest.mark.parametrize('sdf', WORLDS, ids=[w.stem for w in WORLDS])
def test_every_world_has_start_and_goal(sdf):
    e = _entry(sdf.stem)
    assert e is not None, f'spawn_positions.yaml 에 {sdf.stem} 이 없다 — launch 가 (2,1) 고정값을 쓴다'
    for k in ('x', 'y', 'goal_x', 'goal_y'):
        assert k in e, f'{sdf.stem}: {k} 가 없다'


@pytest.mark.parametrize('sdf', WORLDS, ids=[w.stem for w in WORLDS])
def test_start_and_goal_are_on_open_floor(sdf):
    e = _entry(sdf.stem)
    if e is None:
        pytest.skip('항목 없음 (위 테스트가 잡는다)')
    for name, x, y in (('출발', e['x'], e['y']), ('목표', e['goal_x'], e['goal_y'])):
        d = _clearance(sdf.stem, float(x), float(y))
        assert d >= CLEAR_M, f'{sdf.stem} {name} ({x}, {y}) 가 장애물에서 {d:.2f} m — {CLEAR_M} m 이상이어야 한다'
