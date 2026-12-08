#!/usr/bin/env python3
"""scenario_defs.py 의 상황별 맵을 Gazebo 월드(SDF)로 쓴다.

    python3 benchmark/four_planner_lab/make_worlds.py            # worlds/scn_*.sdf 를 쓴다
    python3 benchmark/four_planner_lab/make_worlds.py --check    # 저장된 파일과 같은지만 본다

월드를 쓴 뒤 할 일
    python3 tools/sdf_to_heightmap.py          # prior map (maps/scn_*.heightmap)
    spawn_positions.yaml 에 출발·목표 추가     # 이 스크립트가 넣을 줄을 찍어 준다

형식은 base_map 계열 월드와 같다 (물리·센서 플러그인, 표시 원판은 visual 만).
월드 이름에 '.' 을 넣지 않았다 — 파일 이름과 같아야 하고(test_worlds.py), '.' 이 있으면
ROS 서비스 이름으로 쓸 수 없다.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scenario_defs import SCENARIOS, walls_of  # noqa: E402

WORLD_DIR = Path(__file__).resolve().parents[2] / 'src/drobot_description/worlds'

HEAD = '''<?xml version="1.0" ?>
<!-- {desc}
     benchmark/four_planner_lab/make_worlds.py 가 만든 파일이다. 손으로 고치지 말고
     scenario_defs.py 를 고친 뒤 다시 만들 것. -->
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <!-- launch 가 render_engine 인자(기본 ogre2)로 사본을 만들어 덮어쓴다. -->
      <render_engine>ogre</render_engine>
    </plugin>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
'''

BOX = '''
    <model name="{name}">
      <static>true</static>
      <pose>{cx:g} {cy:g} {cz:g} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx:g} {sy:g} {sz:g}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:g} {sy:g} {sz:g}</size></box></geometry>
          <material>
            <ambient>{rgb} 1</ambient>
            <diffuse>{rgb} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>'''

MARKER = '''
    <model name="{name}">
      <static>true</static>
      <pose>{x:g} {y:g} 0.001 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><cylinder><radius>0.25</radius><length>0.002</length></cylinder></geometry>
          <material>
            <ambient>{rgb} 1.0</ambient>
            <diffuse>{rgb} 1.0</diffuse>
            <emissive>{em} 1</emissive>
          </material>
          <transparency>0.2</transparency>
        </visual>
      </link>
    </model>'''

TAIL = '''
  </world>
</sdf>
'''


def _box(name, b, rgb):
    x0, x1, y0, y1, h = b
    return BOX.format(name=name, cx=round((x0 + x1) / 2, 4), cy=round((y0 + y1) / 2, 4), cz=round(h / 2, 4),
                      sx=round(x1 - x0, 4), sy=round(y1 - y0, 4), sz=h, rgb=rgb)


def _tiles(tiles) -> str:
    parts = ['\n    <model name="rough_tiles">\n      <static>true</static>\n      <link name="link">']
    for i, (x0, x1, y0, y1, h) in enumerate(tiles):
        pose = f'{round((x0 + x1) / 2, 4):g} {round((y0 + y1) / 2, 4):g} {round(h / 2, 4):g} 0 0 0'
        size = f'{round(x1 - x0, 4):g} {round(y1 - y0, 4):g} {h:g}'
        parts.append(f'\n        <collision name="c{i}"><pose>{pose}</pose><geometry><box><size>{size}</size></box></geometry></collision>'
                     f'\n        <visual name="v{i}"><pose>{pose}</pose><geometry><box><size>{size}</size></box></geometry>'
                     '<material><ambient>0.55 0.45 0.35 1</ambient><diffuse>0.55 0.45 0.35 1</diffuse></material></visual>')
    parts.append('\n      </link>\n    </model>')
    return ''.join(parts)


def render(name: str) -> str:
    s = SCENARIOS[name]
    out = [HEAD.format(name=name, desc=s['desc'])]
    for i, b in enumerate(walls_of(s)):
        out.append(_box(f'wall_{i}', b, '0.5 0.5 0.8'))
    for i, b in enumerate(s['boxes']):
        out.append(_box(f'obstacle_{i}', b, '0.5 0.5 0.8' if b[4] >= 2.0 else '0.85 0.55 0.2'))
    if s.get('tiles'):                      # 지형 시험의 거친 바닥 — 블록 천여 개를 모델 하나에 (scenario_defs 주석)
        out.append(_tiles(s['tiles']))
    out.append(MARKER.format(name='start_marker', x=s['start'][0], y=s['start'][1],
                             rgb='0.0 1.0 0.0', em='0.0 0.3 0.0'))
    out.append(MARKER.format(name='goal_marker', x=s['goal'][0], y=s['goal'][1],
                             rgb='1.0 0.85 0.0', em='0.3 0.255 0.0'))
    out.append(TAIL)
    return ''.join(out)


def main() -> int:
    check = '--check' in sys.argv[1:]
    bad = 0
    for name in SCENARIOS:
        path = WORLD_DIR / f'{name}.sdf'
        text = render(name)
        if check:
            same = path.exists() and path.read_text() == text
            print(f"{'같음' if same else '다름'}  {path.name}")
            bad += 0 if same else 1
        else:
            path.write_text(text)
            print(f'씀  {path.relative_to(WORLD_DIR.parents[2])}')
    if not check:
        print('\nspawn_positions.yaml 에 넣을 줄:')
        for name, s in SCENARIOS.items():
            (sx, sy), (gx, gy) = s['start'], s['goal']
            print(f'  {name + ":":<19} {{x: {sx}, y: {sy}, goal_x: {gx}, goal_y: {gy}}}')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
