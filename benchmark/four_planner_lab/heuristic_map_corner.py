#!/usr/bin/env python3
"""드론 only 계획이 넘을 수 없는 벽에 얼마나 붙는지 — heuristic_map 켬 / 끔 비교 (플래너 단독, Gazebo 없음).

왜
    「최종 결과 2026-12-03」 의 드론 only 벽 닿음 원인 4 는 '재실행 전에 켠 하한 지도가 같은 비용의 경로 가운데
    모서리에 더 붙은 칸을 고른 것으로 보인다 (확인하지 않은 추정)' 였다. 같은 맵 · 같은 출발 · 목표에서 하한 지도만
    켜고 꺼서 계획을 뽑아 확인한다 (REQUIREMENTS_TRACE P-B11).

거리
    drone_contact_probe.py 의 plan_min 과 같은 정의 — 맵 정의(scenario_defs)의 상자 · 벽 가운데 넘을 수 없는 것
    (계획 최고 고도 - 0.2 m 보다 높은 것)까지, 계획 고도 > 0.1 m 점을 0.05 m 로 보간한 최소 수평 거리.

    python3 benchmark/four_planner_lab/heuristic_map_corner.py <결과 json> ["월드 ..."]   (빌드 · source 뒤, 저장소 루트)
    표는 표준출력, 플래너 로그(격자 C 포함)는 <결과 json 폴더>/hmap_work/
"""
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import yaml

HERE = Path(__file__).resolve().parent
R = HERE.parents[1]
OUT = Path(sys.argv[1])
sys.path.insert(0, str(HERE))
import drone_contact_probe as dcp  # noqa: E402

WORLDS = sys.argv[2].split() if len(sys.argv) > 2 else [
    'scn_wc_sc3', 'scn_wc_sc3_blocked', 'scn_wc_sc4', 'scn_wc_sc4_blocked', 'scn_wc_sc8', 'scn_wc_sc8_blocked',
    'scn_wc_maze_perfect', 'scn_wc_maze_perfect_blocked', 'scn_wc_maze_braid50', 'scn_wc_maze_braid50_blocked']
DOMAIN = '78'
LIB = '/opt/ros/jazzy/lib'
SP = yaml.safe_load((R / 'src/drobot_bringup/config/spawn_positions.yaml').read_text())['worlds']
SRC = R / 'src/drobot_bringup/config/navigation/nav2_params_hybrid_estimated_v1.yaml'
MAPS = R / 'install/drobot_description/share/drobot_description/maps'


def params(world, hmap, path):
    d = yaml.safe_load(SRC.read_text().replace('use_sim_time: true', 'use_sim_time: false'))
    g = d['planner_server']['ros__parameters']['GridBased']
    g.update(modal='drone_only', max_flight_segment=0.0, heuristic_map=hmap, timeout=30.0, log_alternative=False)
    gc = d['global_costmap']['global_costmap']['ros__parameters']
    gc.update(width=60, height=40)
    for layer in gc['plugins']:
        if isinstance(gc.get(layer), dict) and 'prior_map' in gc[layer]:
            gc[layer]['prior_map'] = str(MAPS / f'{world}.heightmap')
    path.write_text(yaml.safe_dump(d, allow_unicode=True, sort_keys=False))


def plan(world, hmap, work):
    s = SP[world]
    sx, sy, gx, gy = s['x'], s['y'], s['goal_x'], s['goal_y']
    yaw = math.atan2(gy - sy, gx - sx)
    p = work / f'{world}_{hmap}.yaml'
    log = work / f'{world}_{hmap}.log'
    params(world, hmap, p)
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
    procs = [subprocess.Popen(c, env=env, stdout=f, stderr=subprocess.STDOUT, start_new_session=True) for c, f in (
        ([f'{LIB}/tf2_ros/static_transform_publisher', '--frame-id', 'map', '--child-frame-id', 'odom'],
         subprocess.DEVNULL),
        ([f'{LIB}/tf2_ros/static_transform_publisher', '--x', str(sx), '--y', str(sy), '--yaw', str(yaw),
          '--frame-id', 'odom', '--child-frame-id', 'base_footprint'], subprocess.DEVNULL),
        ([f'{LIB}/nav2_planner/planner_server', '--ros-args', '--params-file', str(p)], open(log, 'w')))]
    try:
        client = HERE / 'plan_once.py'
        r = subprocess.run([sys.executable, str(client), str(gx), str(gy)], env=env, capture_output=True,
                           text=True, timeout=120)
        poses = json.loads(r.stdout.strip().splitlines()[-1]) if r.returncode == 0 else None
    finally:
        for q in procs:
            if q.poll() is None:
                os.killpg(q.pid, signal.SIGINT)
        for q in procs:
            try:
                q.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(q.pid, signal.SIGKILL)
    m = re.search(r'경로 생성: C=([\d.]+).*?(\d+) 노드 확장, (\d+) 점, ([\d.]+)s', log.read_text(errors='replace'))
    return poses, (m.groups() if m else None)


def plan_min(world, poses):
    air = [(x, y) for x, y, z in poses if z > 0.1]
    top = max(z for _, _, z in poses)
    s = dcp.SCENARIOS[world]
    tall = [b for b in dcp.walls_of(s) + list(s['boxes']) if b[4] > top - 0.2]
    pts = []
    for a, b in zip(air, air[1:]):
        n = max(1, int(math.dist(a, b) / 0.05))
        pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n)]
    pts += air[-1:]
    return min(min(dcp.box_dist(b, x, y) for b in tall) for x, y in pts), len(air)


def main():
    work = OUT.parent / 'hmap_work'
    work.mkdir(parents=True, exist_ok=True)
    rows = []
    print('월드\t하한 지도\t계획 최소 거리 (m)\t공중 점\tC (스무딩 뒤)\t격자 C\t확장 노드\t계획 s', flush=True)
    for w in WORLDS:
        for hmap in (True, False):
            poses, info = plan(w, hmap, work)
            if not poses:
                print(f'{w}\t{hmap}\t계획 실패', flush=True)
                continue
            d, n = plan_min(w, poses)
            c, nodes, _, dt = info if info else ('?',) * 4
            grid = re.search(r'격자 C ([\d.]+)', (work / f'{w}_{hmap}.log').read_text(errors='replace'))
            rows.append(dict(world=w, hmap=hmap, plan_min=d, air_pts=n, C=c, grid_C=grid.group(1) if grid else None,
                             nodes=nodes, dt=dt))
            print(f'{w}\t{"켬" if hmap else "끔"}\t{d:.3f}\t{n}\t{c}\t{rows[-1]["grid_C"]}\t{nodes}\t{dt}', flush=True)
    OUT.write_text(json.dumps(rows, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
