#!/usr/bin/env python3
"""World Collection 월드(SDF 의 상자 · 원기둥)를 prior map 형식(.heightmap)으로 바꾼다 — 플래너 단독 실행용.

    python3 -I benchmark/world_collection/wc_to_heightmap.py <월드 폴더> <출력 폴더> [<이름>]

받은 파일은 남이 만든 것이라 읽기만 한다 (-I: 현재 폴더 · 사용자 site 의 코드를 싣지 않는다). 표준 라이브러리만 쓴다.

규칙 (tools/sdf_to_heightmap.py 와 같다)
    - <collision> 의 상자 · 원기둥만 쓴다. 윗면이 바닥(z 0) 이하인 것(바닥 판)은 뺀다.
    - 칸 중심이 형상 안(경계 포함)이면 그 칸 높이 = 윗면. 겹치면 최댓값. 격자 0.05 m.
    - 회전은 0 · 90 도만 다룬다. 그 밖이거나 roll · pitch 가 있으면 멈춘다.
    - 원본은 원점이 가운데다. 충돌 형상 전체의 왼쪽 아래 모서리가 (0, 0) 이 되게 옮긴다 (이 저장소의 맵과 같은 관례).
      시작 자세(world.yaml 의 spawns)도 같이 옮긴다.

출력
    <이름>.heightmap   ElevationLayer::loadPriorMap 이 읽는 형식
    <이름>.json        원본 폴더 이름, 크기, 옮긴 양, 높이 종류, 옮긴 시작 자세 — run_planner_only.py 가 읽는다
이름을 안 주면 wc_<월드 ID 소문자> (SC4_office_strip -> wc_sc4).
"""
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

RES = 0.05


def pose_of(el):
    p = el.find('pose')
    v = [float(x) for x in (p.text.split() if p is not None and p.text else [])] + [0.0] * 6
    return v[:6]


def read_shapes(sdf_text):
    """[('box', x0, x1, y0, y1, 윗면) | ('cyl', cx, cy, r, 윗면)] — 바닥 위로 나온 충돌 형상."""
    if '<!DOCTYPE' in sdf_text or '<!ENTITY' in sdf_text:
        raise SystemExit('SDF 에 DOCTYPE/ENTITY 가 있다 — 읽지 않는다')
    shapes = []
    for model in ET.fromstring(sdf_text).iter('model'):
        mp = pose_of(model)
        for link in model.findall('link'):
            lp = pose_of(link)
            for col in link.findall('collision'):
                cp = pose_of(col)
                g = col.find('geometry')
                if g is None:
                    continue
                if sum(abs(p[3]) + abs(p[4]) for p in (mp, lp, cp)) > 1e-6:
                    raise SystemExit('roll · pitch 가 있는 형상은 다루지 않는다')
                x, y, z = (mp[i] + lp[i] + cp[i] for i in range(3))
                yaw = mp[5] + lp[5] + cp[5]
                box, cyl = g.find('box'), g.find('cylinder')
                if box is not None:
                    sx, sy, sz = (float(v) for v in box.find('size').text.split())
                    if abs(math.sin(2 * yaw)) > 1e-6:
                        raise SystemExit(f'비스듬한 상자는 다루지 않는다 (yaw {yaw})')
                    if abs(math.sin(yaw)) > 0.5:
                        sx, sy = sy, sx
                    if z + sz / 2 > 1e-3:
                        shapes.append(('box', x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2, z + sz / 2))
                elif cyl is not None:
                    r, ln = float(cyl.find('radius').text), float(cyl.find('length').text)
                    if z + ln / 2 > 1e-3:
                        shapes.append(('cyl', x, y, r, z + ln / 2))
                else:
                    raise SystemExit('상자 · 원기둥이 아닌 충돌 형상이 있다')
    return shapes


def rasterize(shapes):
    """(격자 [세로][가로], 가로칸, 세로칸, 원점 x, 원점 y) — 원점은 형상 전체의 왼쪽 아래 모서리."""
    xs = [v for s in shapes for v in ((s[1], s[2]) if s[0] == 'box' else (s[1] - s[3], s[1] + s[3]))]
    ys = [v for s in shapes for v in ((s[3], s[4]) if s[0] == 'box' else (s[2] - s[3], s[2] + s[3]))]
    ox, oy = min(xs), min(ys)
    nx, ny = math.ceil((max(xs) - ox) / RES - 1e-9), math.ceil((max(ys) - oy) / RES - 1e-9)
    grid = [[0.0] * nx for _ in range(ny)]
    for s in shapes:
        if s[0] == 'box':
            _, x0, x1, y0, y1, top = s
            i0 = max(0, math.ceil((x0 - ox) / RES - 0.5 - 1e-9))
            i1 = min(nx - 1, math.floor((x1 - ox) / RES - 0.5 + 1e-9))
            j0 = max(0, math.ceil((y0 - oy) / RES - 0.5 - 1e-9))
            j1 = min(ny - 1, math.floor((y1 - oy) / RES - 0.5 + 1e-9))
            for j in range(j0, j1 + 1):
                row = grid[j]
                for i in range(i0, i1 + 1):
                    if top > row[i]:
                        row[i] = top
        else:
            _, cx, cy, r, top = s
            for j in range(max(0, int((cy - r - oy) / RES)), min(ny, int((cy + r - oy) / RES) + 2)):
                for i in range(max(0, int((cx - r - ox) / RES)), min(nx, int((cx + r - ox) / RES) + 2)):
                    if math.hypot(ox + (i + 0.5) * RES - cx, oy + (j + 0.5) * RES - cy) <= r + 1e-9 and top > grid[j][i]:
                        grid[j][i] = top
    return grid, nx, ny, ox, oy


def main():
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    wdir, out = Path(sys.argv[1]), Path(sys.argv[2])
    name = sys.argv[3] if len(sys.argv) > 3 else 'wc_' + wdir.name.split('_')[0].lower()
    sdfs = sorted(wdir.glob('*.sdf'))
    if len(sdfs) != 1:
        raise SystemExit(f'{wdir}: SDF 가 정확히 하나가 아니다 ({len(sdfs)} 개)')
    shapes = read_shapes(sdfs[0].read_text(errors='replace'))
    grid, nx, ny, ox, oy = rasterize(shapes)
    out.mkdir(parents=True, exist_ok=True)
    head = ['# drobot heightmap v1',
            f'# source: World Collection {wdir.name} (Apache-2.0), shifted by ({-ox:.3f}, {-oy:.3f})',
            f'{nx} {ny} {RES:.6f} {0.0:.6f} {0.0:.6f}']
    (out / f'{name}.heightmap').write_text(
        '\n'.join(head + [' '.join(f'{v:.4f}' for v in row) for row in grid]) + '\n')
    spawns = {i: [round(float(x) - ox, 3), round(float(y) - oy, 3)] for i, x, y in
              re.findall(r'\{id: (\w+), x: ([-\d.]+), y: ([-\d.]+)', (wdir / 'world.yaml').read_text(errors='replace'))}
    meta = {'name': name, 'world': wdir.name, 'size_m': [round(nx * RES, 3), round(ny * RES, 3)],
            'shift_m': [round(-ox, 3), round(-oy, 3)], 'heights_m': sorted({round(s[-1], 3) for s in shapes}),
            'shapes': len(shapes), 'spawns': spawns}
    (out / f'{name}.json').write_text(json.dumps(meta, ensure_ascii=False, indent=2) + '\n')
    print(f"{name}: {meta['size_m'][0]} x {meta['size_m'][1]} m · 형상 {len(shapes)} 개 · 높이 {meta['heights_m']} · 시작 자세 "
          + ' '.join(f'{i}=({x}, {y})' for i, (x, y) in spawns.items()))


if __name__ == '__main__':
    main()
