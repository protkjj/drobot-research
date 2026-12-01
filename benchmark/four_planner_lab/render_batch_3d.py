#!/usr/bin/env python3
"""배치 하나의 실행들을 3D 로 그려 <배치>/render3d/ 에 넣고, 훑어볼 index.html 을 만든다.

    ~/.venvs/drobot-viz/bin/python benchmark/four_planner_lab/render_batch_3d.py <배치 폴더>
                                   [--videos proposed|all|none|<방식> ...] [--worlds ...] [--planners ...] [--repeat 1]

기본: 조건(맵 x 방식)마다 1 회차의 정지 그림 (맵 전체 · 첫 비행을 가까이서), 제안 방식은 재생 영상도.
tools/run_batch.py 가 배치를 마치면 이것을 부른다 — 그리는 환경(~/.venvs/drobot-viz)이 있을 때만. 없으면 건너뛴다.
그리는 법 · 로봇 모델 · 색은 render_run_3d.py 의 머리말.

알아 둘 것
    - 그리는 동안 GPU 와 CPU 코어 하나를 쓴다. 배치가 끝난 뒤에 돌고, 다음 배치는 이것이 끝난 뒤에 시작한다 (run_batch.py 안에서 부르므로).
    - render3d/ 는 git 이 무시한다 (크다). 실행 기록(runs/*.json)이 있는 실험 머신에서만 만들 수 있다.
    - 조건 하나가 실패해도 나머지는 계속 그린다. 끝에 못 그린 것을 적는다.
"""
from __future__ import annotations

import argparse
import csv
import html
import sys
import time
import traceback
from pathlib import Path

LAB = Path(__file__).resolve().parent
sys.path.insert(0, str(LAB))
import render_run_3d as r3  # noqa: E402

PLANNER_ORDER = ('proposed', 'rover_only', 'shortest_hybrid', 'drone_only')

PAGE = """<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title}</title>
<style>
:root {{ --bg: #ffffff; --ink: #191919; --ink2: #666666; --line: #e3e3e3; --card: #f7f7f5; }}
@media (prefers-color-scheme: dark) {{ :root {{ --bg: #17181a; --ink: #ececec; --ink2: #a0a0a0; --line: #2e3033; --card: #1f2023; }} }}
body {{ margin: 0; padding: 16px; background: var(--bg); color: var(--ink); font: 14px/1.5 system-ui, sans-serif; }}
h1 {{ font-size: 18px; margin: 0 0 4px; }} h2 {{ font-size: 15px; margin: 28px 0 8px; }}
p.note {{ color: var(--ink2); margin: 0 0 12px; max-width: 70em; }}
.grid {{ display: grid; grid-template-columns: repeat(auto-fill, minmax(300px, 1fr)); gap: 12px; }}
figure {{ margin: 0; background: var(--card); border: 1px solid var(--line); border-radius: 6px; overflow: hidden; }}
figure img, figure video {{ display: block; width: 100%; height: auto; background: #fff; }}
figcaption {{ padding: 8px 10px; font-size: 13px; }}
figcaption b {{ font-weight: 600; }} figcaption span {{ color: var(--ink2); }}
figcaption a {{ color: inherit; margin-right: 10px; }}
</style></head><body>
<h1>{title}</h1>
<p class="note">Gazebo 실행 기록을 다시 그린 것이다 (조건마다 {repeat} 회차). 궤적: 주행 파랑 · 비행 주황 · 턱을 밟고 지나가는 구간 초록.
에너지는 잰 값이 아니라 모델로 매긴 값이다. 로봇은 시뮬 로봇(v0)의 모델이다.</p>
{body}
</body></html>
"""


def conditions(batch: Path, repeat: int, worlds, planners) -> list[dict]:
    with open(batch / 'runs.csv', newline='') as f:
        rows = [row for row in csv.DictReader(f) if int(row['repeat']) == repeat and (row.get('json') or '').strip()]
    rows = [row for row in rows if (not worlds or row['world'] in worlds) and (not planners or row['planner'] in planners)]
    order = {p: k for k, p in enumerate(PLANNER_ORDER)}
    world_order = {w: k for k, w in enumerate(dict.fromkeys(row['world'] for row in rows))}
    return sorted(rows, key=lambda row: (world_order[row['world']], order.get(row['planner'], 99)))


def card(row: dict, files: list[Path], out: Path) -> str:
    rel = [f.name for f in files]
    video = next((n for n in rel if n.endswith('.mp4')), None)
    stills = [n for n in rel if n.endswith('.png')]
    energy = f"{float(row['total_energy_wh']):.2f} Wh" if row.get('total_energy_wh') else '—'
    cap = (f"<b>{html.escape(row['planner'])}</b> <span>{html.escape(row['result'])} · {float(row['duration_s'] or 0):.1f} s · "
           f"{energy} · 비행 {html.escape(str(row.get('takeoffs') or 0))} 회</span><br>"
           + ''.join(f'<a href="{html.escape(n)}">{"첫 비행" if n.endswith("_hop.png") else "전체"}</a>' for n in stills)
           + (f'<a href="{html.escape(video)}">영상</a>' if video else ''))
    media = (f'<video src="{html.escape(video)}" poster="{html.escape(stills[0])}" controls preload="none"></video>' if video
             else f'<a href="{html.escape(stills[0])}"><img src="{html.escape(stills[0])}" loading="lazy" alt=""></a>')
    return f'<figure>{media}<figcaption>{cap}</figcaption></figure>'


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('batch', type=Path)
    ap.add_argument('--videos', nargs='+', default=['proposed'], metavar='방식',
                    help="영상도 만들 방식들 (기본 proposed). 'all' 은 모두, 'none' 은 영상 없이")
    ap.add_argument('--worlds', nargs='+', default=None)
    ap.add_argument('--planners', nargs='+', default=None)
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--speed', type=float, default=8.0)
    ap.add_argument('--size', default='1920x1080')
    args = ap.parse_args()
    batch = args.batch.resolve()
    out = batch / 'render3d'
    size = tuple(int(v) for v in args.size.lower().split('x'))
    rows = conditions(batch, args.repeat, args.worlds, args.planners)
    if not rows:
        print(f'{batch}: 그릴 실행이 없다 (반복 {args.repeat})')
        return 1
    model = r3.RobotModel()
    done, failed, t0 = [], [], time.time()
    for n, row in enumerate(rows, 1):
        want_video = 'none' not in args.videos and ('all' in args.videos or row['planner'] in args.videos)
        print(f"[{n}/{len(rows)}] {row['world']} · {row['planner']}" + (' · 영상' if want_video else ''), flush=True)
        try:
            files = r3.render(batch, row['world'], row['planner'], out, args.repeat, size, want_video, None, args.speed,
                              model=model)
            done.append((row, files))
        except Exception as e:                                             # 하나가 안 돼도 나머지는 그린다
            failed.append((row, f'{type(e).__name__}: {e}'))
            traceback.print_exc()
    body = []
    for world in dict.fromkeys(row['world'] for row, _ in done):
        body.append(f'<h2>{html.escape(world)}</h2><div class="grid">'
                    + ''.join(card(row, files, out) for row, files in done if row['world'] == world) + '</div>')
    if failed:
        body.append('<h2>그리지 못한 것</h2><ul>' + ''.join(
            f"<li>{html.escape(row['world'])} · {html.escape(row['planner'])} — {html.escape(why)}</li>" for row, why in failed)
            + '</ul>')
    (out / 'index.html').write_text(PAGE.format(title=f'{batch.name} — 3D 재생', repeat=args.repeat, body='\n'.join(body)))
    print(f'그린 조건 {len(done)} / {len(rows)} · {time.time() - t0:.0f} s · 훑어보기: {out / "index.html"}')
    for row, why in failed:
        print(f"  못 그림: {row['world']} · {row['planner']} — {why}")
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
