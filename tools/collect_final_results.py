#!/usr/bin/env python3
"""논문용 배치들의 결과를 한곳에 모은다 — 저장소에 넣을 요약과, 저장소 밖에 둘 전체 기록.

    python3 tools/collect_final_results.py <꼬리> [--batch-dir benchmark/results/batch]
                                           [--out benchmark/results/final_<꼬리>] [--bulk ~/drobot_final_<꼬리>]

    <꼬리> 는 배치 이름의 날짜 꼬리다 (예: 20261203 -> main_20261203 · mixed_step_20261203 · ...).

저장소 안 (--out, 커밋한다 — 수 MB)
    README.md                 무엇을 어떤 코드 · 설정으로 돌렸나, 표 읽는 법, 알려진 한계
    data/<배치>/              runs.csv · aggregate.csv · batch.json (배치가 쓴 그대로)
    tables/summary.csv        배치 x 맵 x 방식: 실행 · 도착 · 에너지 · 시간 · 비행 횟수 · 계획 시간 (도착한 실행의 중앙값)
    tables/summary.md         같은 것을 맵마다 한 줄 표로
    tables/savings.csv        맵마다 제안 방식이 다른 방식보다 에너지 · 시간을 몇 % 줄였나 (둘 다 도착한 것의 중앙값끼리)
    figures/<배치>.png        제안 방식의 3D 재생 그림(render3d)을 한 장에 모은 것
저장소 밖 (--bulk, 수백 MB — 커밋하지 않는다)
    <배치>/                   runs/ (실행마다의 JSON) · logs/ · render3d/ (그림 · 영상) 전부 복사

에너지는 측정이 아니다 — 추정 세트(estimated_v1)를 실제로 간 궤적에 적용한 모델 값이다 (executed_energy.py).
"""
from __future__ import annotations

import argparse
import csv
import json
import shutil
import statistics as st
import subprocess
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
BATCHES = ('main', 'mixed_step', 'step_ladder', 'public', 'public_designed')
PLANNERS = ('proposed', 'rover_only', 'drone_only', 'shortest_hybrid')
NAMES = {'proposed': '제안', 'rover_only': '로버 only', 'drone_only': '드론 only', 'shortest_hybrid': '최단거리'}
TITLES = {'main': '본실험 여섯 맵', 'mixed_step': '턱이 섞인 맵', 'step_ladder': '턱 높이 사다리',
          'public': '공개 맵 (World Collection 원본 아홉 + 변형 일곱)', 'public_designed': '공개 맵을 바꿔 설계한 맵'}


def med(rows, key):
    vals = [float(r[key]) for r in rows if r.get(key) not in ('', None)]
    return st.median(vals) if vals else None


def summarize(batch_dir: Path):
    rows = list(csv.DictReader(open(batch_dir / 'runs.csv')))
    worlds = list(dict.fromkeys(r['world'] for r in rows))
    g = defaultdict(list)
    for r in rows:
        g[(r['world'], r['planner'])].append(r)
    out = []
    for w in worlds:
        for p in PLANNERS:
            rs = g.get((w, p), [])
            if not rs:
                continue
            ok = [r for r in rs if r['success'] == 'True']
            out.append(dict(world=w, planner=p, runs=len(rs), arrived=len(ok),
                            energy_wh=med(ok, 'total_energy_wh'), time_s=med(ok, 'duration_s'),
                            takeoffs=med(ok, 'takeoffs'), planner_time_s=med(ok, 'planner_time_s'),
                            distance_m=med(ok, 'distance_m')))
    return worlds, out


def fmt_cell(s):
    if s is None:
        return '—'
    if s['arrived'] == 0:
        return f"**0/{s['runs']}**"
    txt = f"{s['energy_wh']:.2f} Wh · {s['time_s']:.0f} s"
    if s['takeoffs']:
        txt += f" · 비행 {s['takeoffs']:g}"
    return txt if s['arrived'] == s['runs'] else f"{txt} ({s['arrived']}/{s['runs']})"


def contact_sheet(render_dir: Path, worlds, summ, out_png: Path, title: str) -> bool:
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        return False
    cells = [(w, render_dir / f'run3d_{w}_proposed.png') for w in worlds]
    cells = [(w, p) for w, p in cells if p.exists()]
    if not cells:
        return False

    def font(size, bold=False):
        for name in (('DejaVuSans-Bold.ttf',) if bold else ()) + ('NanumSquare_acR.ttf', 'DejaVuSans.ttf'):
            try:
                return ImageFont.truetype(name, size)
            except OSError:
                pass
        return ImageFont.load_default()

    cols = 4 if len(cells) > 6 else min(3, len(cells))
    W = 600
    H = round(W * 1080 / 1920)
    PAD, CAP, TOP = 12, 54, 56
    nr = (len(cells) + cols - 1) // cols
    im = Image.new('RGB', (cols * W + (cols + 1) * PAD, TOP + nr * (H + CAP + PAD) + PAD), 'white')
    d = ImageDraw.Draw(im)
    d.text((PAD, 12), title, fill='#222222', font=font(22, True))
    by = {(s['world'], s['planner']): s for s in summ}
    for i, (w, p) in enumerate(cells):
        r, c = divmod(i, cols)
        x, y = PAD + c * (W + PAD), TOP + PAD + r * (H + CAP + PAD)
        im.paste(Image.open(p).convert('RGB').resize((W, H)), (x, y))
        d.text((x + 2, y + H + 5), w.replace('scn_', ''), fill='#222222', font=font(16, True))
        s = by.get((w, 'proposed'))
        if s and s['arrived']:
            d.text((x + 2, y + H + 28), f"proposed {s['energy_wh']:.2f} Wh · {s['time_s']:.0f} s · flights {s['takeoffs']:g}",
                   fill='#555555', font=font(14))
    out_png.parent.mkdir(parents=True, exist_ok=True)
    im.save(out_png)
    return True


def shown(p: Path) -> str:
    """저장소에 들어가는 글에 쓰는 경로 — 집 폴더는 ~ 로 (사용자 이름을 남기지 않는다)."""
    try:
        return '~/' + str(p.resolve().relative_to(Path.home().resolve()))
    except ValueError:
        return str(p)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('tail')
    ap.add_argument('--batch-dir', default=str(REPO / 'benchmark/results/batch'))
    ap.add_argument('--out', default=None)
    ap.add_argument('--bulk', default=None)
    a = ap.parse_args()
    bdir = Path(a.batch_dir)
    out = Path(a.out or REPO / f'benchmark/results/final_{a.tail}')
    bulk = Path(a.bulk or Path.home() / f'drobot_final_{a.tail}')
    names = [f'{b}_{a.tail}' for b in BATCHES if (bdir / f'{b}_{a.tail}' / 'runs.csv').exists()]
    if not names:
        print(f'배치가 없다: {bdir}/*_{a.tail}')
        return 1
    (out / 'tables').mkdir(parents=True, exist_ok=True)

    all_rows, md, savings, meta = [], [], [], {}
    for name in names:
        src = bdir / name
        dst = out / 'data' / name
        dst.mkdir(parents=True, exist_ok=True)
        for f in ('runs.csv', 'aggregate.csv', 'batch.json'):
            if (src / f).exists():
                shutil.copy2(src / f, dst / f)
        meta[name] = json.load(open(src / 'batch.json'))
        worlds, summ = summarize(src)
        for s in summ:
            all_rows.append(dict(batch=name, **s))
        kind = name.rsplit('_', 1)[0]
        n = max(s['runs'] for s in summ)
        md += [f"\n### {TITLES.get(kind, kind)} — `{name}` (조건마다 {n} 회)\n",
               '| 맵 | ' + ' | '.join(NAMES[p] for p in PLANNERS) + ' |', '|---' * (len(PLANNERS) + 1) + '|']
        by = {(s['world'], s['planner']): s for s in summ}
        for w in worlds:
            md.append(f'| `{w}` | ' + ' | '.join(fmt_cell(by.get((w, p))) for p in PLANNERS) + ' |')
            prop = by.get((w, 'proposed'))
            for p in PLANNERS[1:]:
                o = by.get((w, p))
                if prop and o and prop['arrived'] and o['arrived']:
                    savings.append(dict(batch=name, world=w, versus=p,
                                        energy_saving_pct=round(100 * (1 - prop['energy_wh'] / o['energy_wh']), 1),
                                        time_saving_pct=round(100 * (1 - prop['time_s'] / o['time_s']), 1)))
        arrived = sum(s['arrived'] for s in summ)
        md.append(f"\n도착 {arrived}/{sum(s['runs'] for s in summ)}")
        if (src / 'render3d').exists():
            contact_sheet(src / 'render3d', worlds, summ, out / 'figures' / f'{name}.png',
                          f'{name} — proposed (run r1). Drive blue, flight orange, step-over green.')

    with open(out / 'tables/summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)
    with open(out / 'tables/savings.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(savings[0].keys()) if savings else ['batch'])
        w.writeheader()
        w.writerows(savings)
    (out / 'tables/summary.md').write_text('\n'.join(md).lstrip() + '\n')

    commits = sorted({m.get('git_commit', '?')[:7] for m in meta.values()})
    dirty = sorted({m.get('git_modified_tracked_files', '?') for m in meta.values()}, key=str)
    started = min(m['started'] for m in meta.values())
    finished = max((m.get('finished') or '') for m in meta.values())
    lines = [f'# 최종 결과 — 배치 {len(names)} 개 (`*_{a.tail}`)', '',
             '이 폴더는 `tools/collect_final_results.py` 가 만든다. 손으로 고치지 말고 다시 만들 것.', '',
             '| | |', '|---|---|',
             f"| 코드 | {', '.join(f'`{c}`' for c in commits)} (배치를 시작할 때 고친 파일 {', '.join(map(str, dirty))} 개) |",
             f'| 기간 | {started} ~ {finished} |',
             f"| 실행 | {sum(r['runs'] for r in all_rows)} 회, 도착 {sum(r['arrived'] for r in all_rows)} 회 |",
             '| 방식 | 제안 (에너지 0.39 · 전환 0.20 · 시간 0.41 가중합) · 로버 only · 드론 only · 최단거리 하이브리드 (같은 플래너, 경로 전체에 같은 벽 여유) |',
             '| 에너지 | 추정 세트 `estimated_v1` (기체 v1, 6.5 kg) 을 실제로 간 궤적에 적용한 **모델 값** — 측정이 아니다. 시뮬 로터 값(`flight_energy_sim_wh`)은 참고로만 |',
             '| 비행 | 물리 비행 (`gz_multicopter`), 한 번에 최대 15 m |',
             '| 지도 | 전역 지도는 사전 높이맵만 (`use_prior_map:=true slam:=false global_sensors:=false`) |',
             '| 바뀐 것 | `RUN.md` 3-J (2026-12-02 밤 재실행 전에 바꾼 것) |', '',
             '## 배치', '', '| 배치 | 맵 | 방식 | 반복 | launch 인자 |', '|---|---|---|---|---|']
    for name, m in meta.items():
        lines.append(f"| `{name}` | {', '.join(f'`{w}`' for w in m['worlds'])} | {len(m['planners'])} | {m['repeats']} | `{m.get('launch_args', '')}` |")
    lines += ['', '## 표 읽는 법', '',
              '- 값은 도착한 실행의 중앙값 (에너지 · 걸린 시간 · 비행 횟수). 굵은 `0/N` 은 하나도 도착하지 못한 것, 괄호는 일부만 도착한 것.',
              '- 시간은 목표를 보낸 때부터 도착까지 — 첫 계획을 기다리는 시간도 들어간다.',
              '- `tables/savings.csv`: 맵마다 제안 방식이 다른 방식보다 에너지 · 시간을 몇 % 줄였나 (음수면 더 썼다). 둘 다 도착한 실행의 중앙값끼리.',
              '- 제안 방식은 에너지 최소가 아니라 에너지와 시간의 균형이다 — 로버 only 보다 에너지를 더 쓰고 시간을 크게 줄이는 맵이 있다.', '',
              '## 알려진 한계', '',
              '- 에너지는 모델 값이다 (위). 실기체 측정(INA226)이 붙으면 다시 매긴다.',
              '- 지도는 주어진다 (사전 높이맵). 탐색 · 지도 작성은 다루지 않는다.',
              '- 시뮬 로봇은 v0 형상(2.7~3.2 kg)이고 에너지 세트는 v1(6.5 kg) 추정이다.', '',
              '## 표', ''] + md + ['', '## 전체 기록', '',
              f'실행마다의 JSON · 로그 · 3D 그림과 영상은 커서 저장소에 넣지 않았다: `{shown(bulk)}` (만든 컴퓨터에만 있다).']
    (out / 'README.md').write_text('\n'.join(lines) + '\n')

    bulk.mkdir(parents=True, exist_ok=True)
    for name in names:
        subprocess.run(['rsync', '-a', f'{bdir / name}/', f'{bulk / name}/'], check=False)
        log = bdir / f'{name}.log'
        if log.exists():
            shutil.copy2(log, bulk / f'{name}.log')
    shutil.copytree(out, bulk / 'summary', dirs_exist_ok=True)
    print(f'요약 {out} · 전체 {shown(bulk)} · 배치 {len(names)} 개 · 실행 {sum(r["runs"] for r in all_rows)} 회')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
